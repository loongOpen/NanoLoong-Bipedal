"""TinkerV32_HEAD constants - V32 with fixed head mass (1.1kg).

Reuses all V32 actuator/PD/collision configs, only changes XML path.
"""

from pathlib import Path

import mujoco

from mjlab import MJLAB_SRC_PATH
from mjlab.entity import EntityCfg
from mjlab.utils.os import update_assets

# Import all reusable V32 constants.
from mjlab.asset_zoo.robots.TinkerV32.tinkerv32_constants import (
  DAMPING_12NM,
  DAMPING_21NM,
  DAMPING_8NM,
  FULL_COLLISION,
  HOME_KEYFRAME,
  STIFFNESS_12NM,
  STIFFNESS_21NM,
  STIFFNESS_8NM,
  TINKERV32_ACTION_SCALE,
  TINKERV32_ARTICULATION,
)

##
# MJCF and assets — uses V32_HEAD XML with head body.
##

TINKERV32_HEAD_XML: Path = (
  MJLAB_SRC_PATH / "asset_zoo" / "robots" / "TinkerV32_HEAD" / "xmls" / "tinkerv32_head.xml"
)
assert TINKERV32_HEAD_XML.exists(), f"XML not found: {TINKERV32_HEAD_XML}"


def get_assets(meshdir: str) -> dict[str, bytes]:
  assets: dict[str, bytes] = {}
  # Meshes live in the V32 assets directory.
  update_assets(assets, MJLAB_SRC_PATH / "asset_zoo" / "robots" / "TinkerV32" / "xmls" / "assets", meshdir)
  return assets


def get_spec() -> mujoco.MjSpec:
  spec = mujoco.MjSpec.from_file(str(TINKERV32_HEAD_XML))
  spec.assets = get_assets(spec.meshdir)
  return spec


##
# Robot config — same as V32 but with new spec_fn.
##


def get_tinkerv32_head_robot_cfg() -> EntityCfg:
  """Get a fresh TinkerV32_HEAD robot configuration instance."""
  return EntityCfg(
    init_state=HOME_KEYFRAME,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=TINKERV32_ARTICULATION,
  )


##
# param_gait.yaml generation (for C++ deployment).
##

# V32 joint order: J_L0(hip_yaw), J_L1(hip_roll), J_L2(hip_pitch),
#   J_L3(knee), J_L4(ankle_pitch), J_L5(ankle_roll)
_KP_PER_LEG = [
  STIFFNESS_12NM, STIFFNESS_12NM, STIFFNESS_21NM,
  STIFFNESS_21NM, STIFFNESS_8NM, STIFFNESS_8NM,
]
_KD_PER_LEG = [
  DAMPING_12NM, DAMPING_12NM, DAMPING_21NM,
  DAMPING_21NM, DAMPING_8NM, DAMPING_8NM,
]


def generate_param_gait_yaml(
  export_dir: str,
  gait_freq: float = 1.5,
  duty_ratio: float = 0.5,
  action_scale: float = 0.25,
  net_run_dt: float = 0.02,
  max_spd_x: float = 0.7,
  max_spd_y: float = 0.15,
  max_spd_rotate: float = 0.5,
) -> str:
  """Generate param_gait.yaml for TinkerV32_HEAD C++ deployment."""
  import math
  import os

  half_cycle = 1.0 / (gait_freq * 2.0)
  stance_time = round(half_cycle * duty_ratio * 2.0, 4)
  swing_time = round(half_cycle * (1.0 - duty_ratio) * 2.0, 4)
  stand_z = round(0.35 / 0.37, 4)  # target_height / init_height

  lp = HOME_KEYFRAME.joint_pos
  assert lp is not None
  left_def = [lp['J_L0'], lp['J_L1'], lp['J_L2'],
              lp['J_L3'], lp['J_L4'], lp['J_L5']]
  right_def = [lp['J_R0'], lp['J_R1'], lp['J_R2'],
               lp['J_R3'], lp['J_R4'], lp['J_R5']]

  # 14-slot def_act: left(0-5), right(6-11), pad(12-13)
  def_act = [0.0] * 14
  def_act[0:6] = left_def
  def_act[6:12] = right_def

  # 7-slot kp/kd per leg + 1 pad slot each
  kp_left = _KP_PER_LEG + [0.0]
  kd_left = _KD_PER_LEG + [0.0]
  kp_right = _KP_PER_LEG + [0.0]
  kd_right = _KD_PER_LEG + [0.0]

  max_spd_rotate_deg = round(max_spd_rotate * 180.0 / math.pi, 1)

  def _param_lines(prefix: str, leg_start: int) -> str:
    lines = []
    for i in range(7):
      val = kp_left[i] if prefix == "kp_left" else (
        kd_left[i] if prefix == "kd_left" else (
          kp_right[i] if prefix == "kp_right" else kd_right[i]
        )
      )
      lines.append(f"  {prefix}_q{leg_start + i:02d}: {val}")
    return "\n".join(lines)

  kp_left_lines = _param_lines("kp_left", 0)
  kd_left_lines = _param_lines("kd_left", 0)
  kp_right_lines = _param_lines("kp_right", 10)
  kd_right_lines = _param_lines("kd_right", 10)

  stiff_left = "\n".join(
    f"  stiff_q{i:02d}: 1.0" for i in range(7)
  )
  stiff_right = "\n".join(
    f"  stiff_q{i+10}: 1.0" for i in range(6)
  ) + "\n  stiff_q16: 0"

  content = f"""robot:
# Auto-generated from TinkerV32_HEAD training configuration.
# Source: tinkerv32_head_constants.py + env_cfgs.py

sys_param:
  auto_gait_time:    1
  auto_gait_switch:  0
  auto_zmp_st_check: 0
  auto_mess_est:     0

vmc_param:
  stance_time: {stance_time}
  swing_time:  {swing_time}
  delay_time:  0.0
  stand_z: {stand_z} #rate %

  cog_off_x: 0.000
  cog_off_y: 0
  spd_off_x: 0.000

  move_off_x: [0.000,-0.000]
  move_off_y: 0

  move_off_pit: 0.0
  move_off_rol: 0

  att_bias_pit: 0 #+front
  att_bias_rol: 0 #+ to left
  att_bias_pit_f: 0
  att_bias_rol_f: 0

  max_spd_x:      {max_spd_x}
  max_spd_y:      {max_spd_y}
  max_spd_rotate: {max_spd_rotate_deg}

rl_gait:
  net_run_dt:   {net_run_dt} #s
  action_scale: {action_scale}
  net_run_dt1:   {net_run_dt} #s
  rl_flt: 0.1
  rl_gait_duty: {duty_ratio}

  #in rad
  def_act0:  {def_act[0]}
  def_act1:  {def_act[1]}
  def_act2:  {def_act[2]}
  def_act3:  {def_act[3]}
  def_act4:  {def_act[4]}
  def_act5:  {def_act[5]}
  def_act6:  {def_act[6]}

  def_act7:  {def_act[7]}
  def_act8:  {def_act[8]}
  def_act9:  {def_act[9]}
  def_act10: {def_act[10]}
  def_act11: {def_act[11]}
  def_act12: {def_act[12]}
  def_act13: {def_act[13]}

  en_vel_off: 1
  vel_x_off: 0.00
  vel_y_off: -0.00

imp_param:
  stiff_init: 1.0
  stiff_stand: 1.0

{kp_left_lines}
{kp_right_lines}

{kd_left_lines}
{kd_right_lines}

{stiff_left}
{stiff_right}

#----end imp param
  imp_x_kp: 0.01
  imp_y_kp: 0.01
  imp_z_kp: 0.03

  imp_x_kd: 0.0001
  imp_y_kd: 0.0001
  imp_z_kd: 0.0001

  fb_x_kp: 0.0025
  fb_y_kp: 0.0025
  fb_z_kp: 0.0025

  fb_x_kd: 0
  fb_y_kd: 0
  fb_z_kd: 0

  imp_x_fp: 0.25
  imp_y_fp: 0.25
  imp_z_fp: 0.0

#--------------------------------VMC param---------------------------------
stand_param:
  kp_pit: 40
  ki_pit: 1
  kd_pit: 0.15

  kp_rol: 30
  ki_rol: 1
  kd_rol: 0.15

  kp_yaw: 35
  ki_yaw: 0.5
  kd_yaw: 0.015
  kff_dyaw: 0

  kp_pos_x: 20
  ki_pos_x: 0.5
  kd_pos_x: 0.2

  kp_pos_y: 20
  ki_pos_y: 0.5
  kd_pos_y: 0.2

  kp_pos_z: 2500
  ki_pos_z: 50
  kd_pos_z: 100

  ground_mu: 0.5


selfright_param:
  kp_rol: 60
  ki_rol: 20
  kd_rol: 1.5

  kp_yaw: 0.8
  kp_dyaw: 4
  ki_dyaw: 0
  kd_dyaw: 0.2
  kff_dyaw: 1.7

  kp_vel_x: 120
  ki_vel_x: 50
  kd_vel_x: 0.05

  kp_pos_z: 1000
  ki_pos_z: 50
  kd_pos_z: 100

  ground_mu: 0.5

model_param:
  model_num: 5
  model1_path: 'Model/model1/policy_arm64_cpu.so'
  model2_path: 'Model/model2/policy_arm64_cpu.so'
  model3_path: 'Model/model3/policy_arm64_cpu.so'
  model4_path: 'Model/model4/policy_arm64_cpu.so'
  model5_path: 'Model/model5/policy_arm64_cpu.so'
"""

  os.makedirs(export_dir, exist_ok=True)
  output_path = os.path.join(export_dir, "param_gait.yaml")
  with open(output_path, "w") as f:
    f.write(content)
  return output_path
