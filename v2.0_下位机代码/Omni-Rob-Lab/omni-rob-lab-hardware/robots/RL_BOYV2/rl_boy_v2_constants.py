"""RL_BOYV2 constants - 10 DOF bipedal humanoid robot (no upper body)."""

import os
from pathlib import Path

import mujoco

from mjlab import MJLAB_SRC_PATH
from mjlab.actuator import BuiltinPositionActuatorCfg, DelayedActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.os import update_assets
from mjlab.utils.spec_config import CollisionCfg

##
# MJCF and assets.
##

RL_BOYV2_XML: Path = (
  MJLAB_SRC_PATH / "asset_zoo" / "robots" / "RL_BOYV2" / "xmls" / "rl_boyv2.xml"
)
assert RL_BOYV2_XML.exists(), f"XML not found: {RL_BOYV2_XML}"


def get_assets(meshdir: str) -> dict[str, bytes]:
  assets: dict[str, bytes] = {}
  update_assets(assets, RL_BOYV2_XML.parent.parent / "meshes", meshdir)
  return assets


def get_spec() -> mujoco.MjSpec:
  spec = mujoco.MjSpec.from_file(str(RL_BOYV2_XML))
  spec.assets = get_assets(spec.meshdir)
  return spec


##
# Actuator config.
##

# Effort limits — from URDF joint limits:
# J_L0/J_R0 (hip yaw):     10 Nm
# J_L1/J_R1 (hip roll):    10 Nm
# J_L2/J_R2 (hip pitch):   20 Nm
# J_L3/J_R3 (knee):        20 Nm
# J_L4/J_R4 (ankle pitch): 10 Nm

# PD gains (tuned for ~6kg bipedal robot, aligned with TinkerV3 ratios).
STIFFNESS_HIP_YAW = 15.0
STIFFNESS_HIP_ROLL = 15.0
STIFFNESS_HIP_PITCH = 20.0
STIFFNESS_KNEE = 20.0
STIFFNESS_ANKLE = 12.0

DAMPING_HIP_YAW = 0.5
DAMPING_HIP_ROLL = 0.5
DAMPING_HIP_PITCH = 0.7
DAMPING_KNEE = 0.7
DAMPING_ANKLE = 0.4

ARMATURE_20NM = 0.005
ARMATURE_10NM = 0.003

RL_BOYV2_ACTUATOR_HIP_YAW = BuiltinPositionActuatorCfg(
  target_names_expr=("J_L0", "J_R0"),
  stiffness=STIFFNESS_HIP_YAW,
  damping=DAMPING_HIP_YAW,
  effort_limit=10.0,
  armature=ARMATURE_10NM,
)

RL_BOYV2_ACTUATOR_HIP_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("J_L1", "J_R1"),
  stiffness=STIFFNESS_HIP_ROLL,
  damping=DAMPING_HIP_ROLL,
  effort_limit=10.0,
  armature=ARMATURE_10NM,
)

RL_BOYV2_ACTUATOR_HIP_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("J_L2", "J_R2"),
  stiffness=STIFFNESS_HIP_PITCH,
  damping=DAMPING_HIP_PITCH,
  effort_limit=20.0,
  armature=ARMATURE_20NM,
)

RL_BOYV2_ACTUATOR_KNEE = BuiltinPositionActuatorCfg(
  target_names_expr=("J_L3", "J_R3"),
  stiffness=STIFFNESS_KNEE,
  damping=DAMPING_KNEE,
  effort_limit=20.0,
  armature=ARMATURE_20NM,
)

RL_BOYV2_ACTUATOR_ANKLE = BuiltinPositionActuatorCfg(
  target_names_expr=("J_L4_ankel", "J_R4_ankel"),
  stiffness=STIFFNESS_ANKLE,
  damping=DAMPING_ANKLE,
  effort_limit=10.0,
  armature=ARMATURE_10NM,
)

##
# Initial state (keyframe).
##

HOME_KEYFRAME = EntityCfg.InitialStateCfg(
  pos=(0, 0, 0.38),
  joint_pos={
    # 左腿: yaw=0, roll=0, pitch=-18°, knee=44°, ankle=25°
    "J_L0": 0.0,              # hip yaw 0°
    "J_L1": 0.05,              # hip roll (same axis as R1, same sign for symmetry)
    "J_L2": -0.314159,        # hip pitch -18° (-0.3142 rad)
    "J_L3": 0.767945,         # knee 44° (+0.7679 rad)
    "J_L4_ankel": 0.436332,   # ankle pitch 25° (+0.4363 rad)
    # 右腿: yaw=0, roll=0, pitch=18°, knee=-44°, ankle=-25° (镜像轴取反)
    "J_R0": 0.0,              # hip yaw 0°
    "J_R1": -0.05,              # hip roll (same axis as L1, same sign for symmetry)
    "J_R2": 0.314159,         # hip pitch 18° (镜像轴, +0.3142 rad)
    "J_R3": -0.767945,        # knee -44° (镜像轴, -0.7679 rad, range [-2.2, 0])
    "J_R4_ankel": -0.436332,   # ankle 25° (same axis as L4, same sign for symmetry)
  },
  joint_vel={".*": 0.0},
)

##
# Collision config.
##

FULL_COLLISION = CollisionCfg(
  geom_names_expr=(".*_collision",),
  condim={
    r"^(left|right)_foot_collision$": 3,
    ".*_collision": 1,
  },
  priority={
    r"^(left|right)_foot_collision$": 1,
  },
  friction={
    r"^(left|right)_foot_collision$": (1.5,),
  },
)

##
# Action scale.
##

RL_BOYV2_ARTICULATION = EntityArticulationInfoCfg(
  actuators=(
    DelayedActuatorCfg(
      base_cfg=RL_BOYV2_ACTUATOR_HIP_YAW,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV2_ACTUATOR_HIP_ROLL,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV2_ACTUATOR_HIP_PITCH,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV2_ACTUATOR_KNEE,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV2_ACTUATOR_ANKLE,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
  ),
  soft_joint_pos_limit_factor=0.9,
)


def get_rl_boy_v2_robot_cfg() -> EntityCfg:
  """Get a fresh RL_BOYV2 robot configuration instance."""
  return EntityCfg(
    init_state=HOME_KEYFRAME,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=RL_BOYV2_ARTICULATION,
  )


RL_BOY_V2_ACTION_SCALE: dict[str, float] = {
  "J_L0": 0.25,
  "J_L1": 0.25,
  "J_L2": 0.25,
  "J_L3": 0.25,
  "J_L4_ankel": 0.25,
  "J_R0": 0.25,
  "J_R1": 0.25,
  "J_R2": 0.25,
  "J_R3": 0.25,
  "J_R4_ankel": 0.25,
}


##
# param_gait.yaml generation (for C++ deployment).
##

_JOINT_JOINTS_LEFT = (
  "J_L0",
  "J_L1",
  "J_L2",
  "J_L3",
  "J_L4_ankel",
)
_JOINT_JOINTS_RIGHT = (
  "J_R0",
  "J_R1",
  "J_R2",
  "J_R3",
  "J_R4_ankel",
)

_KP_ARRAY = [
  STIFFNESS_HIP_YAW, STIFFNESS_HIP_ROLL, STIFFNESS_HIP_PITCH,
  STIFFNESS_KNEE, STIFFNESS_ANKLE,
]
_KD_ARRAY = [
  DAMPING_HIP_YAW, DAMPING_HIP_ROLL, DAMPING_HIP_PITCH,
  DAMPING_KNEE, DAMPING_ANKLE,
]


def generate_param_gait_yaml(
  export_dir: str,
  gait_freq: float = 1.0,
  duty_ratio: float = 0.5,
  action_scale: float = 0.25,
  net_run_dt: float = 0.02,
  max_spd_x: float = 1.0,
  max_spd_y: float = 0.2,
  max_spd_rotate: float = 0.6,
) -> str:
  """Generate param_gait.yaml for C++ deployment from training parameters."""
  import math

  half_cycle = 1.0 / (gait_freq * 2.0)
  stance_time = round(half_cycle * duty_ratio * 2.0, 4)
  swing_time = round(half_cycle * (1.0 - duty_ratio) * 2.0, 4)
  stand_z = round(0.42 / 0.36, 4)

  lp = HOME_KEYFRAME.joint_pos
  assert lp is not None, "HOME_KEYFRAME.joint_pos must be defined"
  left_def = [lp[j] for j in _JOINT_JOINTS_LEFT]
  # Right leg defaults: only negate pitch (idx 2) and knee (idx 3) which have mirrored axes.
  # Yaw (0), roll (1), and ankle (4) have same-direction axes, so keep same sign.
  right_def = [lp[j] if i in (0, 1, 4) else -lp[j] for i, j in enumerate(_JOINT_JOINTS_RIGHT)]

  def_act = [0.0] * 14
  def_act[0:5] = left_def
  def_act[7:12] = right_def

  kp = _KP_ARRAY + [0.0, 0.0]
  kd = _KD_ARRAY + [0.0, 0.0]

  max_spd_rotate_deg = round(max_spd_rotate * 180.0 / math.pi, 1)

  def _param_lines(prefix: str, leg_offset: int) -> str:
    lines = []
    for i in range(7):
      lines.append(f"  {prefix}_q{leg_offset + i:02d}: {kp[i] if prefix == 'kp' else kd[i]}")
    return "\n".join(lines)

  kp_left = _param_lines("kp", 0)
  kd_left = _param_lines("kd", 0)
  kp_right = _param_lines("kp", 10)
  kd_right = _param_lines("kd", 10)

  stiff_lines = "\n".join(f"  stiff_q0{i}: 1.0" for i in range(7))
  stiff_right_lines = "\n".join(
    f"  stiff_q{i+10}: 1.0" if i < 6 else f"  stiff_q{i+10}: 0"
    for i in range(7)
  )

  content = f"""robot:
# Auto-generated from RL_BOYV2 training configuration.

sys_param:
  auto_gait_time:    1
  auto_gait_switch:  0
  auto_zmp_st_check: 0
  auto_mess_est:     0

vmc_param:
  stance_time: {stance_time}
  swing_time:  {swing_time}
  delay_time:  0.0
  stand_z: {stand_z}

  cog_off_x: 0.000
  cog_off_y: 0
  spd_off_x: 0.000

  move_off_x: [0.000,-0.000]
  move_off_y: 0

  move_off_pit: 0.0
  move_off_rol: 0

  att_bias_pit: 0
  att_bias_rol: 0
  att_bias_pit_f: 0
  att_bias_rol_f: 0

  max_spd_x:      {max_spd_x}
  max_spd_y:      {max_spd_y}
  max_spd_rotate: {max_spd_rotate_deg}

rl_gait:
  net_run_dt:   {net_run_dt}
  action_scale: {action_scale}
  net_run_dt1:   {net_run_dt}
  rl_flt: 0.1
  rl_gait_duty: {duty_ratio}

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

{kp_left}
{kp_right}

{kd_left}
{kd_right}

{stiff_lines}
{stiff_right_lines}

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
