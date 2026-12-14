"""RL_BOYV3 (qinglongmini 2.0) constants - 10 DOF bipedal humanoid robot."""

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

RL_BOYV3_XML: Path = (
  MJLAB_SRC_PATH / "asset_zoo" / "robots" / "RL_BOYV3" / "xmls" / "rl_boyv3.xml"
)
assert RL_BOYV3_XML.exists(), f"XML not found: {RL_BOYV3_XML}"


def get_assets(meshdir: str) -> dict[str, bytes]:
  assets: dict[str, bytes] = {}
  update_assets(assets, RL_BOYV3_XML.parent.parent / "meshes", meshdir)
  return assets


def get_spec() -> mujoco.MjSpec:
  spec = mujoco.MjSpec.from_file(str(RL_BOYV3_XML))
  spec.assets = get_assets(spec.meshdir)
  return spec


##
# Actuator config.
##

# Effort limits — motor peak torque (RS06/RS02/RS00 series):
# hip_pitch:  36 Nm (RS06)
# hip_roll:    17 Nm (RS02)
# hip_yaw:     14 Nm (RS00)
# knee:        17 Nm (RS02)
# foot_pitch:  17 Nm (RS02)

# PD gains (tuned for ~13kg humanoid).
STIFFNESS_HIP_PITCH = 25.0
STIFFNESS_HIP_ROLL = 25.0
STIFFNESS_HIP_YAW = 20.0
STIFFNESS_KNEE = 25.0
STIFFNESS_FOOT = 20.0

DAMPING_HIP_PITCH = 0.8
DAMPING_HIP_ROLL = 1.0
DAMPING_HIP_YAW = 0.6
DAMPING_KNEE = 0.8
DAMPING_FOOT = 0.8

ARMATURE_20NM = 0.005
ARMATURE_18NM = 0.004
ARMATURE_15NM = 0.003

RL_BOYV3_ACTUATOR_HIP_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_pitch_joint", "right_hip_pitch_joint"),
  stiffness=STIFFNESS_HIP_PITCH,
  damping=DAMPING_HIP_PITCH,
  effort_limit=36.0,
  armature=ARMATURE_20NM,
)

RL_BOYV3_ACTUATOR_HIP_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_roll_joint", "right_hip_roll_joint"),
  stiffness=STIFFNESS_HIP_ROLL,
  damping=DAMPING_HIP_ROLL,
  effort_limit=17.0,
  armature=ARMATURE_18NM,
)

RL_BOYV3_ACTUATOR_HIP_YAW = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_yaw_joint", "right_hip_yaw_joint"),
  stiffness=STIFFNESS_HIP_YAW,
  damping=DAMPING_HIP_YAW,
  effort_limit=14.0,
  armature=ARMATURE_18NM,
)

RL_BOYV3_ACTUATOR_KNEE = BuiltinPositionActuatorCfg(
  target_names_expr=("left_knee_joint", "right_knee_joint"),
  stiffness=STIFFNESS_KNEE,
  damping=DAMPING_KNEE,
  effort_limit=17.0,
  armature=ARMATURE_20NM,
)

RL_BOYV3_ACTUATOR_FOOT = BuiltinPositionActuatorCfg(
  target_names_expr=("left_foot_pitch_joint", "right_foot_pitch_joint"),
  stiffness=STIFFNESS_FOOT,
  damping=DAMPING_FOOT,
  effort_limit=17.0,
  armature=ARMATURE_15NM,
)

##
# Initial state (keyframe).
##

HOME_KEYFRAME = EntityCfg.InitialStateCfg(
  pos=(0, 0, 0.44),
  joint_pos={
    "left_hip_pitch_joint": -0.366,
    "left_hip_roll_joint": 0.0,
    "left_hip_yaw_joint": 0.0,
    "left_knee_joint": 0.68,
    "left_foot_pitch_joint": -0.314,
    "right_hip_pitch_joint": -0.366,
    "right_hip_roll_joint": 0.0,
    "right_hip_yaw_joint": 0.0,
    "right_knee_joint": 0.68,
    "right_foot_pitch_joint": -0.314,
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
    r"^(left|right)_foot_collision$": (0.8,),
  },
)

##
# Action scale.
##

RL_BOYV3_ARTICULATION = EntityArticulationInfoCfg(
  actuators=(
    DelayedActuatorCfg(
      base_cfg=RL_BOYV3_ACTUATOR_HIP_PITCH,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV3_ACTUATOR_HIP_ROLL,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV3_ACTUATOR_HIP_YAW,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV3_ACTUATOR_KNEE,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
    DelayedActuatorCfg(
      base_cfg=RL_BOYV3_ACTUATOR_FOOT,
      delay_target="position",
      delay_min_lag=0,
      delay_max_lag=4,
      delay_hold_prob=0.5,
      delay_update_period=50,
    ),
  ),
  soft_joint_pos_limit_factor=0.9,
)


def get_rl_boy_v3_robot_cfg() -> EntityCfg:
  """Get a fresh RL_BOYV3 robot configuration instance."""
  return EntityCfg(
    init_state=HOME_KEYFRAME,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=RL_BOYV3_ARTICULATION,
  )


RL_BOY_V3_ACTION_SCALE: dict[str, float] = {
  "left_hip_pitch_joint": 0.25,
  "left_hip_roll_joint": 0.25,
  "left_hip_yaw_joint": 0.25,
  "left_knee_joint": 0.25,
  "left_foot_pitch_joint": 0.25,
  "right_hip_pitch_joint": 0.25,
  "right_hip_roll_joint": 0.25,
  "right_hip_yaw_joint": 0.25,
  "right_knee_joint": 0.25,
  "right_foot_pitch_joint": 0.25,
}


##
# param_gait.yaml generation (for C++ deployment).
##

# Joint mapping: MuJoCo DOF order → hardware motor ID order.
# MuJoCo: right(0-4), left(5-9) per body definition order.
# Hardware: left(0-4), right(5-9).
# Sign: right-leg pitch/knee/foot negate to match opposite-side convention.
_JOINT_JOINTS_LEFT = (
  "left_hip_pitch_joint",
  "left_hip_roll_joint",
  "left_hip_yaw_joint",
  "left_knee_joint",
  "left_foot_pitch_joint",
)
_JOINT_JOINTS_RIGHT = (
  "right_hip_pitch_joint",
  "right_hip_roll_joint",
  "right_hip_yaw_joint",
  "right_knee_joint",
  "right_foot_pitch_joint",
)

# Stiffness/Kd arrays in hardware order: [hip_pitch, hip_roll, hip_yaw, knee, foot_pitch]
_KP_ARRAY = [
  STIFFNESS_HIP_PITCH, STIFFNESS_HIP_ROLL, STIFFNESS_HIP_YAW,
  STIFFNESS_KNEE, STIFFNESS_FOOT,
]
_KD_ARRAY = [
  DAMPING_HIP_PITCH, DAMPING_HIP_ROLL, DAMPING_HIP_YAW,
  DAMPING_KNEE, DAMPING_FOOT,
]


def generate_param_gait_yaml(
  export_dir: str,
  gait_freq: float = 1.5,
  duty_ratio: float = 0.5,
  action_scale: float = 0.25,
  net_run_dt: float = 0.02,
  max_spd_x: float = 1.0,
  max_spd_y: float = 0.2,
  max_spd_rotate: float = 0.6,
) -> str:
  """Generate param_gait.yaml for C++ deployment from training parameters.

  Args:
    export_dir: Directory to write the yaml file.
    gait_freq: Gait frequency in Hz (from env config).
    duty_ratio: Stance phase ratio (0-1).
    action_scale: RL action scale.
    net_run_dt: Policy inference period in seconds.
    max_spd_x: Max forward/backward speed (m/s).
    max_spd_y: Max lateral speed (m/s).
    max_spd_rotate: Max rotation speed (rad/s).

  Returns:
    Path to the generated yaml file.
  """
  import math

  half_cycle = 1.0 / (gait_freq * 2.0)
  stance_time = round(half_cycle * duty_ratio * 2.0, 4)
  swing_time = round(half_cycle * (1.0 - duty_ratio) * 2.0, 4)
  stand_z = round(0.425 / 0.44, 4)  # target_height / init_height

  # Default joint positions (hardware order, with right-leg sign flip).
  lp = HOME_KEYFRAME.joint_pos
  assert lp is not None, "HOME_KEYFRAME.joint_pos must be defined"
  left_def = [lp[j] for j in _JOINT_JOINTS_LEFT]
  right_def = [-lp[j] for j in _JOINT_JOINTS_RIGHT]

  def_act = [0.0] * 14
  def_act[0:5] = left_def
  def_act[7:12] = right_def

  kp = _KP_ARRAY + [0.0, 0.0]  # 5 active + 2 padding (q05, q06)
  kd = _KD_ARRAY + [0.0, 0.0]

  max_spd_rotate_deg = round(max_spd_rotate * 180.0 / math.pi, 1)

  # Build kp/kd yaml lines (left: q00-q06, right: q10-q16).
  def _param_lines(prefix: str, leg_offset: int) -> str:
    lines = []
    for i in range(7):
      lines.append(f"  {prefix}_q{leg_offset + i:02d}: {kp[i] if prefix == 'kp' else kd[i]}")
    return "\n".join(lines)

  kp_left = _param_lines("kp", 0)
  kd_left = _param_lines("kd", 0)
  kp_right = _param_lines("kp", 10)
  kd_right = _param_lines("kd", 10)

  stiff_lines = "\n".join(
    f"  stiff_q0{i}: 1.0" for i in range(7)
  )
  stiff_right_lines = "\n".join(
    f"  stiff_q{i+10}: 1.0" if i < 6 else f"  stiff_q{i+10}: 0"
    for i in range(7)
  )

  content = f"""robot:
# Auto-generated from training configuration — DO NOT edit manually.
# Source: rl_boy_v3_constants.py + env_cfgs.py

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

{kp_left}
{kp_right}

{kd_left}
{kd_right}

{stiff_lines}
{stiff_right_lines}

#----end imp param
  imp_x_kp: 0.01 #0.1
  imp_y_kp: 0.01
  imp_z_kp: 0.03 #0.03

  imp_x_kd: 0.0001
  imp_y_kd: 0.0001
  imp_z_kd: 0.0001

  fb_x_kp: 0.0025
  fb_y_kp: 0.0025
  fb_z_kp: 0.0025

  fb_x_kd: 0
  fb_y_kd: 0
  fb_z_kd: 0

  imp_x_fp: 0.25 #imp x forward RC gain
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
