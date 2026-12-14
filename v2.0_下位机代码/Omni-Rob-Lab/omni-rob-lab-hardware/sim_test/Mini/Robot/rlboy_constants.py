"""RLBoy (mini v1) bipedal robot constants.

References:
- Original URDF: mini_v1.urdf
- IsaacGym training config: rl_boy_old_v2_config.py
- MJCF: xmls/rlboy.xml
"""

from pathlib import Path

import mujoco

from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.spec_config import CollisionCfg

##
# MJCF and assets.
##

RLBOY_XML: Path = Path(__file__).resolve().parent / "xmls" / "rlboy.xml"
assert RLBOY_XML.exists(), f"RLBoy XML not found at {RLBOY_XML}"


def get_spec() -> mujoco.MjSpec:
  return mujoco.MjSpec.from_file(str(RLBOY_XML))


##
# Actuator config.
##
# Derived from the IsaacGym training config (rl_boy_old_v2_config.py):
#   stiffness = {hip_yaw: 10, hip_roll: 10, hip_pitch: 18, knee_pitch: 18, ankle_pitch: 10}
#   damping   = {all: 1.0}
#   torque_max = {hip_yaw: 11, hip_roll: 11, hip_pitch: 20, knee_pitch: 20, ankle_pitch: 11}
#   armature  = {hip_yaw/roll/ankle: 0.0019412, hip_pitch/knee: 0.0045418}

# Lighter joint: ankle (stiffness=8, torque=11).
# damping raised 0.4->0.8 (08-31) to suppress walking jitter on real robot.
RLBOY_LIGHT_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
  target_names_expr=(
    ".*_ankle_pitch_joint",
  ),
  stiffness=8.0,
  damping=0.8,
  effort_limit=11.0,
  armature=0.0019412,
)

# Hip yaw: back to kp=8 (09-01) — kp=14 caused real-robot walking jitter
# (kp=8 jitter-free; observation noise ruled out). Kept as a separate group
# since kp no longer matches the ankle group.
# Same torque/armature as the light group (11 Nm / 0.0019412).
RLBOY_HIP_YAW_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
  target_names_expr=(".*_hip_yaw_joint",),
  stiffness=8.0,
  damping=0.8,
  effort_limit=11.0,
  armature=0.0019412,
)

# Hip roll: stiffer (kp=14) to counter the outward splay — the narrow-hip
# robot splays passively, so extra roll stiffness keeps the legs adducted.
# Same torque/armature as the light group (11 Nm / 0.0019412).
RLBOY_HIP_ROLL_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
  target_names_expr=(".*_hip_roll_joint",),
  stiffness=14.0,
  damping=0.8,
  effort_limit=11.0,
  armature=0.0019412,
)

# Stronger joints: hip pitch and knee (stiffness=18, torque=20)
RLBOY_STRONG_ACTUATOR_CFG = BuiltinPositionActuatorCfg(
  target_names_expr=(
    ".*_hip_pitch_joint",
    ".*_knee_pitch_joint",
  ),
  stiffness=18.0,
  damping=1.4,
  effort_limit=20.0,
  armature=0.0045418,
)

##
# Keyframe config.
##

INIT_STATE = EntityCfg.InitialStateCfg(
  pos=(0.0, 0.0, 0.42),
  joint_pos={
    "left_hip_yaw_joint": 0.0,
    "left_hip_roll_joint": -0.05,
    "left_hip_pitch_joint": -0.18,
    "left_knee_pitch_joint": 0.4,
    "left_ankle_pitch_joint": -0.22,
    "right_hip_yaw_joint": 0.0,
    "right_hip_roll_joint": 0.05,
    "right_hip_pitch_joint": -0.18,
    "right_knee_pitch_joint": 0.4,
    "right_ankle_pitch_joint": -0.22,
  },
  joint_vel={".*": 0.0},
)

##
# Collision config.
##

# Enable collision on all geoms (the XML uses visual-only geoms with
# contype=0/conaffinity=0, so we must set them here).
#
# condim stays at 3 (NO torsional/spinning friction) on purpose. condim 4 hands
# the policy a torsional reaction torque the real robot cannot provide: the
# stance-phase hip-yaw motion only needs ~0.9 N*m of reaction torque while
# condim 4 supplies ~7 N*m (friction[1] * normal force, and even 0.02 is
# enough), so the policy learns to "pivot on the planted foot" to turn. On
# hardware (effectively torsion-free, reproduced by sim2sim with condim 3) that
# same hip motion spins the foot on the ground and costs 13-15% of the forward
# tracking (TRAINING_NOTES_AMP.md §41.4).
FULL_COLLISION = CollisionCfg(
  geom_names_expr=(".*_collision",),
  contype=1,
  conaffinity=1,
  condim=3,
  friction=(0.6,),
  solref=(0.01, 1),
  priority=0,
)

##
# Final config.
##

RLBOY_ARTICULATION = EntityArticulationInfoCfg(
  actuators=(
    RLBOY_LIGHT_ACTUATOR_CFG,
    RLBOY_HIP_YAW_ACTUATOR_CFG,
    RLBOY_HIP_ROLL_ACTUATOR_CFG,
    RLBOY_STRONG_ACTUATOR_CFG,
  ),
  soft_joint_pos_limit_factor=0.9,
)


def get_rlboy_robot_cfg() -> EntityCfg:
  """Get a fresh RLBoy robot configuration instance."""
  return EntityCfg(
    init_state=INIT_STATE,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=RLBOY_ARTICULATION,
  )


RLBOY_ACTION_SCALE: dict[str, float] = {
  # Hip yaw/roll: 0.25; hip pitch/knee/ankle: 0.25 * 2 = 0.5.
  ".*_hip_yaw_joint": 0.25,
  ".*_hip_roll_joint": 0.25,
  ".*_hip_pitch_joint": 0.5,
  ".*_knee_pitch_joint": 0.5,
  ".*_ankle_pitch_joint": 0.5,
}


if __name__ == "__main__":
  from mjlab.entity.entity import Entity

  robot = Entity(get_rlboy_robot_cfg())
  print(f"RLBoy robot created with {robot.num_joints} joints")
  print(f"Joint names: {[j.name for j in robot.joints]}")
  print(f"Actuators: {[a.name for a in robot.actuators]}")
