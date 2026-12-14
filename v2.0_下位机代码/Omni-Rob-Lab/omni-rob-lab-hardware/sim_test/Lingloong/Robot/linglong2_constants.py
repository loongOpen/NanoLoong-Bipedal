"""LingLong2 constants - full-size humanoid with 2-DOF waist.

Joint layout:
  Legs (x2): hip_pitch → hip_roll → hip_yaw → knee → ankle_pitch → ankle_roll  (6 DOF each)
  Waist: waist_yaw_joint → waist_pitch_joint  (2 DOF)
  Total controlled: 14 DOF (legs 12 + waist 2)
"""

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

LINGLONG2_XML: Path = (
  MJLAB_SRC_PATH / "asset_zoo" / "robots" / "LingLong2" / "LingLong2_waist.xml"
)
assert LINGLONG2_XML.exists(), f"XML not found: {LINGLONG2_XML}"


def get_assets(meshdir: str) -> dict[str, bytes]:
  assets: dict[str, bytes] = {}
  update_assets(assets, LINGLONG2_XML.parent / "meshes", meshdir)
  return assets


def get_spec() -> mujoco.MjSpec:
  spec = mujoco.MjSpec.from_file(str(LINGLONG2_XML))
  spec.assets = get_assets(spec.meshdir)
  # Remove XML-defined actuators — mjlab injects its own builtin actuators.
  for act in list(spec.actuators):
    spec.delete(act)
  return spec


##
# Actuator config — PD gains from user specification.
##

# Stiffness (Kp)
STIFFNESS_HIP_PITCH   = 280.0
STIFFNESS_HIP_ROLL    = 240.0
STIFFNESS_HIP_YAW     = 150.0
STIFFNESS_KNEE        = 280.0
STIFFNESS_ANKLE_PITCH = 100.0
STIFFNESS_ANKLE_ROLL  =  50.0
STIFFNESS_WAIST_YAW   = 200.0
STIFFNESS_WAIST_PITCH = 200.0

# Damping (Kd)
DAMPING_HIP_PITCH   = 14.0
DAMPING_HIP_ROLL    = 14.0
DAMPING_HIP_YAW     =  5.0
DAMPING_KNEE        = 14.0
DAMPING_ANKLE_PITCH =  5.0
DAMPING_ANKLE_ROLL  =  5.0
DAMPING_WAIST_YAW   =  5.0
DAMPING_WAIST_PITCH =  5.0

# Effort limits (from XML ctrlrange, symmetric).
EFFORT_HIP_PITCH   = 330.0
EFFORT_HIP_ROLL    = 150.0
EFFORT_HIP_YAW     = 130.0
EFFORT_KNEE        = 150.0
EFFORT_ANKLE_PITCH =  90.0
EFFORT_ANKLE_ROLL  =  90.0
EFFORT_WAIST_YAW   = 130.0
EFFORT_WAIST_PITCH = 130.0

ARMATURE = 0.003

# Left leg actuators.
LINGLONG2_ACTUATOR_LEFT_HIP_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_pitch",),
  stiffness=STIFFNESS_HIP_PITCH,
  damping=DAMPING_HIP_PITCH,
  effort_limit=EFFORT_HIP_PITCH,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_LEFT_HIP_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_roll",),
  stiffness=STIFFNESS_HIP_ROLL,
  damping=DAMPING_HIP_ROLL,
  effort_limit=EFFORT_HIP_ROLL,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_LEFT_HIP_YAW = BuiltinPositionActuatorCfg(
  target_names_expr=("left_hip_yaw",),
  stiffness=STIFFNESS_HIP_YAW,
  damping=DAMPING_HIP_YAW,
  effort_limit=EFFORT_HIP_YAW,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_LEFT_KNEE = BuiltinPositionActuatorCfg(
  target_names_expr=("left_knee",),
  stiffness=STIFFNESS_KNEE,
  damping=DAMPING_KNEE,
  effort_limit=EFFORT_KNEE,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_LEFT_ANKLE_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("left_ankle_pitch",),
  stiffness=STIFFNESS_ANKLE_PITCH,
  damping=DAMPING_ANKLE_PITCH,
  effort_limit=EFFORT_ANKLE_PITCH,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_LEFT_ANKLE_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("left_ankle_roll",),
  stiffness=STIFFNESS_ANKLE_ROLL,
  damping=DAMPING_ANKLE_ROLL,
  effort_limit=EFFORT_ANKLE_ROLL,
  armature=ARMATURE,
)

# Right leg actuators.
LINGLONG2_ACTUATOR_RIGHT_HIP_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("right_hip_pitch",),
  stiffness=STIFFNESS_HIP_PITCH,
  damping=DAMPING_HIP_PITCH,
  effort_limit=EFFORT_HIP_PITCH,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_RIGHT_HIP_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("right_hip_roll",),
  stiffness=STIFFNESS_HIP_ROLL,
  damping=DAMPING_HIP_ROLL,
  effort_limit=EFFORT_HIP_ROLL,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_RIGHT_HIP_YAW = BuiltinPositionActuatorCfg(
  target_names_expr=("right_hip_yaw",),
  stiffness=STIFFNESS_HIP_YAW,
  damping=DAMPING_HIP_YAW,
  effort_limit=EFFORT_HIP_YAW,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_RIGHT_KNEE = BuiltinPositionActuatorCfg(
  target_names_expr=("right_knee",),
  stiffness=STIFFNESS_KNEE,
  damping=DAMPING_KNEE,
  effort_limit=EFFORT_KNEE,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_RIGHT_ANKLE_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("right_ankle_pitch",),
  stiffness=STIFFNESS_ANKLE_PITCH,
  damping=DAMPING_ANKLE_PITCH,
  effort_limit=EFFORT_ANKLE_PITCH,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_RIGHT_ANKLE_ROLL = BuiltinPositionActuatorCfg(
  target_names_expr=("right_ankle_roll",),
  stiffness=STIFFNESS_ANKLE_ROLL,
  damping=DAMPING_ANKLE_ROLL,
  effort_limit=EFFORT_ANKLE_ROLL,
  armature=ARMATURE,
)

# Waist actuators.
LINGLONG2_ACTUATOR_WAIST_YAW = BuiltinPositionActuatorCfg(
  target_names_expr=("waist_yaw_joint",),
  stiffness=STIFFNESS_WAIST_YAW,
  damping=DAMPING_WAIST_YAW,
  effort_limit=EFFORT_WAIST_YAW,
  armature=ARMATURE,
)
LINGLONG2_ACTUATOR_WAIST_PITCH = BuiltinPositionActuatorCfg(
  target_names_expr=("waist_pitch_joint",),
  stiffness=STIFFNESS_WAIST_PITCH,
  damping=DAMPING_WAIST_PITCH,
  effort_limit=EFFORT_WAIST_PITCH,
  armature=ARMATURE,
)

##
# Initial state (keyframe) — from user specification.
##

HOME_KEYFRAME = EntityCfg.InitialStateCfg(
  pos=(0, 0, 0.93),  # XML base_link spawn height
  joint_pos={
    "left_hip_pitch":   -0.23,
    "left_hip_roll":     0.0,
    "left_hip_yaw":     -0.0,
    "left_knee":         0.3,
    "left_ankle_pitch": -0.14,
    "left_ankle_roll":   0.0,
    "right_hip_pitch":  -0.23,
    "right_hip_roll":   -0.0,
    "right_hip_yaw":     0.0,
    "right_knee":        0.3,
    "right_ankle_pitch": -0.14,
    "right_ankle_roll":  0.0,
    
    "waist_yaw_joint":   0.0,
    "waist_pitch_joint": 0.0,
  },
  joint_vel={".*": 0.0},
)

##
# Collision config — use cylinder/box geoms (mesh geoms have contype=0).
##

FULL_COLLISION = CollisionCfg(
  geom_names_expr=(".*",),
  condim={
    r"^(left|right)_foot_collision$": 3,
    ".*": 1,
  },
  priority={
    r"^(left|right)_foot_collision$": 1,
  },
  friction={
    r"^(left|right)_foot_collision$": (0.8,),
  },
)

##
# Action scale — 0.25 rad uniform for all joints.
##

LINGLONG2_ACTION_SCALE: dict[str, float] = {
  "left_hip_pitch":    0.25,
  "left_hip_roll":     0.25,
  "left_hip_yaw":      0.25,
  "left_knee":         0.25,
  "left_ankle_pitch":  0.25,
  "left_ankle_roll":   0.25,
  "right_hip_pitch":   0.25,
  "right_hip_roll":    0.25,
  "right_hip_yaw":     0.25,
  "right_knee":        0.25,
  "right_ankle_pitch": 0.25,
  "right_ankle_roll":  0.25,
  "waist_yaw_joint":   0.25,
  "waist_pitch_joint": 0.25,
}

##
# Articulation.
##

def _make_delayed(base_cfg: BuiltinPositionActuatorCfg) -> DelayedActuatorCfg:
  return DelayedActuatorCfg(
    base_cfg=base_cfg,
    delay_target="position",
    delay_min_lag=0,
    delay_max_lag=4,
    delay_hold_prob=0.5,
    delay_update_period=50,
  )


LINGLONG2_ARTICULATION = EntityArticulationInfoCfg(
  actuators=(
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_HIP_PITCH),
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_HIP_ROLL),
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_HIP_YAW),
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_KNEE),
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_ANKLE_PITCH),
    _make_delayed(LINGLONG2_ACTUATOR_LEFT_ANKLE_ROLL),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_HIP_PITCH),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_HIP_ROLL),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_HIP_YAW),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_KNEE),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_ANKLE_PITCH),
    _make_delayed(LINGLONG2_ACTUATOR_RIGHT_ANKLE_ROLL),
    _make_delayed(LINGLONG2_ACTUATOR_WAIST_YAW),
    _make_delayed(LINGLONG2_ACTUATOR_WAIST_PITCH),
  ),
  soft_joint_pos_limit_factor=0.9,
)


def get_linglong2_robot_cfg() -> EntityCfg:
  """Get a fresh LingLong2 robot configuration instance."""
  return EntityCfg(
    init_state=HOME_KEYFRAME,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=LINGLONG2_ARTICULATION,
  )
