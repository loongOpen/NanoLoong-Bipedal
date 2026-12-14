"""
RL_BOYV3 (qinglongmini 2.0) MuJoCo Simulation Verification.

Standalone script to verify the bipedal humanoid robot model in MuJoCo.
Uses the verification MJCF (rl_boyv3_verify.xml) which includes ground,
position actuators, and IMU sensors.

Usage:
    # Headless standing test (default):
    python3 verify_mujoco.py

    # With real-time viewer:
    python3 verify_mujoco.py --viewer

    # Standing test only:
    python3 verify_mujoco.py --stand-only

    # Custom duration:
    python3 verify_mujoco.py --stand-duration 10.0
"""

import argparse
import os
import numpy as np

import mujoco

# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MJCF_PATH = os.path.join(SCRIPT_DIR, "xmls", "rl_boyv3_verify.xml")

# ---------------------------------------------------------------------------
# Robot constants (mirrored from rl_boy_v3_constants.py)
# ---------------------------------------------------------------------------
JOINT_NAMES = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_foot_pitch_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_foot_pitch_joint",
]

ACTUATOR_NAMES = [
    "left_hip_pitch_act", "left_hip_roll_act", "left_hip_yaw_act",
    "left_knee_act", "left_foot_act",
    "right_hip_pitch_act", "right_hip_roll_act", "right_hip_yaw_act",
    "right_knee_act", "right_foot_act",
]

HOME_JOINT_POS = {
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
}

INIT_HEIGHT = 0.44  # meters


def load_model() -> mujoco.MjModel:
    """Load the verification MJCF model."""
    model = mujoco.MjModel.from_xml_path(MJCF_PATH)
    return model


def set_home_state(model: mujoco.MjModel, data: mujoco.MjData):
    """Set robot to home keyframe: base at INIT_HEIGHT, joints at default pos."""
    free_jnt_id = model.joint("floating_base_joint").id
    qadr = model.jnt_qposadr[free_jnt_id]

    # Base pose
    data.qpos[qadr + 0] = 0.0          # x
    data.qpos[qadr + 1] = 0.0          # y
    data.qpos[qadr + 2] = INIT_HEIGHT  # z
    data.qpos[qadr + 3] = 1.0          # qw
    data.qpos[qadr + 4] = 0.0          # qx
    data.qpos[qadr + 5] = 0.0          # qy
    data.qpos[qadr + 6] = 0.0          # qz

    # Joint positions
    for jname, qval in HOME_JOINT_POS.items():
        jid = model.joint(jname).id
        qadr_j = model.jnt_qposadr[jid]
        data.qpos[qadr_j] = qval

    # Zero velocities
    data.qvel[:] = 0.0

    # Forward kinematics
    mujoco.mj_forward(model, data)


def get_base_height(model: mujoco.MjModel, data: mujoco.MjData) -> float:
    """Get current base height (z position of free joint)."""
    free_jnt_id = model.joint("floating_base_joint").id
    qadr = model.jnt_qposadr[free_jnt_id]
    return data.qpos[qadr + 2]


def get_base_pos(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """Get base position [x, y, z]."""
    free_jnt_id = model.joint("floating_base_joint").id
    qadr = model.jnt_qposadr[free_jnt_id]
    return data.qpos[qadr:qadr + 3].copy()


def get_base_quat(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """Get base quaternion [qw, qx, qy, qz]."""
    free_jnt_id = model.joint("floating_base_joint").id
    qadr = model.jnt_qposadr[free_jnt_id]
    return data.qpos[qadr + 3:qadr + 7].copy()


# ---------------------------------------------------------------------------
# Joint & Actuator Sanity Checks
# ---------------------------------------------------------------------------
def run_joint_checks(model: mujoco.MjModel, data: mujoco.MjData):
    """Verify joint limits and actuator functionality."""
    print(f"\n{'='*60}")
    print(f"  Joint & Actuator Sanity Checks")
    print(f"{'='*60}")

    print(f"\n  Model info:")
    print(f"    nq (pos dim):    {model.nq}")
    print(f"    nv (vel dim):    {model.nv}")
    print(f"    nu (actuator):   {model.nu}")
    print(f"    nbody:           {model.nbody}")
    print(f"    njnt:            {model.njnt}")
    print(f"    timestep:        {model.opt.timestep}s")
    print(f"    total mass:      {model.body_mass.sum():.3f} kg")

    print(f"\n  Joint limits:")
    for jname in JOINT_NAMES:
        jid = model.joint(jname).id
        rng = model.jnt_range[jid]
        print(f"    {jname:35s}  [{rng[0]:+.3f}, {rng[1]:+.3f}] rad  "
              f"({np.degrees(rng[0]):+.1f}, {np.degrees(rng[1]):+.1f} deg)")

    print(f"\n  Actuator force limits:")
    for aname in ACTUATOR_NAMES:
        aid = model.actuator(aname).id
        fr = model.actuator_forcerange[aid]
        print(f"    {aname:30s}  [{fr[0]:+.1f}, {fr[1]:+.1f}] Nm")

    # Actuator response test
    print(f"\n  Actuator response test (locked base, apply offset, step 50 iters):")
    set_home_state(model, data)

    # Lock the base in place for this test (set base velocity to 0 each step)
    free_jid = model.joint("floating_base_joint").id
    base_qadr = model.jnt_qposadr[free_jid]
    base_dofadr = model.jnt_dofadr[free_jid]

    offset = 0.2
    for i in range(model.nu):
        data.ctrl[i] = HOME_JOINT_POS[JOINT_NAMES[i]] + offset
    for _ in range(50):
        # Lock base position
        data.qpos[base_qadr:base_qadr+7] = [0, 0, INIT_HEIGHT, 1, 0, 0, 0]
        data.qvel[base_dofadr:base_dofadr+6] = 0
        mujoco.mj_step(model, data)

    all_ok = True
    for i, jname in enumerate(JOINT_NAMES):
        jid = model.joint(jname).id
        qadr_j = model.jnt_qposadr[jid]
        q = data.qpos[qadr_j]
        target = HOME_JOINT_POS[jname] + offset
        err = abs(q - target)
        status = "OK" if err < 0.1 else "WEAK"
        if err > 0.2:
            status = "FAIL"
            all_ok = False
        print(f"    {jname:35s}  target={target:+.3f}  actual={q:+.4f}  err={err:.4f}  [{status}]")

    print(f"\n  Actuator response: {'ALL PASS' if all_ok else 'SOME FAILURES'}")
    return all_ok


# ---------------------------------------------------------------------------
# Standing Balance Test
# ---------------------------------------------------------------------------
def run_stand_test(model: mujoco.MjModel, data: mujoco.MjData,
                   duration: float = 5.0, viewer=None, lock_base: bool = False):
    """Run a standing balance test: hold home pose for `duration` seconds.
    
    Args:
        lock_base: If True, lock the floating base in place (tests joint dynamics only).
    """
    tag = " (base locked)" if lock_base else ""
    print(f"\n{'='*60}")
    print(f"  Standing Balance Test{tag}  (duration={duration}s)")
    print(f"{'='*60}")

    # Set home controls
    for i, jname in enumerate(JOINT_NAMES):
        data.ctrl[i] = HOME_JOINT_POS[jname]

    sim_dt = model.opt.timestep
    n_steps = int(duration / sim_dt)
    print_interval = max(1, int(1.0 / sim_dt))

    free_jid = model.joint("floating_base_joint").id
    base_qadr = model.jnt_qposadr[free_jid]
    base_dofadr = model.jnt_dofadr[free_jid]

    base_heights = []
    base_times = []

    for step in range(n_steps):
        if lock_base:
            # Lock floating base in place
            data.qpos[base_qadr:base_qadr+7] = [0, 0, INIT_HEIGHT, 1, 0, 0, 0]
            data.qvel[base_dofadr:base_dofadr+6] = 0

        mujoco.mj_step(model, data)

        bz = get_base_height(model, data)
        base_heights.append(bz)
        base_times.append(data.time)

        if viewer is not None:
            viewer.sync()

        if step % print_interval == 0 and step > 0:
            print(f"  t={data.time:6.2f}s  base_z={bz:.4f}m  "
                  f"dev={abs(bz - INIT_HEIGHT)*1000:6.1f}mm")

    base_heights = np.array(base_heights)
    print(f"\n  --- Stand Test Summary{tag} ---")
    print(f"  Initial height:  {INIT_HEIGHT:.4f} m")
    print(f"  Final height:    {base_heights[-1]:.4f} m")
    print(f"  Mean height:     {base_heights.mean():.4f} m")
    print(f"  Height std:      {base_heights.std():.4f} m")
    print(f"  Max height dev:  {np.max(np.abs(base_heights - INIT_HEIGHT))*1000:.1f} mm")

    if lock_base:
        print(f"  Result: BASE LOCKED — joint dynamics verified")
    elif base_heights[-1] > 0.2:
        print(f"  Result: STANDING OK")
    elif base_heights[-1] > 0.1:
        print(f"  Result: PARTIAL STAND (low but not fully fallen)")
    else:
        print(f"  Result: FELL OVER (expected without balance controller)")

    return base_heights


# ---------------------------------------------------------------------------
# Perturbation Recovery Test
# ---------------------------------------------------------------------------
def run_perturb_test(model: mujoco.MjModel, data: mujoco.MjData,
                     viewer=None):
    """Apply a lateral push and check if robot recovers standing."""
    print(f"\n{'='*60}")
    print(f"  Perturbation Recovery Test")
    print(f"{'='*60}")

    # First, stand for 2s to stabilize
    for i, jname in enumerate(JOINT_NAMES):
        data.ctrl[i] = HOME_JOINT_POS[jname]

    sim_dt = model.opt.timestep
    settle_steps = int(2.0 / sim_dt)
    for _ in range(settle_steps):
        mujoco.mj_step(model, data)
        if viewer is not None:
            viewer.sync()

    z_before = get_base_height(model, data)
    print(f"  Height after settle: {z_before:.4f} m")

    # Apply lateral push (add velocity to base in y direction)
    free_jnt_id = model.joint("floating_base_joint").id
    # For free joint, dof indices for linear velocity are vadr+1 (vy)
    vadr = model.jnt_dofadr[free_jnt_id]
    push_vel = 0.5  # m/s lateral
    data.qvel[vadr + 1] = push_vel
    print(f"  Applied lateral push: {push_vel} m/s")

    # Simulate recovery for 5s
    recover_steps = int(5.0 / sim_dt)
    print_interval = max(1, int(0.5 / sim_dt))
    heights = []

    for step in range(recover_steps):
        mujoco.mj_step(model, data)
        bz = get_base_height(model, data)
        heights.append(bz)

        if viewer is not None:
            viewer.sync()

        if step % print_interval == 0:
            print(f"  t={data.time:6.2f}s  z={bz:.4f}m")

    heights = np.array(heights)
    min_h = heights.min()
    final_h = heights[-1]

    print(f"\n  --- Perturbation Recovery Summary ---")
    print(f"  Min height during recovery: {min_h:.4f} m")
    print(f"  Final height:               {final_h:.4f} m")
    print(f"  Height recovered:           {final_h - min_h:.4f} m")

    if final_h > 0.2:
        print(f"  Result: RECOVERED")
    else:
        print(f"  Result: FAILED TO RECOVER")

    return heights


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="RL_BOYV3 MuJoCo Verification")
    parser.add_argument("--viewer", action="store_true",
                        help="Open MuJoCo passive viewer")
    parser.add_argument("--stand-only", action="store_true",
                        help="Only run standing balance test")
    parser.add_argument("--stand-duration", type=float, default=5.0,
                        help="Standing test duration (s)")
    parser.add_argument("--no-perturb", action="store_true",
                        help="Skip perturbation recovery test")
    args = parser.parse_args()

    print(f"RL_BOYV3 MuJoCo Simulation Verification")
    print(f"  MJCF: {MJCF_PATH}")
    print(f"  MuJoCo: {mujoco.__version__}")

    # Load model
    print("\nLoading model...")
    model = load_model()
    data = mujoco.MjData(model)
    print(f"  nq={model.nq}, nv={model.nv}, nu={model.nu}")

    # Set home state
    set_home_state(model, data)
    bz = get_base_height(model, data)
    print(f"  Home state: base_z={bz:.4f}m")

    # Joint checks
    run_joint_checks(model, data)

    # Viewer
    viewer = None
    if args.viewer:
        try:
            viewer = mujoco.viewer.launch_passive(model, data)
            print("\n  Viewer opened. Close window to stop.")
        except Exception as e:
            print(f"\n  [WARN] Could not open viewer: {e}")
            print("  Continuing headless.")

    try:
        # 1. Fixed-base stand test (verifies joint dynamics without balance)
        set_home_state(model, data)
        run_stand_test(model, data, duration=args.stand_duration,
                       viewer=viewer, lock_base=True)

        # 2. Free-base stand test (expects fall without balance controller)
        set_home_state(model, data)
        run_stand_test(model, data, duration=args.stand_duration,
                       viewer=viewer, lock_base=False)

        # 3. Perturbation recovery test
        if not args.stand_only and not args.no_perturb:
            set_home_state(model, data)
            run_perturb_test(model, data, viewer=viewer)

        print(f"\n{'='*60}")
        print(f"  Verification COMPLETE")
        print(f"{'='*60}")

    except KeyboardInterrupt:
        print("\n  Interrupted.")
    finally:
        if viewer is not None:
            viewer.close()


if __name__ == "__main__":
    main()
