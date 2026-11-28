"""Unified BXI ELF4 29-DoF Physical Contract (V6 Dual-Specialist).

CRITICAL: Both specialists (pi_stance_squat and pi_omni_step) MUST share the exact same
JOINT_NAMES_29, DEFAULT_DOF_POS_29, KP_29, KD_29, and ACTION_SCALE_15 so Supervisor FSM
handover is 100% continuous with zero torque discontinuity!
"""
from __future__ import annotations

import os
from pathlib import Path
import numpy as np

_ROOT = Path(os.environ.get("ELF4_ROOT", Path(__file__).resolve().parent.parent))
USD_PATH = str(_ROOT / "assets/elf4_clean/elf4_29dof.usd")
MJCF_PATH = str(_ROOT / "assets/elf4_clean/elf4_29dof_mujoco.xml")

JOINT_NAMES_29: tuple[str, ...] = (
    "waist_y_joint", "waist_x_joint", "waist_z_joint",
    "l_hip_y_joint", "l_hip_x_joint", "l_hip_z_joint",
    "l_knee_y_joint", "l_ankle_y_joint", "l_ankle_x_joint",
    "r_hip_y_joint", "r_hip_x_joint", "r_hip_z_joint",
    "r_knee_y_joint", "r_ankle_y_joint", "r_ankle_x_joint",
    "l_shoulder_y_joint", "l_shoulder_x_joint", "l_shoulder_z_joint",
    "l_elbow_y_joint", "l_wrist_x_joint", "l_wrist_y_joint", "l_wrist_z_joint",
    "r_shoulder_y_joint", "r_shoulder_x_joint", "r_shoulder_z_joint",
    "r_elbow_y_joint", "r_wrist_x_joint", "r_wrist_y_joint", "r_wrist_z_joint",
)

LOWER_JOINT_NAMES_15: tuple[str, ...] = JOINT_NAMES_29[:15]
ARM_JOINT_NAMES_14: tuple[str, ...] = JOINT_NAMES_29[15:]

STAND_TORSO_Z = 1.330

DEFAULT_DOF_POS_29 = np.array([
    0.0, 0.0, 0.0,
    -0.25, -0.01, 0.06, 0.50, -0.25, 0.0,
    -0.25,  0.01, -0.06, 0.50, -0.25, 0.0,
    0.0,  0.15, 0.0, 1.15, 0.0, 0.0, 0.0,
    0.0, -0.15, 0.0, 1.15, 0.0, 0.0, 0.0,
], dtype=np.float32)

# Unified PD gains: ankle Kd upgraded (3.5->5.0, 2.0->2.5) to kill 1-2Hz squat inverted-pendulum wobble
KP_29 = np.array([
    160.0, 160.0, 160.0,
    240.0, 200.0,  80.0, 240.0,  50.0,  28.0,
    240.0, 200.0,  80.0, 240.0,  50.0,  28.0,
     80.0,  80.0,  35.0,  65.0,  25.0,  20.0,  20.0,
     80.0,  80.0,  35.0,  65.0,  25.0,  20.0,  20.0,
], dtype=np.float32)

KD_29 = np.array([
    10.0, 10.0, 10.0,
    14.0, 12.0,  5.0, 14.0,  5.0,  2.5,
    14.0, 12.0,  5.0, 14.0,  5.0,  2.5,
     4.5,  4.5,  2.0,  4.0,  1.5,  1.2,  1.2,
     4.5,  4.5,  2.0,  4.0,  1.5,  1.2,  1.2,
], dtype=np.float32)

EFFORT_LIMIT_29 = np.array([
    150.0, 150.0, 170.0,
    320.0, 230.0,  75.0, 320.0, 100.0,  40.0,
    320.0, 230.0,  75.0, 320.0, 100.0,  40.0,
     75.0,  75.0,  35.0,  50.0,  20.0,  15.0,  15.0,
     75.0,  75.0,  35.0,  50.0,  20.0,  15.0,  15.0,
], dtype=np.float32)

ARMATURE_29 = np.array([
    0.035, 0.035, 0.035,
    0.060, 0.045, 0.015, 0.060, 0.018, 0.010,
    0.060, 0.045, 0.015, 0.060, 0.018, 0.010,
    0.015, 0.015, 0.005, 0.010, 0.005, 0.005, 0.005,
    0.015, 0.015, 0.005, 0.010, 0.005, 0.005, 0.005,
], dtype=np.float32)

# Unified action scale: tightened ankle scales (0.20 / 0.18) for zero-jitter torque control
ACTION_SCALE_15 = np.array([
    0.25, 0.20, 0.25,
    0.35, 0.25, 0.25, 0.35, 0.20, 0.18,
    0.35, 0.25, 0.25, 0.35, 0.20, 0.18,
], dtype=np.float32)

# Unified V6 observation dimensions (shared by BOTH specialists!)
SINGLE_OBS_DIM = 75
OBS_HIST_LEN = 5
ACTOR_OBS_DIM = SINGLE_OBS_DIM * OBS_HIST_LEN  # 375
PRIV_OBS_DIM = 47
CRITIC_OBS_DIM = ACTOR_OBS_DIM + PRIV_OBS_DIM  # 422
ACTION_DIM = 15


def make_elf4_articulation_cfg(enable_self_collisions: bool = True):
    """Build Isaac Lab ArticulationCfg lazily (after AppLauncher)."""
    import isaaclab.sim as sim_utils
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import ArticulationCfg

    init_pos_dict = {name: float(DEFAULT_DOF_POS_29[i]) for i, name in enumerate(JOINT_NAMES_29)}
    kp_dict = {name: float(KP_29[i]) for i, name in enumerate(JOINT_NAMES_29)}
    kd_dict = {name: float(KD_29[i]) for i, name in enumerate(JOINT_NAMES_29)}
    eff_dict = {name: float(EFFORT_LIMIT_29[i]) for i, name in enumerate(JOINT_NAMES_29)}
    arm_dict = {name: float(ARMATURE_29[i]) for i, name in enumerate(JOINT_NAMES_29)}

    return ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=USD_PATH,
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=enable_self_collisions,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=4,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, STAND_TORSO_Z + 0.01),
            joint_pos=init_pos_dict,
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.92,
        actuators={
            "all_joints": ImplicitActuatorCfg(
                joint_names_expr=[".*_joint"],
                effort_limit_sim=eff_dict,
                velocity_limit_sim=20.0,
                stiffness=kp_dict,
                damping=kd_dict,
                armature=arm_dict,
                friction=0.05,
            ),
        },
    )
