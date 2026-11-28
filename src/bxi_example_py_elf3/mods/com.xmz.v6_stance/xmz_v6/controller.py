"""V6 delivery controller, evaluator removed; optional linear velocity for ARM."""
import math
from typing import Optional, Tuple
import numpy as np
import onnxruntime as ort
from .robot_cfg_v6 import *

def quat_rot_inv(q_wxyz: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = q_wxyz
    qvec = np.array([x, y, z], dtype=np.float64)
    t = 2.0 * np.cross(qvec, v)
    return v - w * t + np.cross(qvec, t)


def quat_to_rpy(q_wxyz: np.ndarray) -> Tuple[float, float, float]:
    w, x, y, z = q_wxyz
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class DualSpecialistFSMController:
    """Supervisor FSM managing pi_stance_squat + pi_omni_step with isomorphic 375-D obs_history
    and 0.24s linear action cross-fade + reflex push takeover."""

    def __init__(self, stance_onnx: Optional[str], omni_onnx: Optional[str]):
        self.sess_stance = ort.InferenceSession(stance_onnx, providers=["CPUExecutionProvider"]) if stance_onnx else None
        self.sess_omni = ort.InferenceSession(omni_onnx, providers=["CPUExecutionProvider"]) if omni_onnx else None
        self.control_dt = 0.02
        self.action_clip = 6.0
        self.reset()

    def reset(self):
        self.obs_hist = np.zeros((OBS_HIST_LEN, SINGLE_OBS_DIM), dtype=np.float32)
        self.last_action = np.zeros(ACTION_DIM, dtype=np.float32)
        self.cmd_filt = np.zeros(8, dtype=np.float32)
        self.gait_phase = 0.0
        self.prev_freq = 1.45
        self.prev_h = 0.085
        self.phase_draining = False
        self.drain_timer = 0.0
        self.push_stepping = False
        self.push_calm_timer = 0.0
        self.push_timer = 0.0
        self.step_count = 0
        # FSM state: "stance" | "omni"
        self.mode = "stance" if self.sess_stance is not None else "omni"
        self.fade_steps = 0
        self.fade_total = 12  # 0.24s cross-fade
        self.fade_from = self.mode

    def _infer(self, sess, obs_flat: np.ndarray) -> np.ndarray:
        out = sess.run(["actions"], {"obs": obs_flat[None, :]})[0][0]
        return np.clip(out, -self.action_clip, self.action_clip).astype(np.float32)

    def step(
        self,
        ang_vel_b: np.ndarray,
        lin_vel_b: np.ndarray,
        proj_grav_b: np.ndarray,
        root_z: float,
        q29: np.ndarray,
        dq29: np.ndarray,
        cmd_goal_8: np.ndarray,
        force_mode: Optional[str] = None,
    ) -> np.ndarray:
        dt = self.control_dt
        # Slew commands
        self.cmd_filt[0] += np.clip(cmd_goal_8[0] - self.cmd_filt[0], -1.4 * dt, 1.4 * dt)
        self.cmd_filt[1] += np.clip(cmd_goal_8[1] - self.cmd_filt[1], -1.0 * dt, 1.0 * dt)
        self.cmd_filt[2] += np.clip(cmd_goal_8[2] - self.cmd_filt[2], -2.2 * dt, 2.2 * dt)
        self.cmd_filt[3] += np.clip(cmd_goal_8[3] - self.cmd_filt[3], -0.30 * dt, 0.30 * dt)
        self.cmd_filt[4] += np.clip(cmd_goal_8[4] - self.cmd_filt[4], -0.40 * dt, 0.40 * dt)

        want_walk = cmd_goal_8[7] > 0.5
        # ARM example has no measured base linear velocity; retain IMU reflex gates.
        vel_dev = 0.0 if lin_vel_b is None else float(np.linalg.norm(lin_vel_b[:2] - self.cmd_filt[:2]))
        ang_xy = float(np.linalg.norm(ang_vel_b[:2]))
        ori_dev = float(math.hypot(proj_grav_b[0] + math.sin(self.cmd_filt[4]), proj_grav_b[1]))
        in_squat_cmd = (abs(cmd_goal_8[3]) > 0.03) or (abs(self.cmd_filt[3]) > 0.03) or (abs(cmd_goal_8[4]) > 0.05)

        self.step_count += 1
        if in_squat_cmd:
            self.push_stepping = False
            self.push_timer = 0.0
        # Reflex push detection (pitch-compensated, post-warmup & gated outside intentional squat!)
        reflex_push = (self.step_count >= 35) and (not in_squat_cmd) and ((vel_dev > 0.22) or (ang_xy > 0.55) or (ori_dev > 0.28))

        if force_mode is not None:
            target_mode = force_mode
        elif self.sess_stance is None:
            target_mode = "omni"
        elif self.sess_omni is None:
            target_mode = "stance"
        else:
            if want_walk or self.push_stepping or (self.mode == "stance" and reflex_push):
                target_mode = "omni"
            elif (not want_walk) and (not self.push_stepping) and (not self.phase_draining) and vel_dev < 0.08 and ang_xy < 0.20:
                target_mode = "stance"
            else:
                target_mode = self.mode

        if target_mode != self.mode:
            self.fade_from = self.mode
            self.mode = target_mode
            self.fade_steps = self.fade_total if (target_mode == "stance") else 4  # instant reflex takeover to omni!

        # Update gait phase & symmetry-breaking push wakeup when in omni mode
        if self.mode == "omni":
            if (not want_walk) and (not self.push_stepping) and ((vel_dev > 0.18) or (ang_xy > 0.45) or (ori_dev > 0.14)):
                go_left = (lin_vel_b is not None and lin_vel_b[1] > 0.05) or (proj_grav_b[1] < -0.04)
                self.gait_phase = 0.50 if go_left else 0.00
                self.push_stepping = True
                self.push_calm_timer = 0.0
            if want_walk:
                self.push_stepping = False
            if self.push_stepping:
                self.push_timer += dt
                if (vel_dev < 0.08 and ang_xy < 0.20 and ori_dev < 0.08) or (self.push_timer >= 2.2):
                    self.push_calm_timer += dt
                    if self.push_calm_timer >= 0.35 or self.push_timer >= 2.2:
                        self.push_stepping = False
                        self.push_timer = 0.0
                else:
                    self.push_calm_timer = 0.0

            want_clock = want_walk or self.push_stepping
            was_clock = self.cmd_filt[7] > 0.5
            if (not want_clock) and was_clock and (not self.phase_draining):
                self.phase_draining = True
                self.drain_timer = 0.35
            if self.phase_draining:
                self.drain_timer -= dt

            des_f = cmd_goal_8[5] if want_walk else (1.80 if self.push_stepping else self.prev_freq)
            des_h = cmd_goal_8[6] if want_walk else (0.080 if self.push_stepping else self.prev_h)
            if want_clock:
                self.prev_freq, self.prev_h = des_f, des_h

            old_p = self.gait_phase
            eff_f = des_f if (want_clock or self.phase_draining) else 0.0
            eff_h = des_h if (want_clock or self.phase_draining) else 0.0
            new_p = (old_p + eff_f * dt) % 1.0
            if self.phase_draining and ((old_p < 0.5 <= new_p) or (new_p < old_p) or (self.drain_timer <= 0.0)):
                self.phase_draining = False

            clk = want_clock or self.phase_draining
            self.cmd_filt[5] = eff_f if clk else 0.0
            self.cmd_filt[6] = eff_h if clk else 0.0
            self.cmd_filt[7] = 1.0 if clk else 0.0
            self.gait_phase = new_p if clk else 0.0
        else:
            self.cmd_filt[5:8] = 0.0
            self.gait_phase = 0.0
            self.push_stepping = False
            self.phase_draining = False

        # Build isomorphic 75-D observation
        cmd_scaled = np.array([
            self.cmd_filt[0], self.cmd_filt[1], self.cmd_filt[2],
            self.cmd_filt[3] * 2.0, self.cmd_filt[4] * 2.0,
            self.cmd_filt[5] * 0.5, self.cmd_filt[6] * 10.0, self.cmd_filt[7],
        ], dtype=np.float32)
        if self.cmd_filt[7] > 0.5:
            sin_p, cos_p = math.sin(2.0 * math.pi * self.gait_phase), math.cos(2.0 * math.pi * self.gait_phase)
        else:
            sin_p, cos_p = 0.0, 1.0

        q_rel_15 = (q29[:15] - DEFAULT_DOF_POS_29[:15]).astype(np.float32)
        dq_15 = (dq29[:15] * 0.05).astype(np.float32)
        arm_rel_14 = (q29[15:] - DEFAULT_DOF_POS_29[15:]).astype(np.float32)

        single = np.concatenate([
            (ang_vel_b * 0.25).astype(np.float32),
            proj_grav_b.astype(np.float32),
            cmd_scaled,
            np.array([sin_p, cos_p], dtype=np.float32),
            q_rel_15,
            dq_15,
            self.last_action,
            arm_rel_14,
        ])
        self.obs_hist = np.roll(self.obs_hist, shift=-1, axis=0)
        self.obs_hist[-1] = single
        obs_flat = self.obs_hist.reshape(-1)

        # Inference + cross-fade
        if self.fade_steps > 0 and self.sess_stance is not None and self.sess_omni is not None:
            a_st = self._infer(self.sess_stance, obs_flat)
            a_om = self._infer(self.sess_omni, obs_flat)
            alpha = 1.0 - (self.fade_steps / float(self.fade_total if self.mode == "stance" else 4))
            act = (1.0 - alpha) * (a_om if self.mode == "stance" else a_st) + alpha * (a_st if self.mode == "stance" else a_om)
            self.fade_steps -= 1
        elif self.mode == "stance":
            act = self._infer(self.sess_stance, obs_flat)
        else:
            act = self._infer(self.sess_omni, obs_flat)

        self.last_action = act.astype(np.float32)
        return self.last_action


