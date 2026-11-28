"""The xmz checkpoint's named-joint observation and action contract."""

import json

import numpy as np
import onnxruntime as ort


class NoArmPolicy:
    def __init__(self, config_path, policy_path, motion_path):
        self.cfg = json.loads(config_path.read_text())
        if self.cfg["freeze_arm_input_output"] is not True:
            raise ValueError("Expected frozen arm actor inputs/outputs")
        self.names = tuple(self.cfg["joint_order"])
        if len(self.names) != 29 or len(set(self.names)) != 29:
            raise ValueError("ELF4 policy requires 29 unique joints")
        self.disabled = np.array([self.names.index(name) for name in
                                  ([name for name in self.names if any(part in name for part in ("shoulder", "elbow", "wrist"))]
                                   if self.cfg["freeze_arm_input_output"] else [])], dtype=np.intp)
        self.default = np.array([self.cfg["default_joint_pos"][name] for name in self.names])
        self.kp = [float(self.cfg["joint_control"][name]["stiffness"]) for name in self.names]
        self.kd = [float(self.cfg["joint_control"][name]["damping"]) for name in self.names]
        self.ranges = np.array([self.cfg["command_ranges"][key] for key in
                                ("lin_vel_x", "lin_vel_y", "ang_vel_z")])
        self.action_scale = np.array([self.cfg["action_scale"][n] for n in self.names])
        self.period = self.cfg["physics_dt"] * self.cfg["decimation"]
        self.history = np.zeros((self.cfg["actor_history"], 96), dtype=np.float32)
        if self.history.shape != (10, 96):
            raise ValueError("ELF4 checkpoint requires 10x96 history")
        self.previous = np.zeros(29, dtype=np.float32)
        self.raw_action = np.zeros(29, dtype=np.float32)
        self.first = True
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(policy_path), sess_options=options,
                                           providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or inputs[0].shape != [1, 960] or inputs[0].type != "tensor(float)":
            raise ValueError("Expected a float32 [1, 960] policy input")
        if len(outputs) != 1 or outputs[0].shape != [1, 29]:
            raise ValueError("Expected one [1, 29] policy output")
        self.input_name, self.output_name = inputs[0].name, outputs[0].name
        if not all(np.isfinite(v).all() for v in
                   (self.default, self.kp, self.kd, self.action_scale, self.ranges)):
            raise ValueError("Nonfinite XMZ parameters")
        if (np.any(np.asarray(self.kp) < 0) or np.any(np.asarray(self.kd) < 0)
                or not np.isclose(self.period, .02)):
            raise ValueError("Invalid XMZ gains, action scale or policy period")
        self.arm_indices = self.disabled
        self.arm_names = tuple(self.names[i] for i in self.arm_indices)
        legs = np.ones(29, dtype=bool)
        legs[self.arm_indices] = False
        if (len(self.arm_indices) != 14 or np.any(self.action_scale[self.arm_indices] != 0)
                or np.any(self.action_scale[legs] <= 0)):
            raise ValueError("Expected exactly 14 frozen arms and 15 active waist/leg joints")
        with np.load(motion_path, allow_pickle=False) as motion:
            policy_names = tuple(motion['policy_joint_names'].tolist())
            if policy_names != self.names:
                raise ValueError('Policy limit joint order does not match the model')
            self.joint_limits = motion['policy_joint_ranges'].copy()
            if (self.joint_limits.shape != (29, 2) or not np.isfinite(self.joint_limits).all()
                    or np.any(self.joint_limits[:, 0] >= self.joint_limits[:, 1])
                    or np.any(self.default < self.joint_limits[:, 0])
                    or np.any(self.default > self.joint_limits[:, 1])):
                raise ValueError('Invalid policy joint limits')
            names = tuple(motion['joint_names'].tolist())
            if set(names) != set(self.arm_names) or len(names) != 14:
                raise ValueError("Arm motion joint names do not match the policy")
            order = [names.index(n) for n in self.arm_names]
            self.arm_positions = motion['positions'][:, order].copy()
            self.arm_velocities = motion['velocities'][:, order].copy()
            limits = motion['joint_ranges'][order]
            if not np.isclose(float(motion['control_dt'].item()), self.period):
                raise ValueError("Arm motion must run at the policy's 50 Hz")
        q, dq = self.arm_positions, self.arm_velocities
        if (q.ndim != 2 or q.shape[1] != 14 or len(q) < 2 or dq.shape != q.shape
                or limits.shape != (14, 2) or not np.isfinite(q).all() or not np.isfinite(dq).all()
                or not np.isfinite(limits).all() or np.any(limits[:, 0] >= limits[:, 1])):
            raise ValueError("Invalid arm motion arrays")
        nominal = self.default[self.arm_indices]
        if (not np.allclose(q[[0, -1]], nominal, atol=1e-6, rtol=0)
                or not np.allclose(dq[[0, -1]], 0, atol=1e-6, rtol=0)
                or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])
                or np.max(np.abs(dq)) > 1.2 + 1e-6
                or np.max(np.abs(np.diff(q, axis=0))) / self.period > 1.2 + 1e-6
                or np.max(np.abs(np.diff(dq, axis=0))) / self.period > 1.0 + 1e-6):
            raise ValueError("Arm motion endpoints, limits or speed/acceleration are invalid")
        # Complete first-run CPU initialization before the resource becomes ready.
        self.infer(np.zeros((1, 960), dtype=np.float32))
        self.reset()

    def reset(self):
        self.history.fill(0)
        self.previous.fill(0)
        self.raw_action.fill(0)
        self.first = True

    def observe(self, names, position, velocity, quat_wxyz, angular_velocity, command):
        if len(names) != 29 or len(set(names)) != 29 or set(names) != set(self.names):
            raise ValueError("Feedback must contain all 29 named policy joints")
        if len(position) != len(names) or len(velocity) != len(names):
            raise ValueError("Joint position/velocity lengths must match names")
        indices = [self.names.index(name) for name in names]
        q, dq = self.default.copy(), np.zeros(29)
        q[indices], dq[indices] = position, velocity
        quat = np.asarray(quat_wxyz, dtype=np.float64)
        omega = np.asarray(angular_velocity, dtype=np.float64)
        cmd = np.asarray(command, dtype=np.float64)
        if quat.shape != (4,) or omega.shape != (3,) or cmd.shape != (3,):
            raise ValueError("Invalid IMU or command dimensions")
        if not all(np.isfinite(value).all() for value in (q, dq, quat, omega, cmd)):
            raise ValueError("Nonfinite policy input")
        norm = np.linalg.norm(quat)
        if not 0.9 <= norm <= 1.1:
            raise ValueError("Invalid IMU quaternion norm")
        quat = quat / norm
        gravity = np.array([0., 0., -1.])
        t = 2 * np.cross(quat[1:], gravity)
        gravity = gravity - quat[0] * t + np.cross(quat[1:], t)
        if -gravity[2] < np.cos(self.cfg["max_tilt_angle_rad"]):
            raise ValueError("Robot tilt exceeds the policy's safety threshold")
        cmd = np.clip(cmd, self.ranges[:, 0], self.ranges[:, 1])
        scales = self.cfg["obs_scales"]
        frame = np.concatenate((omega * scales["ang_vel"], gravity * scales["projected_gravity"],
                                cmd * scales["commands"], (q - self.default) * scales["joint_pos"],
                                dq * scales["joint_vel"], self.previous * scales["actions"])).astype(np.float32)
        # Mask only the actor input; real feedback remains available to PD and safety checks.
        frame[9 + self.disabled] = 0
        frame[38 + self.disabled] = 0
        frame[67 + self.disabled] = 0
        if self.first:
            self.history[:] = frame
            self.first = False
        else:
            self.history[:-1] = self.history[1:]
            self.history[-1] = frame
        return np.clip(self.history.reshape(1, -1), -self.cfg["clip_observations"],
                       self.cfg["clip_observations"])

    def infer(self, observation):
        action = self.session.run([self.output_name], {self.input_name: observation})[0]
        if action.shape != (1, 29) or not np.isfinite(action).all():
            raise ValueError("Invalid policy actions")
        self.raw_action[:] = action[0]
        self.previous[:] = action[0]
        self.previous[self.disabled] = 0
        return self.default + self.action_scale * np.clip(
            self.previous, -self.cfg["clip_actions"], self.cfg["clip_actions"]).astype(np.float64)
