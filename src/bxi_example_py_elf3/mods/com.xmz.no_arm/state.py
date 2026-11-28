"""Named 29-axis control: frozen-arm actor plus independent arm trajectory."""
import time

import numpy as np
from communication.msg import MotionCommands
from rclpy.qos import qos_profile_sensor_data

from bxi_example_py_elf3.framework.mod_api import (
    EntryFrameProvider, JointCommandComposer, JointCommandLayer, JointLayout,
    JointTargetBuffer, MotorFrame, RobotControlState, RunningFrameProvider,
)

ZERO = 'com.bxi.basic_actions/zero_torque'


class NoArmState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(self, name, state_id, policy):
        super().__init__(name, state_id, resources=(policy,))
        self.policy = policy
        self.command_received = 0.0
        self.faulted = False
        self.tick = 0

    def on_bind(self, ctx):
        self.subscription = ctx.ros_node.create_subscription(
            MotionCommands, '/motion_commands', self.on_command, qos_profile_sensor_data)

    def on_unbind(self, ctx):
        ctx.ros_node.destroy_subscription(self.subscription)

    def on_command(self, msg):
        self.command_received = time.monotonic()

    def get_cmd_vel(self, ctx):
        command = super().get_cmd_vel(ctx)
        if time.monotonic() - self.command_received > .5:
            command[:] = 0
        policy = self.policy.get()
        return self._publish_cmd_vel(ctx, np.clip(command, policy.ranges[:, 0], policy.ranges[:, 1]))

    @staticmethod
    def check_feedback(ctx):
        joints = ctx.robot_joints
        age = ctx.ros_node.get_clock().now().nanoseconds - joints.timestamp_ns
        if not -5_000_000 <= age <= 100_000_000:
            raise ValueError(f'No-arm joint feedback must be fresh within 100 ms (age={age/1e6:.3f}ms)')
        if not np.isfinite(joints.position).all() or not np.isfinite(joints.velocity).all():
            raise ValueError('Nonfinite joint feedback')
        quat, omega = np.asarray(ctx.current_quat_wxyz), np.asarray(ctx.current_omega)
        if (quat.shape != (4,) or omega.shape != (3,) or not np.isfinite(quat).all()
                or not np.isfinite(omega).all() or not .9 <= np.linalg.norm(quat) <= 1.1):
            raise ValueError('Invalid torso IMU feedback')
        quat = quat / np.linalg.norm(quat)
        if 1-2*(quat[1]**2+quat[2]**2) < np.cos(1.0):
            raise ValueError('Robot tilt exceeds the original 1 rad threshold')

    def is_available(self, ctx):
        try:
            self.check_feedback(ctx)
        except (ValueError, RuntimeError):
            return False
        return self.policy.status != 'ready' or set(self.policy.get().names).issubset(
            ctx.robot_joints.layout.names)

    def on_prepare(self, ctx, from_state):
        self.check_feedback(ctx)
        policy = self.policy.get()
        self.input_layout = ctx.robot_joints.layout
        layout = JointLayout.create(policy.names, label='XMZ waist/legs and arm cycle')
        if layout.missing_from(self.input_layout):
            raise ValueError('No-arm mode requires feedback for all 29 joints including both arms')
        self.indices = np.array([self.input_layout.index(n) for n in policy.names], dtype=np.intp)
        self.position, self.velocity = np.empty(29), np.empty(29)
        self.actor = JointTargetBuffer(layout)
        self.actor.update(policy.default, policy.kp, policy.kd)
        self.arms = JointTargetBuffer(JointLayout(policy.arm_names))
        self.arms.update(policy.default[policy.arm_indices], np.asarray(policy.kp)[policy.arm_indices],
                         np.asarray(policy.kd)[policy.arm_indices])
        self.composer = JointCommandComposer(layout, (
            JointCommandLayer('actor', self.actor.view),
            JointCommandLayer('arm_cycle', self.arms.view, override=True)))
        zeros = np.zeros(ctx.robot_layout.dof_num, dtype=np.float32)
        self.zero_frame = MotorFrame.create(ctx.robot_layout, zeros, zeros, zeros)
        self.tick, self.faulted = 0, False
        policy.reset()

    def on_enter(self, ctx):
        policy = self.policy.get()
        self.logger.info(f'XMZ no-arm 3k active: 29 real joints, 50Hz CPU; '
                         f'clap/raise/wave loop {len(policy.arm_positions)*policy.period:.2f}s')

    def get_entry_frame(self, ctx):
        p = self.policy.get()
        return self._motor_frame(ctx, p.default, p.kp, p.kd, layout=self.actor.layout)

    def sample_running_frame(self, ctx, dt, *, advance):
        if self.faulted:
            return self.zero_frame
        p = self.policy.get()
        if advance:
            try:
                self.check_feedback(ctx)
                joints = ctx.robot_joints
                if joints.layout != self.input_layout:
                    raise ValueError('No-arm joint layout changed during control')
                np.take(joints.position, self.indices, out=self.position)
                np.take(joints.velocity, self.indices, out=self.velocity)
                obs = p.observe(p.names, self.position, self.velocity, ctx.current_quat_wxyz,
                                ctx.current_omega, self.get_cmd_vel(ctx))
                self.actor.update_position(np.clip(p.infer(obs), p.joint_limits[:, 0], p.joint_limits[:, 1]))
                self.arms.update_position(p.arm_positions[self.tick])
                frame = self.composer.compose()
                frame.vel.fill(0)
                frame.vel[p.arm_indices] = p.arm_velocities[self.tick]
                self.tick = (self.tick+1) % len(p.arm_positions)
            except Exception as exc:
                self.faulted = True
                self.logger.error(f'XMZ no-arm stopped: {exc}; zero torque')
                return self.zero_frame
        else:
            frame = self.composer.frame
            # Preparation establishes a valid nominal preview without advancing the clip.
            if self.tick == 0:
                frame = self.composer.compose()
        return frame

    def on_update(self, ctx, dt):
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))
        if self.faulted:
            ctx.request_state(ZERO, trigger='xmz_no_arm_fault', transition='instant', force=True)
