"""ROS state shared by both manually selected V6 specialists."""
import time
import numpy as np
from communication.msg import MotionCommands
from rclpy.qos import qos_profile_sensor_data
from bxi_example_py_elf3.framework.mod_api import (
    EntryFrameProvider, JointLayout, MotorFrame, RobotControlState, RunningFrameProvider)

ZERO = "com.bxi.basic_actions/zero_torque"


class V6State(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(self, name, state_id, policy):
        super().__init__(name, state_id, resources=(policy,))
        self.policy = policy
        self.command_received = 0.
        self.faulted = False

    def on_bind(self, ctx):
        self.subscription = ctx.ros_node.create_subscription(
            MotionCommands, "/motion_commands", self.on_command, qos_profile_sensor_data)

    def on_unbind(self, ctx):
        ctx.ros_node.destroy_subscription(self.subscription)

    def on_command(self, msg):
        self.command_received = time.monotonic()

    def feedback(self, ctx):
        joints = ctx.robot_joints
        if joints.layout != self.input_layout:
            raise ValueError("V6 joint layout changed")
        age = ctx.ros_node.get_clock().now().nanoseconds - joints.timestamp_ns
        if not -5_000_000 <= age <= 100_000_000:
            raise ValueError("V6 requires joint feedback within 100 ms")
        return joints.position[self.indices], joints.velocity[self.indices]

    def on_prepare(self, ctx, from_state):
        p = self.policy.get()
        self.input_layout = ctx.robot_joints.layout
        self.layout = JointLayout(p.names)
        self.indices = np.array([self.input_layout.index(n) for n in p.names])
        z = np.zeros(ctx.robot_layout.dof_num)
        self.zero_frame = MotorFrame.create(ctx.robot_layout, z, z, z)
        previous = from_state.policy.get() if isinstance(from_state, V6State) else None
        p.reset(previous=previous)
        q, dq = self.feedback(ctx)
        # Validate the current posture without advancing the persistent history.
        p.step(q, dq, ctx.current_quat_wxyz, ctx.current_omega, np.zeros(8))
        p.reset(previous=previous)
        self.faulted = False

    def on_enter(self, ctx):
        self.logger.info(f"V6 {self.policy.get().mode} active: 50 Hz, obs375 -> action15; "
                         "IMU reflex only, base velocity unavailable")

    def get_entry_frame(self, ctx):
        p = self.policy.get()
        return self._motor_frame(ctx, p.nominal, p.kp, p.kd, layout=self.layout)

    def sample_running_frame(self, ctx, dt, *, advance):
        if self.faulted:
            return self.zero_frame
        p = self.policy.get()
        if advance:
            try:
                q, dq = self.feedback(ctx)
                raw = np.asarray(ctx.current_raw_cmd_vel).copy()
                if time.monotonic() - self.command_received > .5:
                    raw[:] = 0.
                command = p.command(raw)
                ctx.current_cmd_vel[:] = command[:3]
                p.step(q, dq, ctx.current_quat_wxyz, ctx.current_omega, command)
            except Exception as exc:
                self.faulted = True
                self.logger.error(f"V6 {p.mode} stopped: {exc}; zero torque")
                return self.zero_frame
        return self._motor_frame(ctx, p.target, p.kp, p.kd, layout=self.layout)

    def on_update(self, ctx, dt):
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))
        if self.faulted:
            ctx.request_state(ZERO, trigger="v6_fault", transition="instant", force=True)
