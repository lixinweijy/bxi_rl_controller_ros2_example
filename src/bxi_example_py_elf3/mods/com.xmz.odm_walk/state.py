"""Named feedback and CPU ONNX for the two XiBaoShi ODM policies."""
import time
import numpy as np
from communication.msg import MotionCommands
from rclpy.qos import qos_profile_sensor_data
from bxi_example_py_elf3.framework.mod_api import (
    EntryFrameProvider, JointLayout, MotorFrame, RobotControlState, RunningFrameProvider)

ZERO = 'com.bxi.basic_actions/zero_torque'


class OdmState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(self, name, state_id, policy):
        super().__init__(name, state_id, resources=(policy,))
        self.policy = policy
        self.command_received = 0.
        self.faulted = False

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
        p = self.policy.get()
        return self._publish_cmd_vel(ctx, np.clip(command, p.ranges[:, 0], p.ranges[:, 1]))

    def observe(self, ctx, command):
        joints = ctx.robot_joints
        if joints.layout != self.input_layout:
            raise ValueError('ODM joint layout changed during control')
        age = ctx.ros_node.get_clock().now().nanoseconds - joints.timestamp_ns
        if not -5_000_000 <= age <= 100_000_000:
            raise ValueError('ODM requires all joint feedback within 100 ms')
        p = self.policy.get()
        return p.observe(p.names, joints.position[self.indices], joints.velocity[self.indices],
                         ctx.current_quat_wxyz, ctx.current_omega, command)

    def on_prepare(self, ctx, from_state):
        p = self.policy.get()
        self.input_layout = ctx.robot_joints.layout
        if not set(p.names).issubset(self.input_layout.names):
            raise ValueError('ODM requires all 29 joints including real arm feedback')
        self.layout = JointLayout(p.names)
        self.indices = np.array([self.input_layout.index(n) for n in p.names])
        z = np.zeros(ctx.robot_layout.dof_num)
        self.zero_frame = MotorFrame.create(ctx.robot_layout, z, z, z)
        p.reset()
        self.observe(ctx, np.zeros(3))
        p.reset()
        self.target = p.default.copy()
        self.faulted = False

    def on_enter(self, ctx):
        self.logger.info(f'{self.name}: XiBaoShi 50Hz CPU, obs960 -> action29; own PD/history')

    def get_entry_frame(self, ctx):
        p = self.policy.get()
        return self._motor_frame(ctx, p.default, p.kp, p.kd, layout=self.layout)

    def sample_running_frame(self, ctx, dt, *, advance):
        if self.faulted:
            return self.zero_frame
        p = self.policy.get()
        if advance:
            try:
                observation = self.observe(ctx, self.get_cmd_vel(ctx))
                self.target = p.limit_target(p.infer(observation))
            except Exception as exc:
                self.faulted = True
                self.logger.error(f'ODM stopped: {exc}; zero torque')
                return self.zero_frame
        return self._motor_frame(ctx, self.target, p.kp, p.kd, layout=self.layout)

    def on_update(self, ctx, dt):
        self._apply_frame(ctx, self.sample_running_frame(ctx, dt, advance=True))
        if self.faulted:
            ctx.request_state(ZERO, trigger='odm_fault', transition='instant', force=True)
