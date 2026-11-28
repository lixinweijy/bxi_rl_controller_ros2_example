#!/usr/bin/env python3
"""Offline only: synthetic named feedback, no ROS nodes or actuator publication."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

PACKAGE = Path(sys.argv.pop(1)).resolve()
sys.path.insert(0, str(PACKAGE))
from bxi_example_py_elf3.framework.joints import JointLayout, JointStateView
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("arm05_motor_test_state", ROOT / "state.py")
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch.object(mod.time, "monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.make("vibration")

    def make(self, kind, **kwargs):
        self.state = mod.MotorTestState("com.xmz.motor_tests/" + kind, 10, kind=kind, **kwargs)
        self.state._bind_logger(Mock())
        names = tuple(reversed(self.state.layout.names)) + ("head_y_joint", "head_z_joint")
        layout = JointLayout(names)
        joints = JointStateView(layout, np.r_[self.state.center[::-1], [0., 0.]], np.zeros(31), timestamp_ns=0)
        self.ctx = SimpleNamespace(robot_layout=layout, robot_joints=joints,
            current_quat_wxyz=np.array([1., 0., 0., 0.]), current_omega=np.zeros(3),
            ros_node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=0))),
            request_state=Mock(return_value=True), set_motor_target=Mock())
        self.state.on_command(None)
        self.state.on_prepare(self.ctx, None)

    def tick(self, dt=.005, *, follow=True, remote=True):
        if follow:
            self.ctx.robot_joints.position[:29] = self.state.target[::-1]
            self.ctx.robot_joints.velocity[:] = 0
        self.now += dt
        if remote:
            self.state.on_command(None)
        self.state.on_update(self.ctx, dt)
        self.assertFalse(self.state.faulted, self.state.logger.error.call_args)

    def until(self, phase, limit=100000, dt=.005):
        for _ in range(limit):
            if self.state.phase == phase:
                return
            self.tick(dt)
        self.fail(f"Did not reach {phase}: {self.state.phase}")

    def test_named_mapping_and_current_pd(self):
        np.testing.assert_allclose(self.state.start, self.state.center)
        self.assertEqual(self.state.signs[self.state.layout.index("waist_x_joint")], 0)
        for suffix in ("hip_x", "hip_z", "wrist_x", "ankle_x"):
            self.assertEqual(self.state.signs[self.state.layout.index("l_" + suffix + "_joint")], 1)
            self.assertEqual(self.state.signs[self.state.layout.index("r_" + suffix + "_joint")], -1)
        self.assertEqual(self.state.center.shape, (29,))

    def test_complete_sweep_and_return(self):
        self.until("sweep")
        samples = 0
        while self.state.phase == "sweep":
            self.tick()
            delta = self.state.target - self.state.test_center
            self.assertLessEqual(float(np.max(abs(delta))), self.state.amplitude + 1e-7)
            self.assertAlmostEqual(delta[self.state.layout.index("waist_x_joint")], 0.)
            samples += 1
        self.assertGreaterEqual(samples, 60000)
        self.until("done")
        self.ctx.request_state.assert_called_with(mod.PD, trigger="xmz_motor_test_complete", transition="instant")

    def test_rom_covers_29_urdf_joints_and_finishes(self):
        self.make("full_range")
        names = {segment[0] for segment in self.state.segments}
        self.assertEqual(names, set(self.state.layout.names))
        for i, name in enumerate(self.state.layout.names):
            targets = [s[2][i] for s in self.state.segments if s[0] == name]
            self.assertAlmostEqual(min(targets), self.state.safe_lower[i])
            self.assertAlmostEqual(max(targets), self.state.safe_upper[i])
        for name, a, b, duration in self.state.segments:
            self.assertLessEqual(1.875 * float(np.max(abs(b-a))) / duration, self.state.speed + 1e-7)
        self.until("done", dt=.02)
        self.assertEqual(self.state.segment_index, len(self.state.segments))

    def test_stop_from_preparation_sweep_and_rom(self):
        for kind in ("vibration", "full_range"):
            for early in (True, False):
                with self.subTest(kind=kind, early=early):
                    self.make(kind)
                    if not early:
                        self.until("sweep" if kind == "vibration" else "move")
                        for _ in range(20): self.tick()
                    target = self.state.target.copy()
                    self.assertTrue(self.state.on_action(self.ctx, "stop"))
                    np.testing.assert_array_equal(self.state.start, target)
                    self.until("done", dt=.02)

    def test_remote_timeout_returns_to_pd(self):
        for _ in range(110): self.tick(remote=False)
        self.assertEqual(self.state.phase, "return")
        self.until("done")

    def test_rom_stop_at_extreme_returns_via_zero(self):
        self.make("full_range")
        i = self.state.layout.index("l_hip_z_joint")
        self.state.target[:] = self.state.test_center
        self.state.target[i] = self.state.safe_upper[i]
        self.state.phase = "hold"
        self.state.on_action(self.ctx, "stop")
        np.testing.assert_array_equal(self.state.return_goal, self.state.test_center)
        self.until("done", dt=.02)
        np.testing.assert_array_equal(self.state.target, self.state.center)

    def assert_fault_zero(self):
        self.state.on_update(self.ctx, .005)
        self.assertTrue(self.state.faulted)
        frame = self.ctx.set_motor_target.call_args.args[0]
        self.assertEqual(frame.layout.dof_num, 31)
        for a in (frame.qpos, frame.kp, frame.kd, frame.vel, frame.torque):
            np.testing.assert_array_equal(a, 0)
        self.ctx.request_state.assert_called_with(mod.ZERO, trigger="xmz_motor_test_fault", transition="instant", force=True)

    def test_faults_zero_all_robot_fields(self):
        for issue in ("gap", "stale", "nan", "tilt", "limits", "layout"):
            with self.subTest(issue=issue):
                self.make("vibration")
                if issue == "gap": self.now += .051
                if issue == "stale": self.ctx.robot_joints.timestamp_ns = -101_000_000
                if issue == "nan": self.ctx.robot_joints.velocity[0] = np.nan
                if issue == "tilt": self.ctx.current_quat_wxyz[:] = [0., 1., 0., 0.]
                if issue == "limits": self.ctx.robot_joints.position[0] = 20.
                if issue == "layout":
                    self.ctx.robot_joints = JointStateView(JointLayout(tuple(reversed(self.ctx.robot_layout.names))),
                                                          np.zeros(31), np.zeros(31), timestamp_ns=0)
                self.assert_fault_zero()

    def test_bad_parameters_and_missing_joints_rejected(self):
        for kwargs in ({"amplitude_rad": .23}, {"end_hz": 30.}, {"duration_sec": float("nan")},
                       {"mechanical_margin_deg": -1.}, {"range_speed_deg_s": 0.}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                mod.MotorTestState("test", 1, kind="vibration", **kwargs)
        self.ctx.robot_joints = JointStateView(JointLayout(self.ctx.robot_layout.names[1:]),
                                              np.zeros(30), np.zeros(30), timestamp_ns=0)
        with self.assertRaises((KeyError, ValueError)):
            self.state.on_prepare(self.ctx, None)

    def test_failed_preparation_or_return_zeros(self):
        for phase in ("prepare", "return"):
            self.make("full_range")
            if phase == "return": self.state.on_action(self.ctx, "stop")
            self.state.phase_at = self.now - 20
            self.ctx.robot_joints.position[0] += .2
            self.assert_fault_zero()

    def test_actual_state_machine_buttons_and_emergency_zero(self):
        from bxi_example_py_elf3.framework.mod_api import MotorFrame
        from bxi_example_py_elf3.framework.joints import JointCommandResolver, JointCommandDefaults, JointDefault
        from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine, RemoteEventAdapter
        cfg = yaml.safe_load((PACKAGE / "config/elf3_state_machine.yaml").read_text())
        runtime = load_mod_runtime(cfg, built_in_root=PACKAGE / "mods", extra_roots=[])
        self.addCleanup(runtime.close)
        states = build_robot_states(runtime.config, runtime.state_factories)
        for state in states.values(): state._bind_logger(Mock())
        tests = [states["com.xmz.motor_tests/" + kind] for kind in ("vibration", "full_range")]
        resolver = JointCommandResolver(self.ctx.robot_layout, JointCommandDefaults({
            n: JointDefault(position=0., kp=0., kd=0.) for n in ("head_y_joint", "head_z_joint")}))
        self.ctx.last_motor_frame = MotorFrame.empty(self.ctx.robot_layout)
        def resolve(frame, output):
            resolver.resolve_into(frame, output)
            return output
        self.ctx.resolve_motor_frame = resolve
        self.ctx.set_motor_target = lambda frame: resolve(frame, self.ctx.last_motor_frame)
        config = dict(runtime.config, graph={}, initial_state=mod.PD)
        machine = RobotStateMachine(self.ctx, config, states, logger=Mock())
        self.ctx.request_state = machine.request_transition
        adapter = RemoteEventAdapter(config['remote_events'])
        def tick(slot=None):
            self.now += .005
            for state in tests: state.on_command(None)
            adapter.extract_events(SimpleNamespace())
            events = adapter.extract_events(SimpleNamespace(**({slot: 1} if slot else {})))
            machine.update(.005, events)
            machine.update_current_state(.005)
            np.copyto(self.ctx.robot_joints.position, self.ctx.last_motor_frame.qpos)
        for slot, other, kind in (("btn_8", "btn_7", "vibration"), ("btn_7", "btn_8", "full_range")):
            for stop in (slot, "btn_3"):
                self.ctx.robot_joints.position[:29] = self.state.center[::-1]
                tick(slot)
                active = states["com.xmz.motor_tests/" + kind]
                self.assertEqual(machine.current_state_name, active.name)
                self.assertEqual(machine.requested_inference_hz(50), 200)
                tick(other)
                self.assertEqual(machine.current_state_name, active.name)
                tick(stop)
                self.assertEqual(active.phase, "return")
                for _ in range(2000):
                    tick()
                    if machine.current_state_name == mod.PD: break
                self.assertEqual(machine.current_state_name, mod.PD)
            self.ctx.robot_joints.position[:29] = self.state.center[::-1]
            tick(slot)
            tick("btn_2")
            self.assertEqual(machine.current_state_name, mod.ZERO)
            for array in (self.ctx.last_motor_frame.kp, self.ctx.last_motor_frame.kd,
                          self.ctx.last_motor_frame.vel, self.ctx.last_motor_frame.torque):
                np.testing.assert_array_equal(array, 0)
            self.assertTrue(machine.request_transition(mod.PD, transition="instant"))

    def test_manifest_and_runtime_loader(self):
        cfg = yaml.safe_load((PACKAGE / "config/elf3_state_machine.yaml").read_text())
        runtime = load_mod_runtime(cfg, built_in_root=PACKAGE / "mods", extra_roots=[])
        self.addCleanup(runtime.close)
        states = build_robot_states(runtime.config, runtime.state_factories)
        for name in ("vibration", "full_range"):
            self.assertEqual(states["com.xmz.motor_tests/" + name].inference_hz, 200)
        manifest = yaml.safe_load((ROOT / "mod.yaml").read_text())
        self.assertEqual(manifest["events"], {"vibration": {"slot": "btn_8", "value": 1},
                                               "full_range": {"slot": "btn_7", "value": 1}})
        self.assertEqual(len([r for r in manifest["routes"] if r["from"] == mod.PD]), 2)


if __name__ == "__main__":
    unittest.main()
