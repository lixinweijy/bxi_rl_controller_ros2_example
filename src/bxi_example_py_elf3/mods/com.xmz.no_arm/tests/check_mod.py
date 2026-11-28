#!/usr/bin/env python3
"""Offline only: named feedback and in-memory motor targets; never publishes DDS."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
import yaml

PACKAGE = Path(sys.argv.pop(1)).resolve()
REMOTE = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else None
sys.path.insert(0, str(PACKAGE))
from bxi_example_py_elf3.framework.mod_api import JointLayout, MotorFrame
from bxi_example_py_elf3.framework.joints import (
    JointStateView, JointCommandResolver, JointCommandDefaults, JointDefault,
)
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states
from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine, RemoteEventAdapter

ROOT = Path(__file__).resolve().parents[1]
ID = 'com.xmz.no_arm/walk'
PD = 'com.bxi.basic_actions/pd_brake'
ZERO = 'com.bxi.basic_actions/zero_torque'


def ready(handle):
    handle.request()
    deadline = time.monotonic() + 20
    while handle.status == 'loading' and time.monotonic() < deadline:
        time.sleep(.01)
    if handle.status != 'ready':
        raise AssertionError(f'Resource not ready: {handle.status}, {handle.error}')
    return handle.get()


class NoArmTest(unittest.TestCase):
    def setUp(self):
        self.runtime = load_mod_runtime(yaml.safe_load((PACKAGE/'config/elf3_state_machine.yaml').read_text()),
                                        built_in_root=PACKAGE/'mods', extra_roots=[])
        self.addCleanup(self.runtime.close)
        self.runtime.resources.load_startup()
        self.states = build_robot_states(self.runtime.config, self.runtime.state_factories)
        for state in self.states.values(): state._bind_logger(Mock())
        self.state = self.states[ID]
        self.assertEqual(self.state.policy.status, 'unloaded')
        self.p = ready(self.state.policy)
        self.now = 1_000_000_000
        layout = JointLayout(self.p.names[::-1]+('head_y_joint','head_z_joint'))
        self.joints = JointStateView(layout, np.r_[self.p.default[::-1], [0., 0.]], np.zeros(31), self.now)
        self.ctx = SimpleNamespace(robot_layout=layout, robot_joints=self.joints,
            current_quat_wxyz=np.array([1., 0., 0., 0.]), current_omega=np.zeros(3),
            current_raw_cmd_vel=np.zeros(3), current_cmd_vel=np.zeros(3),
            speed_profiles=self.runtime.config['speed_profiles'], request_state=Mock(return_value=True),
            set_motor_target=Mock(), ros_node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=self.now))))
        self.state.on_prepare(self.ctx, None)

    def test_original_assets_and_no_event_conflicts(self):
        import hashlib
        origin=json.loads((ROOT/'assets/source.json').read_text())['source_sha256']
        for actual, source in (('policy.onnx','no_arm_3k.onnx'),('config.json','config.json')):
            self.assertEqual(hashlib.sha256((ROOT/'assets'/actual).read_bytes()).hexdigest(),origin[source])
        self.assertEqual(self.state.inference_hz, 50)
        self.assertEqual(len(self.p.disabled), 14)
        self.assertEqual(self.p.history.shape, (10,96))
        np.testing.assert_array_equal(self.p.action_scale[self.p.disabled], 0)
        manifests=list((PACKAGE/'mods').rglob('mod.yaml'))
        occupied=[]
        for path in manifests:
            m=yaml.safe_load(path.read_text())
            if m.get('enable'):
                occupied.extend((m['id'],event) for event in m.get('events',{}).values()
                                if event=={'slot':'btn_6','value':1})
        self.assertEqual(occupied,[('com.xmz.no_arm',{'slot':'btn_6','value':1})])
        if REMOTE:
            cfg=yaml.safe_load(REMOTE.read_text())
            rules=[r for r in cfg['outputs']['level'] if r['output']=='btn_6=1']
            self.assertEqual(len(rules),1)
            combos=rules[0]['when']['any']
            self.assertIn(['shoulder.left_event','button.a_event',{'released':'shoulder.right_event'},
                           {'released':'trigger.left_event'},{'released':'trigger.right_event'}],combos)
        self.assertTrue(self.state.manifest['confirm'])

    def test_observation_history_raw_actions_and_clipped_target(self):
        p=self.p
        expected=np.zeros((10,96),np.float32)
        for tick in range(32):
            q=p.default+np.sin(np.arange(29)+tick)*.01
            dq=np.cos(np.arange(29)+tick)*.02
            omega=np.array([.1,-.2,.3])
            cmd=np.array([.2,-.1,.3])
            frame=np.r_[omega,[0,0,-1],cmd,q-p.default,dq,p.previous].astype(np.float32)
            for start in (9,38,67): frame[start+p.disabled]=0
            if tick==0: expected[:]=frame
            else: expected[:-1]=expected[1:]; expected[-1]=frame
            obs=p.observe(p.names[::-1],q[::-1],dq[::-1],[1,0,0,0],omega,cmd)
            np.testing.assert_allclose(obs,expected.reshape(1,-1),atol=1e-7)
            raw=p.session.run([p.output_name],{p.input_name:obs})[0][0]
            target=p.infer(obs)
            np.testing.assert_allclose(target,p.default+p.action_scale*np.clip(raw,-100,100),atol=1e-7)
            np.testing.assert_array_equal(p.previous[p.disabled],0)
        raw=np.full((1,29),120,dtype=np.float32)
        p.session=SimpleNamespace(run=lambda *args:[raw])
        target=p.infer(obs)
        active=np.setdiff1d(np.arange(29),p.disabled)
        np.testing.assert_array_equal(p.previous[active],120)
        np.testing.assert_allclose(target[active],p.default[active]+p.action_scale[active]*100)
        p.observe(p.names,p.default,np.zeros(29),[1,0,0,0],[0,0,0],[0,0,0])
        np.testing.assert_array_equal(p.history[-1,67+active],120)

    def test_final_targets_respect_model_limits_without_changing_history(self):
        p,s=self.p,self.state
        active=np.setdiff1d(np.arange(29),p.disabled)
        for sign in (-1,1):
            p.session=SimpleNamespace(run=lambda *args:[np.full((1,29),sign*120,dtype=np.float32)])
            s.on_command(None)
            frame=s.sample_running_frame(self.ctx,.02,advance=True)
            self.assertFalse(s.faulted)
            np.testing.assert_array_equal(p.previous[active],sign*120)
            self.assertTrue(np.all(frame.qpos>=p.joint_limits[:,0]-2e-7))
            self.assertTrue(np.all(frame.qpos<=p.joint_limits[:,1]+2e-7))
            expected=p.joint_limits[active,1 if sign==1 else 0]
            np.testing.assert_allclose(frame.qpos[active],expected,atol=2e-7)

    def test_full_cycle_positions_velocities_and_preview(self):
        p,s=self.p,self.state
        preview=s.sample_running_frame(self.ctx,.02,advance=False)
        np.testing.assert_allclose(preview.qpos,p.default,atol=1e-7)
        before=p.history.copy()
        for _ in range(2):s.sample_running_frame(self.ctx,.02,advance=False)
        self.assertEqual(s.tick,0)
        np.testing.assert_array_equal(p.history,before)
        self.assertGreater(len(p.arm_positions),2500)
        for tick in range(len(p.arm_positions)):
            self.state.on_command(None)
            frame=s.sample_running_frame(self.ctx,.02,advance=True)
            self.assertFalse(s.faulted)
            np.testing.assert_allclose(frame.qpos[p.arm_indices],p.arm_positions[tick],atol=2e-7)
            np.testing.assert_allclose(frame.vel[p.arm_indices],p.arm_velocities[tick],atol=1e-7)
            np.testing.assert_array_equal(frame.torque,0)
        self.assertEqual(s.tick,0)
        self.assertLessEqual(np.max(abs(p.arm_velocities)),1.2+1e-6)
        self.assertLessEqual(np.max(abs(np.diff(p.arm_velocities,axis=0)))/.02,1.+1e-6)

    def test_remote_timeout_only_clears_walking_and_reentry_restarts(self):
        s,p=self.state,self.p
        self.ctx.current_raw_cmd_vel[:]=[1,-1,1]
        s.on_command(None)
        np.testing.assert_allclose(s.get_cmd_vel(self.ctx),[.5,-.5,.9])
        s.command_received=time.monotonic()-.6
        s.sample_running_frame(self.ctx,.02,advance=True)
        np.testing.assert_array_equal(p.history[-1,6:9],0)
        self.assertEqual(s.tick,1)
        s.on_prepare(self.ctx,None)
        self.assertEqual(s.tick,0)
        self.assertTrue(p.first)
        np.testing.assert_array_equal(p.previous,0)

    def test_fault_zeros_all_31_axes_and_requests_emergency_exit(self):
        for issue in ('stale','layout','nan','quat','tilt','inference'):
            with self.subTest(issue=issue):
                self.ctx.robot_joints=self.joints
                self.ctx.current_quat_wxyz[:]=[1,0,0,0]
                self.ctx.current_omega[:]=0
                self.now=1_000_000_000
                self.state.on_prepare(self.ctx,None)
                session=self.p.session
                if issue=='stale':self.now+=100_000_001
                elif issue=='layout':
                    self.ctx.robot_joints=JointStateView(JointLayout(self.p.names+('head_y_joint','head_z_joint')),
                                                        np.zeros(31),np.zeros(31),self.now)
                elif issue=='nan':self.ctx.current_omega[0]=np.nan
                elif issue=='quat':self.ctx.current_quat_wxyz[:]=0
                elif issue=='tilt':self.ctx.current_quat_wxyz[:]=[0,1,0,0]
                elif issue=='inference':self.p.session=SimpleNamespace(run=Mock(side_effect=RuntimeError('fail')))
                self.state.on_update(self.ctx,.02)
                frame=self.ctx.set_motor_target.call_args.args[0]
                self.assertEqual(frame.layout.dof_num,31)
                for a in (frame.qpos,frame.kp,frame.kd,frame.vel,frame.torque):np.testing.assert_array_equal(a,0)
                self.ctx.request_state.assert_called_with(ZERO,trigger='xmz_no_arm_fault',transition='instant',force=True)
                self.p.session=session

    def test_missing_arm_feedback_and_invalid_parameters_rejected(self):
        self.ctx.robot_joints=JointStateView(JointLayout(self.p.names[1:]),np.zeros(28),np.zeros(28),self.now)
        self.assertFalse(self.state.is_available(self.ctx))
        with self.assertRaisesRegex(ValueError,'29'):self.state.on_prepare(self.ctx,None)
        with self.assertRaisesRegex(ValueError,'29'):
            self.p.observe(self.p.names[1:],np.zeros(28),np.zeros(28),[1,0,0,0],[0,0,0],[0,0,0])
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'config.json'
            cfg=json.loads((ROOT/'assets/config.json').read_text())
            cfg['freeze_arm_input_output']=False
            path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError,'frozen'):
                type(self.p)(path,ROOT/'assets/policy.onnx',ROOT/'assets/arm_cycle.npz')

    def test_subscription_lifecycle(self):
        self.ctx.ros_node.create_subscription=Mock(return_value=object())
        self.ctx.ros_node.destroy_subscription=Mock()
        self.state.on_bind(self.ctx)
        args=self.ctx.ros_node.create_subscription.call_args.args
        self.assertEqual(args[1],'/motion_commands')
        self.state.on_unbind(self.ctx)
        self.ctx.ros_node.destroy_subscription.assert_called_once_with(self.state.subscription)

    def test_real_machine_buttons_blend_and_emergency_interrupt(self):
        ctx=self.ctx
        resolver=JointCommandResolver(ctx.robot_layout,JointCommandDefaults({
            n:JointDefault(position=0.,kp=0.,kd=0.) for n in ('head_y_joint','head_z_joint')}))
        ctx.last_motor_frame=MotorFrame.empty(ctx.robot_layout)
        def resolve(frame,output):
            resolver.resolve_into(frame,output)
            return output
        ctx.resolve_motor_frame=resolve
        ctx.set_motor_target=lambda frame:resolve(frame,ctx.last_motor_frame)
        config=dict(self.runtime.config,graph={})
        machine=RobotStateMachine(ctx,config,self.states,logger=Mock())
        ctx.request_state=machine.request_transition
        adapter=RemoteEventAdapter(config['remote_events'])
        def run(slot,n=1):
            adapter.extract_events(SimpleNamespace())
            events=adapter.extract_events(SimpleNamespace(**{slot:1}))
            for tick in range(n):
                self.state.on_command(None)
                machine.update(.02,events if tick==0 else [])
                machine.update_current_state(.02)
        run('btn_6',40)
        self.assertEqual(machine.current_state_name,ZERO)
        run('btn_3',60)
        self.assertEqual(machine.current_state_name,PD)
        run('btn_6',31)
        self.assertEqual(machine.current_state_name,ID)
        self.assertFalse(machine.in_transition)
        run('btn_3',251)
        self.assertEqual(machine.current_state_name,PD)
        self.assertFalse(machine.in_transition)
        run('btn_6',31)
        self.assertEqual(machine.current_state_name,ID)
        run('btn_3',10)
        self.assertTrue(machine.in_transition)
        run('btn_2',2)
        self.assertEqual(machine.current_state_name,ZERO)
        np.testing.assert_array_equal(ctx.last_motor_frame.kp,0)
        run('btn_6',40)
        self.assertEqual(machine.current_state_name,ZERO)

    def test_portable_direct_and_nested_install(self):
        base=yaml.safe_load((PACKAGE/'config/elf3_state_machine.yaml').read_text())
        for subdir in ('mods/com.xmz.no_arm','mods/private_git_mods/customer/com.xmz.no_arm'):
            with self.subTest(subdir=subdir), tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                shutil.copytree(PACKAGE/'mods/com.bxi.basic_actions',root/'mods/com.bxi.basic_actions')
                shutil.copytree(ROOT,root/subdir)
                code = """
import sys,time,yaml
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states
base=yaml.safe_load(Path(sys.argv[1],'config/elf3_state_machine.yaml').read_text())
rt=load_mod_runtime(base,built_in_root=Path(sys.argv[2]),extra_roots=[])
try:
    state=build_robot_states(rt.config,rt.state_factories)['com.xmz.no_arm/walk']
    h=state.policy
    h.request()
    deadline=time.monotonic()+15
    while h.status=='loading' and time.monotonic()<deadline:time.sleep(.01)
    assert h.status=='ready',str(h.error)
    assert h.get().arm_positions.shape==(2569,14)
finally:rt.close()
"""
                result=subprocess.run([sys.executable,'-c',code,str(PACKAGE),str(root/'mods')],
                                      capture_output=True,text=True,timeout=25)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__=='__main__':unittest.main()
