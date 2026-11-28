#!/usr/bin/env python3
"""Synthetic feedback and real CPU ONNX; never creates a ROS node or sends commands."""
import ast
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
import yaml

PACKAGE=Path(sys.argv.pop(1)).resolve()
REFERENCE=Path(sys.argv.pop(1)).resolve() if len(sys.argv)>1 else None
sys.path.insert(0,str(PACKAGE))
from bxi_example_py_elf3.framework.joints import JointLayout,JointStateView
from bxi_example_py_elf3.framework.mod_api import MotorFrame
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states


class V6Tests(unittest.TestCase):
    def setUp(self):
        cfg=yaml.safe_load((PACKAGE/'config/elf3_state_machine.yaml').read_text())
        self.runtime=load_mod_runtime(cfg,built_in_root=PACKAGE/'mods',extra_roots=[])
        self.addCleanup(self.runtime.close)
        self.runtime.resources.load_startup()
        self.states=build_robot_states(self.runtime.config,self.runtime.state_factories)
        self.stance=self.states['com.xmz.v6_stance/stance']
        self.omni=self.states['com.xmz.v6_omni/omni']
        for s in self.states.values():s._bind_logger(Mock())
        self.p=self.stance.policy.get()
        self.layout=JointLayout(tuple(reversed(self.p.names))+('head_y_joint','head_z_joint'))
        self.ctx=SimpleNamespace(robot_layout=self.layout,
            robot_joints=JointStateView(self.layout,np.r_[self.p.nominal[::-1],[0.,0.]],np.zeros(31),timestamp_ns=0),
            current_quat_wxyz=np.array([1.,0.,0.,0.]), current_omega=np.zeros(3),
            current_raw_cmd_vel=np.zeros(3),current_cmd_vel=np.zeros(3),
            ros_node=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=0))),
            set_motor_target=Mock(),request_state=Mock(return_value=True))

    def test_contract_shapes_zero_padded_history_and_arms(self):
        for state in (self.stance,self.omni):
            p=state.policy.get();state.on_prepare(self.ctx,None)
            state.on_command(None);frame=state.sample_running_frame(self.ctx,.02,advance=True)
            self.assertEqual(state.inference_hz,50)
            self.assertEqual(p.core.obs_hist.shape,(5,75))
            np.testing.assert_array_equal(p.core.obs_hist[:-1],0)
            np.testing.assert_array_equal(frame.qpos[15:],p.nominal[15:])
            np.testing.assert_allclose(frame.kp,p.kp)
            np.testing.assert_allclose(frame.kd,p.kd)
            np.testing.assert_array_equal(frame.vel,0)
            np.testing.assert_array_equal(frame.torque,0)
            self.assertEqual(frame.layout.names,p.names)

    def test_reference_controller_exact_observation_and_action(self):
        if REFERENCE is None:self.skipTest('Pass v6_final to compare original controller')
        from xmz_v6 import robot_cfg_v6 as cfg
        import math
        from typing import Optional,Tuple
        tree=ast.parse((REFERENCE/'eval_v6_fsm.py').read_text())
        tree.body=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef))
                   and n.name in ('DualSpecialistFSMController','quat_rot_inv','quat_to_rpy')]
        namespace={**vars(cfg),'np':np,'math':math,'Optional':Optional,'Tuple':Tuple}
        exec(compile(tree,'original_v6_controller','exec'),namespace)
        for state in (self.stance,self.omni):
            p=state.policy.get();reference=namespace['DualSpecialistFSMController'](None,None)
            reference.sess_stance=p.session if p.mode=='stance' else None
            reference.sess_omni=p.session if p.mode=='omni' else None
            reference.reset();p.reset()
            for i in range(100):
                q=p.nominal+np.sin(np.arange(29)+i)*.01
                dq=np.cos(np.arange(29)+i)*.03
                omega=np.array([.02,.01,.03]);command=p.command([.4,0.,0.])
                linear=np.r_[reference.cmd_filt[:2],0.]
                expected=reference.step(omega,linear,np.array([0.,0.,-1.]),1.33,q,dq,command,force_mode=p.mode)
                p.step(q,dq,[1,0,0,0],omega,command)
                np.testing.assert_array_equal(p.core.obs_hist,reference.obs_hist)
                np.testing.assert_allclose(p.core.last_action,expected,atol=1e-6)

    def test_commands_squat_limit_and_idle_clock(self):
        p=self.omni.policy.get()
        np.testing.assert_allclose(p.command([1,-1,1])[:3],[.5,-.3,.9])
        self.assertEqual(p.command([0,0,0])[7],0)
        self.assertAlmostEqual(float(self.p.command([1,0,0])[3]),-.28)
        self.assertEqual(self.p.command([-1,0,0])[3],0)
        for _ in range(50):
            self.p.step(self.p.nominal,np.zeros(29),[1,0,0,0],[0,0,0],self.p.command([1,0,0]))
        self.assertEqual(self.p.core.cmd_filt[7],0)
        self.assertAlmostEqual(float(self.p.core.cmd_filt[3]),-.28,places=6)

    def test_target_limits_and_no_old_wrist_offsets(self):
        p=self.omni.policy.get()
        p.core._infer=lambda *a:np.r_[np.full(7,-6.),-6.,0.,np.full(6,-6.)].astype(np.float32)
        q=p.step(p.nominal,np.zeros(29),[1,0,0,0],[0,0,0],p.command([0,0,0]))
        self.assertTrue(np.all(q>=p.lower-1e-6));self.assertTrue(np.all(q<=p.upper+1e-6))
        self.assertGreaterEqual(q[p.names.index('l_ankle_y_joint')],-.760001)
        for name in ('l_wrist_x_joint','r_wrist_x_joint'):self.assertEqual(q[p.names.index(name)],0.)

    def test_preview_handover_and_reset(self):
        self.stance.on_prepare(self.ctx,None);self.stance.on_command(None)
        self.stance.sample_running_frame(self.ctx,.02,advance=True)
        before=self.p.core.obs_hist.copy()
        self.stance.sample_running_frame(self.ctx,.02,advance=False)
        np.testing.assert_array_equal(self.p.core.obs_hist,before)
        self.omni.on_prepare(self.ctx,self.stance)
        np.testing.assert_array_equal(self.omni.policy.get().core.obs_hist,before)
        self.omni.on_prepare(self.ctx,None)
        np.testing.assert_array_equal(self.omni.policy.get().core.obs_hist,0)

    def test_stale_remote_clears_velocity_and_squat(self):
        self.ctx.current_raw_cmd_vel[:]=1.
        for s in (self.stance,self.omni):
            s.on_prepare(self.ctx,None)
            s.command_received=0.
            s.sample_running_frame(self.ctx,.02,advance=True)
            np.testing.assert_array_equal(s.policy.get().core.cmd_filt[:5],0)

    def test_invalid_feedback_zeroes_all_fields(self):
        for issue in ('stale','nan','tilt','layout'):
            with self.subTest(issue=issue):
                self.stance.on_prepare(self.ctx,None)
                original=self.ctx.robot_joints
                if issue=='stale':original.timestamp_ns=-101_000_000
                if issue=='nan':self.ctx.current_omega[0]=np.nan
                if issue=='tilt':self.ctx.current_quat_wxyz[:]=[0.,1.,0.,0.]
                if issue=='layout':self.ctx.robot_joints=JointStateView(JointLayout(tuple(reversed(self.layout.names))),np.zeros(31),np.zeros(31),timestamp_ns=0)
                self.stance.on_update(self.ctx,.02)
                self.assertTrue(self.stance.faulted)
                frame=self.ctx.set_motor_target.call_args.args[0]
                self.assertEqual(frame.layout.dof_num,31)
                for a in (frame.qpos,frame.kp,frame.kd,frame.vel,frame.torque):np.testing.assert_array_equal(a,0)
                self.ctx.robot_joints=original;original.timestamp_ns=0
                self.ctx.current_omega[:]=0.;self.ctx.current_quat_wxyz[:]=[1.,0.,0.,0.]

    def test_real_state_machine_rt_buttons_and_returns(self):
        from bxi_example_py_elf3.framework.joints import JointCommandResolver,JointCommandDefaults,JointDefault
        from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine,RemoteEventAdapter
        resolver=JointCommandResolver(self.layout,JointCommandDefaults({
            n:JointDefault(position=0.,kp=0.,kd=0.) for n in ('head_y_joint','head_z_joint')}))
        self.ctx.last_motor_frame=MotorFrame.empty(self.layout)
        def resolve(frame,out):resolver.resolve_into(frame,out);return out
        self.ctx.resolve_motor_frame=resolve
        self.ctx.set_motor_target=lambda frame:resolve(frame,self.ctx.last_motor_frame)
        machine=RobotStateMachine(self.ctx,dict(self.runtime.config,graph={},initial_state='com.bxi.basic_actions/pd_brake'),self.states,logger=Mock())
        self.ctx.request_state=machine.request_transition
        adapter=RemoteEventAdapter(self.runtime.config['remote_events'])
        for value,target in [(5,self.stance.name),(7,self.omni.name),(5,self.stance.name)]:
            adapter.extract_events(SimpleNamespace())
            events=adapter.extract_events(SimpleNamespace(btn_10=value))
            for i in range(65):
                self.stance.on_command(None);self.omni.on_command(None)
                machine.update(.02,events if i==0 else [])
                machine.update_current_state(.02)
                self.ctx.robot_joints.position[:]=self.ctx.last_motor_frame.qpos
                if i==5:
                    self.assertTrue(np.any(self.states[target].policy.get().core.obs_hist))
            self.assertEqual(machine.current_state_name,target)
            self.assertFalse(machine.in_transition)
            self.assertEqual(machine.requested_inference_hz(50),50)
        machine.update(.02,['com.bxi.basic_actions/pd_brake'])
        for _ in range(110):machine.update(.02,[]);machine.update_current_state(.02)
        self.assertEqual(machine.current_state_name,'com.bxi.basic_actions/pd_brake')
        self.assertTrue(machine.request_transition(self.omni.name,transition='instant'))
        machine.update(.02,['com.bxi.basic_actions/zero_torque'])
        machine.update_current_state(.02)
        for a in (self.ctx.last_motor_frame.kp,self.ctx.last_motor_frame.kd,self.ctx.last_motor_frame.torque):np.testing.assert_array_equal(a,0)


if __name__=='__main__':unittest.main()
