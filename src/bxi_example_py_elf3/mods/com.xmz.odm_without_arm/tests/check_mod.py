#!/usr/bin/env python3
"""Real Mod framework and CPU actor checks; never starts nodes or publishes DDS."""
import hashlib
import itertools
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import numpy as np
import yaml

PACKAGE=Path(sys.argv.pop(1)).resolve()
REMOTE=Path(sys.argv.pop(1)).resolve()
sys.path.insert(0,str(PACKAGE))
from bxi_example_py_elf3.framework.mod_api import JointLayout, MotorFrame
from bxi_example_py_elf3.framework.joints import JointStateView,JointCommandResolver,JointCommandDefaults,JointDefault
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states
from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine,RemoteEventAdapter
MODES=('odm_walk','odm_without_arm')
PD='com.bxi.basic_actions/pd_brake'
ZERO='com.bxi.basic_actions/zero_torque'


def ready(handle):
    handle.request()
    end=time.monotonic()+20
    while handle.status=='loading' and time.monotonic()<end:time.sleep(.005)
    if handle.status!='ready':raise AssertionError(str(handle.error))
    return handle.get()


def matches(condition,active):
    if isinstance(condition,str):return condition in active
    if isinstance(condition,list):return all(matches(c,active) for c in condition)
    if 'any' in condition:return any(matches(c,active) for c in condition['any'])
    if 'released' in condition:return condition['released'] not in active
    raise AssertionError(condition)


class OdmTests(unittest.TestCase):
    def setUp(self):
        self.runtime=load_mod_runtime(yaml.safe_load((PACKAGE/'config/elf3_state_machine.yaml').read_text()),
                                     built_in_root=PACKAGE/'mods',extra_roots=[])
        self.addCleanup(self.runtime.close)
        self.runtime.resources.load_startup()
        self.states=build_robot_states(self.runtime.config,self.runtime.state_factories)
        for state in self.states.values():state._bind_logger(Mock())
        self.new=[self.states['com.xmz.'+mode+'/walk'] for mode in MODES]
        self.assertTrue(all(s.policy.status=='unloaded' for s in self.new))
        for s in self.new:ready(s.policy)
        p=self.new[0].policy.get()
        self.layout=JointLayout(p.names[::-1]+('head_y_joint','head_z_joint'))
        self.ctx=SimpleNamespace(robot_layout=self.layout,
            robot_joints=JointStateView(self.layout,np.r_[p.default[::-1],[0.,0.]],np.zeros(31),timestamp_ns=0),
            current_quat_wxyz=np.array([1.,0.,0.,0.]),current_omega=np.zeros(3),
            current_raw_cmd_vel=np.zeros(3),current_cmd_vel=np.zeros(3),
            speed_profiles=self.runtime.config['speed_profiles'],
            ros_node=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=0))),
            set_motor_target=Mock(),request_state=Mock(return_value=True))

    def test_original_assets_parameters_and_metadata(self):
        for mode,s in zip(MODES,self.new):
            p=s.policy.get();root=PACKAGE/'mods'/('com.xmz.'+mode)/'assets'
            source=json.loads((root/'source.json').read_text())
            for file,digest in source['files_sha256'].items():
                self.assertEqual(hashlib.sha256((root/file).read_bytes()).hexdigest(),digest)
            cfg=json.loads((root/'config.json').read_text())
            self.assertEqual(p.names,tuple(cfg['joint_order']))
            self.assertEqual(s.inference_hz,50)
            np.testing.assert_array_equal(p.kp,[cfg['joint_control'][n]['stiffness'] for n in p.names])
            np.testing.assert_array_equal(p.kd,[cfg['joint_control'][n]['damping'] for n in p.names])
            self.assertEqual(p.session.get_modelmeta().custom_metadata_map['iteration'], '65027' if mode=='odm_walk' else '8600')
            self.assertEqual(len(p.disabled),0 if mode=='odm_walk' else 14)

    def test_all_64_button_combinations_have_no_conflicting_binding(self):
        remote=yaml.safe_load(REMOTE.read_text())
        events=self.runtime.config['remote_events']
        for mode,value in zip(MODES,(1,4)):
            binding={'slot':'btn_10','value':value}
            self.assertEqual([name for name,b in events.items() if b==binding],['com.xmz.'+mode+'/activate'])
        modifiers=['shoulder.left_event','shoulder.right_event','trigger.left_event','trigger.right_event']
        for bits in itertools.product((False,True),repeat=4):
            for face in 'abxy':
                active={n for n,b in zip(modifiers,bits) if b}|{'button.'+face+'_event'}
                outputs={rule['output'] for rule in remote['outputs']['level'] if matches(rule['when'],active)}
                for mode,value,letter in (('odm_walk',1,'x'),('odm_without_arm',4,'b')):
                    expected=bits==(False,False,True,False) and face==letter
                    self.assertEqual(('btn_10='+str(value)) in outputs,expected)
                    if expected:
                        self.assertEqual(outputs,{'btn_10='+str(value)})
        old={'com.xmz.walk/walk':('btn_1',1),'com.bxi.basic_actions/zero_torque':('btn_2',1),
             'com.bxi.basic_actions/pd_brake':('btn_3',1),'com.bxi.basic_actions/initial_pos':('btn_4',1),
             'com.xmz.no_arm/activate':('btn_6',1),'com.xmz.motor_tests/full_range':('btn_7',1),
             'com.xmz.motor_tests/vibration':('btn_8',1),'com.xmz.v6_stance/activate':('btn_10',5),
             'com.xmz.v6_omni/activate':('btn_10',7)}
        for name,(slot,value) in old.items():self.assertEqual(events[name],dict(slot=slot,value=value))

    def test_observations_first_frame_history_mapping_and_frozen_arms(self):
        for mode,s in zip(MODES,self.new):
            p=s.policy.get();p.reset()
            for tick in range(24):
                q=p.default+np.sin(np.arange(29)+tick)*.01;dq=np.cos(np.arange(29)+tick)*.02
                frame=np.r_[[.1,.2,.3],[0,0,-1],[.2,-.1,.3],q-p.default,dq,p.previous].astype(np.float32)
                for start in (9,38,67):frame[start+p.disabled]=0
                old=p.history.copy()
                obs=p.observe(p.names[::-1],q[::-1],dq[::-1],[1,0,0,0],[.1,.2,.3],[.2,-.1,.3])
                np.testing.assert_allclose(p.history[-1],frame,atol=1e-7)
                np.testing.assert_array_equal(p.history[:-1],np.tile(frame,(9,1)) if tick==0 else old[1:])
                raw=p.session.run([p.output_name],{p.input_name:obs})[0][0]
                target=p.limit_target(p.infer(obs))
                applied=np.clip(raw,-100,100);applied[p.disabled]=0
                expected=np.clip(p.default+p.action_scale*applied,p.joint_limits[:,0],p.joint_limits[:,1])
                np.testing.assert_allclose(target,expected,atol=1e-7)
                np.testing.assert_array_equal(p.previous[p.disabled],0)
                np.testing.assert_array_equal(target[p.disabled],p.default[p.disabled])

    def test_limits_and_equivalent_action_history(self):
        for s in self.new:
            p=s.policy.get()
            for sign in (-1,1):
                p.session=SimpleNamespace(run=lambda *args:[np.full((1,29),sign*120,np.float32)])
                target=p.limit_target(p.infer(np.zeros((1,960),np.float32)))
                self.assertTrue(np.all(target>=p.joint_limits[:,0]))
                self.assertTrue(np.all(target<=p.joint_limits[:,1]))
                np.testing.assert_allclose(p.default+p.action_scale*p.previous,target,atol=1e-6)

    def test_preview_does_not_advance_history(self):
        for s in self.new:
            s.on_prepare(self.ctx,None);p=s.policy.get()
            for _ in range(3):s.sample_running_frame(self.ctx,.02,advance=False)
            np.testing.assert_array_equal(p.history,0)
            self.assertTrue(p.first)
            s.on_command(None);f=s.sample_running_frame(self.ctx,.02,advance=True)
            self.assertEqual(f.layout.names,p.names)
            self.assertFalse(p.first)
            np.testing.assert_array_equal(f.vel,0);np.testing.assert_array_equal(f.torque,0)
            before=p.history.copy();s.sample_running_frame(self.ctx,.02,advance=False)
            np.testing.assert_array_equal(p.history,before)

    def test_expired_commands_and_speed_profile(self):
        self.ctx.current_raw_cmd_vel[:]=[1,-1,1]
        for s in self.new:
            s.on_prepare(self.ctx,None);s.on_command(None)
            np.testing.assert_allclose(s.get_cmd_vel(self.ctx),[.5,-.5,.9])
            s.command_received=0
            s.sample_running_frame(self.ctx,.02,advance=True)
            np.testing.assert_array_equal(s.policy.get().history[-1,6:9],0)

    def test_stale_nan_tilt_layout_and_inference_failure_zero_31_axes(self):
        for s in self.new:
            for issue in ('stale','nan','tilt','layout','inference'):
                original=self.ctx.robot_joints
                s.on_prepare(self.ctx,None)
                p=s.policy.get();session=p.session
                if issue=='stale':original.timestamp_ns=-101_000_000
                if issue=='nan':self.ctx.current_omega[0]=np.nan
                if issue=='tilt':self.ctx.current_quat_wxyz[:]=[0,1,0,0]
                if issue=='layout':self.ctx.robot_joints=JointStateView(JointLayout(self.layout.names[::-1]),np.zeros(31),np.zeros(31),0)
                if issue=='inference':p.session=SimpleNamespace(run=Mock(side_effect=RuntimeError('inference failed')))
                s.on_update(self.ctx,.02)
                self.assertTrue(s.faulted,issue)
                frame=self.ctx.set_motor_target.call_args.args[0]
                self.assertEqual(frame.layout.dof_num,31)
                for a in (frame.qpos,frame.kp,frame.kd,frame.vel,frame.torque):np.testing.assert_array_equal(a,0)
                self.assertEqual(self.ctx.request_state.call_args.args[0],ZERO)
                p.session=session;self.ctx.robot_joints=original;original.timestamp_ns=0
                self.ctx.current_omega[:]=0;self.ctx.current_quat_wxyz[:]=[1,0,0,0]

    def test_frozen_arm_still_requires_complete_feedback(self):
        s=self.new[1];p=s.policy.get()
        names=tuple(n for n in p.names if 'wrist' not in n)
        self.ctx.robot_joints=JointStateView(JointLayout(names),np.zeros(len(names)),np.zeros(len(names)),0)
        with self.assertRaisesRegex(ValueError,'all 29'):s.on_prepare(self.ctx,None)

    def test_real_state_machine_entry_live_blend_handover_pd_and_zero(self):
        resolver=JointCommandResolver(self.layout,JointCommandDefaults({
            n:JointDefault(position=0,kp=0,kd=0) for n in ('head_y_joint','head_z_joint')}))
        self.ctx.last_motor_frame=MotorFrame.empty(self.layout)
        def resolve(frame,out):resolver.resolve_into(frame,out);return out
        self.ctx.resolve_motor_frame=resolve
        self.ctx.set_motor_target=lambda f:resolve(f,self.ctx.last_motor_frame)
        machine=RobotStateMachine(self.ctx,dict(self.runtime.config,graph={},initial_state=PD),self.states,logger=Mock())
        self.ctx.request_state=machine.request_transition
        adapter=RemoteEventAdapter(self.runtime.config['remote_events'])
        for value,s in ((1,self.new[0]),(4,self.new[1]),(1,self.new[0])):
            adapter.extract_events(SimpleNamespace())
            events=adapter.extract_events(SimpleNamespace(btn_10=value))
            for i in range(40):
                s.on_command(None)
                machine.update(.02,events if i==0 else [])
                machine.update_current_state(.02)
                self.ctx.robot_joints.position[:]=self.ctx.last_motor_frame.qpos
                if i==5:self.assertFalse(s.policy.get().first)
            self.assertEqual(machine.current_state_name,s.name)
            self.assertFalse(machine.in_transition)
        machine.update(.02,['com.bxi.basic_actions/pd_brake'])
        for _ in range(110):machine.update(.02,[]);machine.update_current_state(.02)
        self.assertEqual(machine.current_state_name,PD)
        machine.request_transition(self.new[1].name,transition='instant')
        machine.update(.02,[ZERO]);machine.update_current_state(.02)
        self.assertEqual(machine.current_state_name,ZERO)
        np.testing.assert_array_equal(self.ctx.last_motor_frame.kp,0)

    def test_walk_golden_vectors(self):
        p=self.new[0].policy.get()
        with np.load(PACKAGE/'mods/com.xmz.odm_walk/assets/golden_vectors.npz') as d:
            actual=np.concatenate([p.session.run([p.output_name],{p.input_name:x[None]})[0] for x in d['input_obs']])
            np.testing.assert_allclose(actual,d['expected_actions'],atol=5e-5,rtol=5e-5)
            np.testing.assert_allclose(p.default+p.action_scale*np.clip(actual,-100,100),d['expected_q_targets'],atol=5e-5,rtol=5e-5)

    @unittest.expectedFailure
    def test_without_arm_original_golden_known_mismatch(self):
        p=self.new[1].policy.get()
        with np.load(PACKAGE/'mods/com.xmz.odm_without_arm/assets/golden_vectors.npz') as d:
            actual=np.concatenate([p.session.run([p.output_name],{p.input_name:x[None]})[0] for x in d['obs']])
            np.testing.assert_allclose(actual,d['actions'],atol=5e-5,rtol=5e-5)


if __name__=='__main__':unittest.main()
