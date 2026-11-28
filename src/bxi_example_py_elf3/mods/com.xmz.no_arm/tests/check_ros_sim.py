#!/usr/bin/env python3
"""ROS/MuJoCo only: exercise actual Mod states with synthetic buttons and supported PD."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import mujoco
import numpy as np
import yaml


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package',type=Path,required=True)
    parser.add_argument('--sim-root',type=Path,required=True,help='Adapted elf4_xmz_no_arm simulator')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--supported-routes', action='store_true', help='Keep base supported to test PD return/reentry and zero torque')
    args=parser.parse_args()
    package,source,out=(p.resolve() for p in (args.package,args.sim_root,args.output))
    out.mkdir(parents=True,exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='94',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    sys.path.insert(0,str(package))
    sys.path.insert(0,str(source))
    from bxi_example_py_elf3.framework.mod_api import JointLayout,MotorFrame
    from bxi_example_py_elf3.framework.joints import JointStateView,JointCommandResolver,JointCommandDefaults
    from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
    from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states
    from bxi_example_py_elf3.framework.runtime.state_machine import RobotStateMachine,RemoteEventAdapter
    spec=importlib.util.spec_from_file_location('source_ros_sim',source/'run_ros_sim.py')
    sim=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    sim.RUN_DIR=out
    runtime=load_mod_runtime(yaml.safe_load((package/'config/elf3_state_machine.yaml').read_text()),
                             built_in_root=package/'mods',extra_roots=[])
    states=build_robot_states(runtime.config,runtime.state_factories)
    state=states['com.xmz.no_arm/walk']
    state.policy.request()
    deadline=time.monotonic()+20
    while state.policy.status=='loading' and time.monotonic()<deadline:time.sleep(.01)
    assert state.policy.status=='ready',str(state.policy.error)
    sim.rclpy.init()
    process=client=None
    try:
        model=sim.prepare_model(out/'elf4_ros.xml')
        with (out/'zero_trace.csv').open('w',buffering=1) as trace:
            client=sim.PolicyClient(model,np.zeros(3),trace=trace,arms='hold')
            if args.supported_routes:
                original_call=client.call
                def call(service, request):
                    if isinstance(request, sim.RobotReset.Request):
                        request.release=False
                    return original_call(service, request)
                client.call=call
            r=client.runner
            layout=JointLayout(r.joint_names)
            joints=JointStateView(layout,r.default_pos.copy(),np.zeros(29),timestamp_ns=0)
            ctx=SimpleNamespace(robot_layout=layout,robot_joints=joints,
                current_quat_wxyz=np.array([1.,0.,0.,0.]),current_omega=np.zeros(3),
                current_raw_cmd_vel=np.zeros(3),current_cmd_vel=np.zeros(3),
                speed_profiles=runtime.config['speed_profiles'],ros_node=client,
                last_motor_frame=MotorFrame.empty(layout))
            resolver=JointCommandResolver(layout,JointCommandDefaults({}))
            def resolve(frame,output):
                resolver.resolve_into(frame,output)
                return output
            ctx.resolve_motor_frame=resolve
            ctx.set_motor_target=lambda frame:resolve(frame,ctx.last_motor_frame)
            ctx.set_motor_target(states['com.bxi.basic_actions/pd_brake'].get_entry_frame(ctx))
            for s in states.values():s._bind_logger(Mock())
            config=dict(runtime.config,graph={},initial_state='com.bxi.basic_actions/pd_brake')
            machine=RobotStateMachine(ctx,config,states,logger=Mock())
            ctx.request_state=machine.request_transition
            adapter=RemoteEventAdapter(config['remote_events'])
            events=([(0.,'btn_6'),(1.,'btn_3'),(6.2,'btn_6'),(6.8,'btn_2')]
                    if args.supported_routes else [(0.,'btn_6')])
            changes=[]
            current_frame=None
            began=None
            max_tick=0
            max_velocity=0.
            class Modes:
                def step(self):
                    nonlocal began,current_frame,max_tick,max_velocity
                    now=time.monotonic()
                    if began is None:began=now
                    elapsed=now-began
                    joints.position[:]=r.data.qpos[r.qpos_adr]
                    joints.velocity[:]=r.data.qvel[r.dof_adr]
                    joints.timestamp_ns=client.states.header.stamp.sec*1_000_000_000+client.states.header.stamp.nanosec
                    ctx.current_quat_wxyz[:]=r.data.qpos[3:7]
                    velocity=np.empty(6)
                    mujoco.mj_objectVelocity(r.model,r.data,mujoco.mjtObj.mjOBJ_XBODY,r.torso_id,velocity,1)
                    ctx.current_omega[:]=velocity[:3]
                    state.on_command(None)
                    adapter.extract_events(SimpleNamespace())
                    pressed=[]
                    if events and elapsed>=events[0][0]:
                        _,slot=events.pop(0)
                        pressed=adapter.extract_events(SimpleNamespace(**{slot:1}))
                    machine.update(.02,pressed)
                    machine.update_current_state(.02)
                    current_frame=ctx.last_motor_frame
                    max_tick=max(max_tick,state.tick)
                    max_velocity=max(max_velocity,float(np.max(abs(current_frame.vel))))
                    if not changes or changes[-1][1]!=machine.current_state_name:
                        changes.append([round(elapsed,3),machine.current_state_name])
                    assert not state.faulted,'Actual Mod failed in ROS simulation'
                    return state.policy.get().previous.copy(),current_frame.qpos.copy(),current_frame.vel.copy()
            client.arms=Modes()
            publisher=client.publisher
            class Commands:
                def publish(self,msg):
                    if current_frame is not None:
                        msg.pos=current_frame.qpos.astype(float).tolist()
                        msg.vel=current_frame.vel.astype(float).tolist()
                        msg.kp=current_frame.kp.astype(float).tolist()
                        msg.kd=current_frame.kd.astype(float).tolist()
                        msg.torque=current_frame.torque.astype(float).tolist()
                    publisher.publish(msg)
            client.publisher=Commands()
            from ament_index_python.packages import get_package_prefix
            executable=Path(get_package_prefix('mujoco'))/'lib/mujoco/simulation'
            process=subprocess.Popen([str(executable),str(model),'--ros-args','-p',
                                      f'simulation/model_file:={model}'],start_new_session=True)
            trace.write(','.join(['time_s','vx_cmd','vy_cmd','yaw_cmd','root_z','tilt_deg']+
                                 [f'{kind}:{n}' for kind in ('action','target') for n in r.joint_names])+'\n')
            client.run(7.05 if args.supported_routes else 52.)
            expected=('com.bxi.basic_actions/zero_torque' if args.supported_routes
                      else 'com.xmz.no_arm/walk')
            assert not events and machine.current_state_name==expected
            if args.supported_routes:
                assert [name for _,name in changes]==['com.bxi.basic_actions/pd_brake','com.xmz.no_arm/walk',
                    'com.bxi.basic_actions/pd_brake','com.xmz.no_arm/walk',
                    'com.bxi.basic_actions/zero_torque'], changes
            else:
                assert max_tick>=2568,'Did not finish the full arm cycle'
            assert max_velocity<=1.2+1e-6
            with (out/'zero_trace.csv').open() as saved:
                import csv
                for row in csv.DictReader(saved):
                    target=np.array([float(row['target:'+n]) for n in r.joint_names])
                    ids=[mujoco.mj_name2id(r.model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in r.joint_names]
                    bounds=r.model.jnt_range[ids]
                    assert np.all(target>=bounds[:,0]-2e-7) and np.all(target<=bounds[:,1]+2e-7), row['time_s']
            report=dict(domain=94,synthetic_buttons=True,pd_supported=args.supported_routes,
                        state_changes=changes,max_arm_tick=max_tick,max_target_velocity=max_velocity)
            (out/'mod_routes_result.json').write_text(json.dumps(report,indent=2)+'\n')
            print('MOD ROUTES PASS '+json.dumps(report),flush=True)
    finally:
        if client is not None:client.destroy_node()
        if sim.rclpy.ok():sim.rclpy.shutdown()
        if process is not None and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
                process.wait()
        runtime.close()


if __name__=='__main__':main()
