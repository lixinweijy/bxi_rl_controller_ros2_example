#!/usr/bin/env python3
"""Generate the original arm cycle on a development PC; runtime needs only NumPy."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True, help='Original elf4_xmz_no_arm directory')
    parser.add_argument('--output', type=Path, required=True, help='Mod assets directory')
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    sys.path.insert(0, str(source))
    from amp_sim2sim_elf4_xmz_no_arm import Elf4XmzNoArmSim2Sim
    from arm_motion import GESTURES, MAX_VELOCITY, MAX_ACCELERATION, generate_motion
    runner = Elf4XmzNoArmSim2Sim(None, source/'model/elf4_xmz.xml', source/'config.json', np.zeros(3))
    import mujoco
    joint_ids = [mujoco.mj_name2id(runner.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in runner.joint_names]
    assert min(joint_ids) >= 0
    policy_limits = runner.model.jnt_range[joint_ids].copy()
    clips = [generate_motion(name, runner.arm_names, runner.arm_nominal,
                             runner.arm_joint_ranges, runner.control_dt) for name in GESTURES]
    positions, velocities = [np.concatenate(v) for v in zip(*clips)]
    assert np.max(np.abs(velocities)) <= MAX_VELOCITY + 1e-6
    assert np.max(np.abs(np.diff(velocities, axis=0))) / runner.control_dt <= MAX_ACCELERATION + 1e-6
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output/'arm_cycle.npz', joint_names=np.array(runner.arm_names),
                        positions=positions, velocities=velocities, joint_ranges=runner.arm_joint_ranges,
                        policy_joint_names=np.array(runner.joint_names), policy_joint_ranges=policy_limits,
                        control_dt=runner.control_dt, clip_names=np.array(GESTURES),
                        clip_lengths=np.array([len(q) for q, _ in clips]))
    files = ('no_arm_3k.onnx', 'config.json', 'arm_motion.py', 'arm_motions/clap_motion.npz',
             'arm_motions/wave_motion.npz', 'model/elf4_xmz.xml')
    report = {'checked_date':'2026-11-27', 'frames':len(positions),
              'duration_s':len(positions)*runner.control_dt,
              'source_sha256':{n:hashlib.sha256((source/n).read_bytes()).hexdigest() for n in files}}
    (output/'source.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False))


if __name__ == '__main__':
    main()
