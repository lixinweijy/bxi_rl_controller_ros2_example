"""Deployment-side observation/history and action mapping; does not command hardware."""
import json
from pathlib import Path
import numpy as np


def projected_gravity_wxyz(world_from_base):
    """R(world<-base)^T @ [0,0,-1]; quaternion order w,x,y,z."""
    q = np.asarray(world_from_base, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-8:
        raise ValueError('Expected a finite nonzero wxyz base-to-world quaternion')
    w, x, y, z = q / np.linalg.norm(q)
    return np.asarray([2*(w*y-x*z), -2*(y*z+w*x), -(1-2*(x*x+y*y))], dtype=np.float32)


class PolicyIO:
    def __init__(self, spec_path):
        self.spec = json.loads(Path(spec_path).read_text())
        self.names = self.spec['policy_joint_order']
        self.q0 = np.asarray(self.spec['default_joint_pos'], dtype=np.float32)
        self.scale = np.asarray(self.spec['action_scale'], dtype=np.float32)
        self.reset()

    def reset(self):
        self.history = None
        self.previous_action = np.zeros(29, dtype=np.float32)

    def ordered(self, named_values):
        """Map already calibrated model-convention joint values by name."""
        return np.asarray([named_values[name] for name in self.names], dtype=np.float32)

    def build_obs(self, gyro_base, gravity_base, command, q, dq):
        """Call ONCE per 20 ms policy tick, with q/dq in policy_joint_order."""
        blocks = [np.asarray(v, dtype=np.float32) for v in (gyro_base, gravity_base, command, q, dq)]
        for block, size in zip(blocks, (3,3,3,29,29)):
            if block.shape != (size,) or not np.isfinite(block).all():
                raise ValueError(f'Expected a finite vector of length {size}')
        scales = self.spec['obs_scales']
        frame = np.concatenate((blocks[0]*scales['ang_vel'], blocks[1]*scales['projected_gravity'],
            blocks[2]*scales['commands'], (blocks[3]-self.q0)*scales['joint_pos'],
            blocks[4]*scales['joint_vel'], self.previous_action*scales['actions']))
        if self.history is None:
            # Match Isaac CircularBuffer backfill on first append after reset.
            self.history = np.repeat(frame[None], self.spec['history_length'], axis=0)
        else:
            self.history = np.concatenate((self.history[1:], frame[None]), axis=0)
        limit = self.spec['clip_observations']
        return np.clip(self.history.reshape(1,-1), -limit, limit).astype(np.float32)

    def action_to_target(self, raw_action):
        """Raw ONNX output -> clipped normalized action -> position targets [rad]."""
        action = np.asarray(raw_action, dtype=np.float32).reshape(-1)
        if action.shape != (29,) or not np.isfinite(action).all():
            raise ValueError('Expected 29 finite action values')
        limit = self.spec['clip_actions']
        self.previous_action = np.clip(action, -limit, limit)
        return self.q0 + self.scale*self.previous_action

    def commit_applied_target(self, applied_q_target):
        """If external joint limiting changes targets, retain the applied equivalent action."""
        target = np.asarray(applied_q_target, dtype=np.float32)
        if target.shape != (29,) or not np.isfinite(target).all():
            raise ValueError('Expected 29 finite applied position targets')
        self.previous_action = (target-self.q0)/self.scale


if __name__ == '__main__':
    import argparse
    import onnxruntime as ort
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    io = PolicyIO(args.bundle/'policy_io.json')
    session = ort.InferenceSession(str(args.bundle/io.spec['onnx_file']), providers=['CPUExecutionProvider'])
    obs = io.build_obs(np.zeros(3), projected_gravity_wxyz([1,0,0,0]), np.zeros(3), io.q0, np.zeros(29))
    action = session.run(['actions'], {'obs':obs})[0]
    target = io.action_to_target(action)
    print(json.dumps({'input_shape':list(obs.shape), 'output_shape':list(action.shape),
                     'q_target_rad':dict(zip(io.names, target.tolist())),
                     'note':'Offline example only: no motor commands sent.'}, indent=2))
