"""Named-joint adapter around the delivery's single-specialist controller."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import onnxruntime as ort

from .controller import DualSpecialistFSMController, quat_rot_inv
from .robot_cfg_v6 import (JOINT_NAMES_29, DEFAULT_DOF_POS_29, KP_29, KD_29,
                          ACTION_SCALE_15)


class V6Policy:
    def __init__(self, model, mode):
        if mode not in ("stance", "omni"):
            raise ValueError("Unknown V6 specialist")
        self.mode, self.names = mode, JOINT_NAMES_29
        self.nominal, self.kp, self.kd = (v.copy() for v in (DEFAULT_DOF_POS_29, KP_29, KD_29))
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model), sess_options=options,
                                           providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if (len(inputs) != 1 or inputs[0].name != "obs" or inputs[0].shape[-1] != 375
                or inputs[0].type != "tensor(float)" or len(outputs) != 1
                or outputs[0].name != "actions" or outputs[0].shape[-1] != 15):
            raise ValueError("V6 requires float32 obs[1,375] -> actions[1,15]")
        self.core = DualSpecialistFSMController(None, None)
        self.core.sess_stance = self.session if mode == "stance" else None
        self.core.sess_omni = self.session if mode == "omni" else None
        limits = {j.get("name"): j.find("limit").attrib for j in ET.parse(
            Path(__file__).parents[1] / "assets/elf4_xmz.urdf").findall("joint") if j.find("limit") is not None}
        self.lower = np.array([float(limits[n]["lower"]) for n in self.names])
        self.upper = np.array([float(limits[n]["upper"]) for n in self.names])
        for n in ("l_ankle_y_joint", "r_ankle_y_joint"):
            self.lower[self.names.index(n)] = max(self.lower[self.names.index(n)], -.76)
        if not np.all((self.nominal >= self.lower) & (self.nominal <= self.upper)):
            raise ValueError("V6 default pose exceeds URDF/ankle limits")
        self.reset()

    def reset(self, previous=None):
        self.core.reset()
        self.target = self.nominal.copy()
        if previous is not None:
            # Manual specialist handover preserves history, action and gait clock.
            for key in ("obs_hist", "last_action", "cmd_filt"):
                setattr(self.core, key, getattr(previous.core, key).copy())
            for key in ("gait_phase", "prev_freq", "prev_h", "step_count"):
                setattr(self.core, key, getattr(previous.core, key))
        self.clipped_targets = 0

    def command(self, raw):
        raw = np.asarray(raw, dtype=np.float64)
        if raw.shape != (3,) or not np.isfinite(raw).all():
            raise ValueError("V6 remote command must contain three finite values")
        if self.mode == "omni":
            vx, vy, wz = np.clip(raw, -1., 1.) * [.5, .3, .9]
            return np.array([vx, vy, wz, 0., 0., 1.45, .085,
                             float(max(abs(vx), abs(vy), abs(wz)) > .03)], dtype=np.float32)
        # Forward stick requests squat depth; release returns upright with slew limiting.
        return np.array([0., 0., 0., -.28 * np.clip(raw[0], 0., 1.),
                         0., 0., 0., 0.], dtype=np.float32)

    def step(self, q, dq, quat, omega, command):
        q, dq, quat, omega, command = [np.asarray(v, dtype=np.float64) for v in
                                     (q, dq, quat, omega, command)]
        for value, shape in ((q, (29,)), (dq, (29,)), (quat, (4,)),
                             (omega, (3,)), (command, (8,))):
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError("Invalid V6 feedback or command")
        norm = float(quat @ quat)
        if not .9**2 <= norm <= 1.1**2:
            raise ValueError("Invalid V6 quaternion norm")
        quat = quat / np.sqrt(norm)
        if 1.-2.*(quat[1]**2+quat[2]**2) < np.cos(.65):
            raise ValueError("V6 torso tilt exceeds 0.65 rad")
        gravity = quat_rot_inv(quat, np.array([0., 0., -1.]))
        action = self.core.step(omega, None, gravity, 0., q, dq, command,
                                force_mode=self.mode)
        if action.shape != (15,) or not np.isfinite(action).all():
            raise ValueError("Nonfinite V6 model action")
        target = self.nominal.copy()
        target[:15] += action * ACTION_SCALE_15
        clipped = np.clip(target, self.lower, self.upper)
        self.clipped_targets += int(np.count_nonzero(target != clipped))
        self.target = clipped.astype(np.float32)
        return self.target
