"""Joint parameters used by PD brake and initial position."""

from bxi_example_py_elf3.framework.joints import JointParameterSet
from bxi_example_py_elf3.policies.joints import ELF3_ISAAC_PARAMETERS


_BASE = ELF3_ISAAC_PARAMETERS
POSTURE_PARAMETERS = JointParameterSet.from_rows(
    _BASE.layout,
    tuple(
        (name, position, kp * (1.50 if "_wrist_" in name else 1.10), kd, scale)
        for name, position, kp, kd, scale in zip(
            _BASE.layout.names, _BASE.default_position, _BASE.kp, _BASE.kd,
            _BASE.action_scale,
        )
    ),
)
