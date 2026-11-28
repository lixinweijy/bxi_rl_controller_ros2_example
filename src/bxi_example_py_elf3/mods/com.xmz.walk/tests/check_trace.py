#!/usr/bin/env python3
"""Offline trace checks: python3 check_trace.py [path/to/com.xmz.walk]."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import numpy as np


root = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("xmz_trace_check", root / "elf4_policy.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

with tempfile.TemporaryDirectory(prefix="xmz-trace-check-") as temporary:
    module.TRACE_PATH = Path(temporary) / "trace.txt"
    policy = module.Elf4Policy(root / "assets/config.json", root / "assets/policy.onnx")
    try:
        expected_inputs = []
        for i in range(3):
            q = policy.default + i * .001
            obs = policy.observe(policy.names, q, np.zeros(29), [1, 0, 0, 0],
                                 [.1, -.2, .3], [.2, 0, 0])
            expected_inputs.append(obs.copy())
            raw = policy.session.run([policy.output_name], {policy.input_name: obs})[0][0]
            target = policy.infer(obs)
            np.testing.assert_allclose(target, policy.default + policy.action_scale *
                                       np.clip(raw, -policy.cfg["clip_actions"],
                                               policy.cfg["clip_actions"]))
            obs.fill(99)  # The queued snapshot must not follow later caller mutations.
        real_session = policy.session
        def fail(*args):
            raise RuntimeError("test inference failure")
        policy.session = SimpleNamespace(run=fail)
        try:
            policy.infer(expected_inputs[-1])
            raise AssertionError("Inference errors must still propagate")
        except RuntimeError as exc:
            assert str(exc) == "test inference failure"
        policy.session = real_session
        policy.reset()
    finally:
        policy.close()
    assert not policy.trace.worker.is_alive()
    records = [json.loads(line) for line in module.TRACE_PATH.read_text().splitlines()]
    assert records[0]["event"] == "session"
    assert len(records[0]["config"]["joint_order"]) == 29
    inferences = [r for r in records if r["event"] == "inference"]
    assert len(inferences) == 4 and inferences[0]["phase"] == "warmup_or_direct"
    for record, expected in zip(inferences[1:], expected_inputs):
        np.testing.assert_array_equal(record["observation"], expected)
        assert len(record["observation"][0]) == 960
        assert all(len(record[key]) == 29 for key in
                   ("action_raw", "action_clipped", "target_position"))
        assert record["timestamp_unix_ns"] > 0 and record["monotonic_ns"] > 0
        assert record["timestamp_utc"].endswith("+00:00")
        assert record["inference_ms"] >= 0
        assert len(record["context"]["joint_position"]) == 29
    assert any(r["event"] == "inference_error" for r in records)
    # New sessions append instead of overwriting previous data.
    trace = module._PolicyTrace()
    trace.write("append_check")
    trace.close()
    appended = [json.loads(line) for line in module.TRACE_PATH.read_text().splitlines()]
    assert appended[:-1] == records and appended[-1]["event"] == "append_check"
    module.TRACE_PATH = Path(temporary) / "missing" / "trace.txt"
    unavailable = module._PolicyTrace()
    assert unavailable.failed
    unavailable.write("must_not_raise")
    unavailable.close()

print("Trace checks passed: complete snapshots, timestamps, errors, append, shutdown, unavailable path")
