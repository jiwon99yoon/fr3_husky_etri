import math

import numpy as np

from fr3_husky_nn_policy.cube_pose_check import summarize, verdict


def _rows(xyz, tilt=2.0, yaw=0.0, dt_ns=50_000_000):
    return [{"recv_ns": i * dt_ns, "stamp_ns": i * dt_ns, "frame_id": "cam", "x": p[0], "y": p[1], "z": p[2],
             "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0, "tilt_deg": tilt, "yaw_deg": yaw} for i, p in enumerate(xyz)]


def test_steady_pose_passes_and_reports_offset():
    rng = np.random.default_rng(0)
    xyz = np.array([0.47, -0.215, 0.395]) + 0.002 * rng.standard_normal((200, 3))
    s = summarize(_rows(xyz), expect=(0.47, -0.205, 0.395), duration_s=10.0)
    assert s["n"] == 200 and abs(s["rate_hz"] - 20.0) < 1e-9 and s["gaps_over_0p2s"] == 0
    assert abs(s["offset_cm"][1] + 1.0) < 0.1 and abs(s["offset_xy_cm"] - 1.0) < 0.15
    assert all(line.startswith("OK") for line in verdict(s))


def test_jumps_tilt_dropouts_and_offset_fail():
    xyz = [[0.46, 0.115, 0.40]] * 20 + [[0.40, 0.03, 0.40]] * 20 + [[0.35, -0.035, 0.40]] * 20
    rows = _rows(xyz, tilt=40.0)
    rows[-1]["recv_ns"] += 1_000_000_000  # one 1 s dropout
    s = summarize(rows, expect=(0.53, 0.04, 0.395))
    assert s["max_jump_cm"] > 9.0 and s["gaps_over_0p2s"] == 1
    lines = verdict(s)
    assert sum(line.startswith("FAIL") for line in lines) == 4
    assert math.isclose(s["tilt"]["max"], 40.0)


def test_no_poses():
    assert verdict(summarize([]))[0].startswith("FAIL NO POSES")


def _summary(label, expect, dxyz_cm, ok=True, applied=(0.0, 0.0, 0.0)):
    from fr3_husky_nn_policy.cube_pose_check import summary_row

    xyz = np.array(expect) + 1e-2 * np.array(dxyz_cm) + np.zeros((100, 3))
    s = summarize(_rows(xyz, tilt=2.0 if ok else 40.0), expect=expect, duration_s=5.0, expect_yaw=0.0)
    return {k: str(v) for k, v in summary_row(s, label, expect, 0.0, applied).items()}


def test_report_constant_offset_prints_correction():
    from fr3_husky_nn_policy.cube_pose_check import report

    rows = [_summary("R1", (0.50, -0.05, 0.395), (6.9, 9.6, 0.3)), _summary("R2", (0.47, 0.0, 0.395), (7.2, 9.4, 0.1)),
            _summary("R4", (0.53, 0.04, 0.395), (6.5, 9.9, 0.4), ok=False)]
    lines, offset = report(rows)
    assert any(line.startswith("VISION UNSTABLE at R4") for line in lines)
    assert lines[-1].startswith("RESULT CONSTANT OFFSET") and "[-0.069, -0.096, -0.003]" in lines[-1]
    assert np.allclose(offset, [-0.069, -0.096, -0.003])


def test_report_all_ok_and_rotation():
    from fr3_husky_nn_policy.cube_pose_check import report

    ok = [_summary("R1", (0.50, -0.05, 0.395), (0.5, -0.4, 0.2)),
          _summary("R3", (0.50, -0.10, 0.395), (-0.3, 0.6, 0.0))]
    lines, offset = report(ok)
    assert lines[-1].startswith("RESULT ALL OK") and np.allclose(offset, 0.0)
    rot = [_summary("R1", (0.50, -0.05, 0.395), (3.0, 0.0, 0.0)),
           _summary("R3", (0.50, -0.10, 0.395), (-3.0, 0.0, 0.0))]
    lines, offset = report(rot)
    assert lines[-1].startswith("RESULT POSITION-DEPENDENT") and offset is None
    # a check done with a correction adds to it
    fixed = [_summary("R1", (0.50, -0.05, 0.395), (1.0, 2.0, 0.0), applied=(-0.069, -0.096, 0.0)),
             _summary("R2", (0.47, 0.0, 0.395), (1.2, 2.2, 0.0), applied=(-0.069, -0.096, 0.0))]
    lines, offset = report(fixed)
    assert np.allclose(offset, [-0.080, -0.117, 0.0]) and "[-0.080, -0.117, 0.000]" in lines[-1]
    mixed = [fixed[0], _summary("R3", (0.50, -0.10, 0.395), (0.0, 0.0, 0.0))]
    assert report(mixed)[1] is None
