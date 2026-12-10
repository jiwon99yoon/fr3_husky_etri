import numpy as np

from fr3_husky_nn_policy.joint_move_profile import (
    MIN_JERK_PEAK_RATE,
    check_move,
    min_jerk,
    move_duration,
    path_point,
)

HOVER = np.asarray([0.1170, 0.9006, -0.1363, -1.9593, -1.0052, 1.5076, 0.4869,
                    -0.1170, 0.9006, 0.1363, -1.9593, 1.0052, 1.5076, 1.0839])


def test_min_jerk_ends_and_peak_rate():
    assert min_jerk(0.0) == 0.0 and min_jerk(1.0) == 1.0
    assert min_jerk(-1.0) == 0.0 and min_jerk(2.0) == 1.0
    tau = np.linspace(0.0, 1.0, 100001)
    rate = np.gradient(min_jerk(tau), tau)
    assert abs(rate.max() - MIN_JERK_PEAK_RATE) < 1e-3
    assert abs(rate[0]) < 1e-6 and abs(rate[-1]) < 1e-6


def test_duration_keeps_peak_velocity():
    start = HOVER + np.r_[0.8, np.zeros(13)]
    duration = move_duration(start, HOVER, max_velocity=0.3, min_duration=2.0)
    assert abs(duration - MIN_JERK_PEAK_RATE * 0.8 / 0.3) < 1e-9
    t = np.linspace(0.0, duration, 20001)
    q = np.stack([path_point(start, HOVER, s, duration) for s in t])
    v = np.abs(np.gradient(q, t, axis=0)).max()
    assert v <= 0.3 + 1e-3
    assert move_duration(HOVER, HOVER + 0.01, 0.3, 2.0) == 2.0


def test_path_reaches_target_and_holds():
    start = HOVER - 0.2
    assert np.allclose(path_point(start, HOVER, 0.0, 3.0), start)
    assert np.allclose(path_point(start, HOVER, 3.0, 3.0), HOVER)
    assert np.allclose(path_point(start, HOVER, 10.0, 3.0), HOVER)


def test_check_move_limits_and_distance():
    assert check_move(HOVER - 0.1, HOVER, max_distance=2.0) == []
    bad = HOVER.copy()
    bad[3] = -0.10  # joint 4 upper limit -0.1169 (- margin)
    errors = check_move(HOVER, bad, max_distance=2.0)
    assert any("joint 3" in e for e in errors)
    far = HOVER.copy()
    far[0] += 2.5
    assert any("max-distance" in e for e in check_move(HOVER, far, max_distance=2.0))
    assert check_move(HOVER, HOVER[:7], max_distance=2.0)
    nan = HOVER.copy()
    nan[5] = np.nan
    assert check_move(HOVER, nan, max_distance=2.0) == ["non-finite joint value"]
