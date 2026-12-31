import csv
import math

import numpy as np

from fr3_husky_nn_policy.liftcube_logger import (
    FIELDNAMES,
    GRIPPER_FIELDS,
    STATE_AGE_FIELDS,
    TIMING_FIELDS,
    VISION_FIELDS,
    LiftCubeRunLogger,
)
from fr3_husky_nn_policy.pickplace_cube_core import (
    CUBE_REST_Z,
    OBS_DIM,
    OBS_DIM_INFLIGHT,
    REACH_RADIUS,
    READY_RIGHT_ARM,
    REAL_REGION,
    RIGHT_LINK0_XY,
    CubeVisionInjector,
    GripperCommandQueue,
    build_pickplace_observation,
    canonical_cube_quat,
    cube_start_error,
    cube_tilt_deg,
    goal_error,
    inflight_command,
    pick_place_result,
    region_cells,
    tcp_position_base,
    trained_region_name,
)


def _quat_z(deg):
    half = math.radians(deg) / 2.0
    return np.asarray([0.0, 0.0, math.sin(half), math.cos(half)])


def _quat_y(deg):
    half = math.radians(deg) / 2.0
    return np.asarray([0.0, math.sin(half), 0.0, math.cos(half)])


# sim right link0 in base: (0, -0.215, 0), yaw -30 deg (the ready joint1 +30 deg faces the arm forward)
SIM_MOUNT = (np.asarray([0.0, -0.215, 0.0]), _quat_z(-30.0))


def test_observation_layout():
    arm = READY_RIGHT_ARM + 0.1
    velocity = np.arange(7, dtype=np.float64)
    cube = np.asarray([0.55, -0.2, CUBE_REST_Z])
    tcp = np.asarray([0.30, -0.215, 0.41])
    goal = np.asarray([0.5, -0.35, CUBE_REST_Z])
    previous = np.arange(8, dtype=np.float64) * 0.01

    observation = build_pickplace_observation(arm, 0.04, velocity, cube, _quat_z(60.0), tcp, goal, previous, True)

    assert observation.shape == (OBS_DIM,)
    np.testing.assert_allclose(observation[0:7], 0.1, atol=1e-6)
    assert observation[7] == np.float32(0.04)
    np.testing.assert_array_equal(observation[8:15], velocity)
    np.testing.assert_allclose(observation[15:18], cube, atol=1e-6)
    np.testing.assert_allclose(observation[18:22], _quat_z(-30.0), atol=1e-6)  # 60 deg folds to -30 deg
    np.testing.assert_allclose(observation[22:25], cube - tcp, atol=1e-6)
    np.testing.assert_allclose(observation[25:28], goal, atol=1e-6)
    np.testing.assert_allclose(observation[28:36], previous, atol=1e-6)
    assert observation[36] == 1.0


def test_inflight_observation_layout():
    """38-D (-InFlightRep): slot 28-35 = arm target sent last tick - q, last gripper goal sent (grasp -1 / open +1),
    obs 36 busy, obs 37 = seconds since the in-flight send, clipped to [0, 3] as the sim gripper_elapsed."""
    arm = READY_RIGHT_ARM + 0.1
    velocity = np.zeros(7)
    cube = np.asarray([0.50, 0.0, CUBE_REST_Z])
    tcp = np.asarray([0.30, -0.215, 0.41])
    goal = np.asarray([0.50, -0.34, CUBE_REST_Z])
    target = arm + np.linspace(-0.03, 0.03, 7)

    slot = inflight_command(target, arm, gripper_sent_close=True)
    np.testing.assert_allclose(slot[:7], np.linspace(-0.03, 0.03, 7), atol=1e-12)
    assert slot[7] == -1.0 and inflight_command(target, arm, False)[7] == 1.0

    observation = build_pickplace_observation(arm, 0.02, velocity, cube, _quat_z(0.0), tcp, goal, slot, True, 0.35)
    assert observation.shape == (OBS_DIM_INFLIGHT,)
    np.testing.assert_allclose(observation[28:36], slot, atol=1e-6)
    assert observation[36] == 1.0 and abs(observation[37] - 0.35) < 1e-6
    assert build_pickplace_observation(arm, 0.02, velocity, cube, _quat_z(0.0), tcp, goal, slot, False, 7.5)[37] == 3.0
    assert build_pickplace_observation(arm, 0.02, velocity, cube, _quat_z(0.0), tcp, goal, slot, False, -0.1)[37] == 0.0
    # 37-D unchanged when no elapsed time is given
    assert build_pickplace_observation(arm, 0.02, velocity, cube, _quat_z(0.0), tcp, goal, slot, False).shape == (OBS_DIM,)


def test_real_region_checks():
    """38-D -RealRange models: cube x 0.44-0.56 / y -0.14-0.06 (+1 cm start tolerance), goal x 0.44-0.56 / y -0.47 - -0.21."""
    standing = np.asarray([0.50, -0.05, CUBE_REST_Z])
    assert cube_start_error(standing, _quat_z(0.0), 20.0, region=REAL_REGION) is None
    assert "outside the trained" in cube_start_error(standing + [0.0, -0.20, 0.0], _quat_z(0.0), 20.0, region=REAL_REGION)
    assert cube_start_error(standing + [0.0, -0.20, 0.0], _quat_z(0.0), 20.0) is None  # full rectangle (37-D)
    assert goal_error([0.50, -0.34], standing[:2], region=REAL_REGION) is None
    assert "outside the trained" in goal_error([0.50, -0.20], region=REAL_REGION)  # the default goal before 12-31
    assert goal_error([0.50, -0.20]) is None
    assert goal_error([0.50, -0.34]) is None  # the default goal is inside both regions
    for cube, goal in (((0.50, -0.05), (0.50, -0.34)), ((0.47, 0.0), (0.50, -0.30)), ((0.50, -0.10), (0.47, -0.42)),
                       ((0.53, 0.04), (0.53, -0.25)), ((0.46, -0.06), (0.46, -0.45))):  # R1-R5 of the real runs
        assert cube_start_error([*cube, CUBE_REST_Z], _quat_z(0.0), 20.0, region=REAL_REGION) is None
        assert goal_error(goal, cube, region=REAL_REGION) is None


def test_trained_region_from_the_task_name():
    prefix = "Isaac-PickPlace-Cube-DualFR3-UMI-"
    assert trained_region_name(prefix + "GripperBusy-v0", False) == "full"
    # 37-D PrevAct (C, A) and 38-D in-flight are both trained on the real layout only
    assert trained_region_name(prefix + "Curriculum-InFlightRep-RealRange-SettleDR-PrevAct-v0", False) == "real"
    assert trained_region_name(prefix + "Curriculum-InFlightRep-RealRange-SettleDR-v0", True) == "real"
    assert trained_region_name(None, True) == "real" and trained_region_name(None, False) == "full"


def test_region_cells_fill_the_reachable_rectangle():
    for x_range, y_range in (REAL_REGION[:2], REAL_REGION[2:]):
        cells, (dx, dy) = region_cells(x_range, y_range)
        assert abs(dx - 0.005) < 1e-9 and abs(dy - 0.005) < 1e-9
        assert np.all(np.hypot(cells[:, 0] - RIGHT_LINK0_XY[0], cells[:, 1] - RIGHT_LINK0_XY[1]) <= REACH_RADIUS)
        area = (x_range[1] - x_range[0]) * (y_range[1] - y_range[0])
        assert 0.97 * area < len(cells) * dx * dy <= area + 1e-9  # the reach circle cuts only a corner
        np.testing.assert_allclose([cells[:, 0].min() - dx / 2, cells[:, 1].max() + dy / 2], [x_range[0], y_range[1]], atol=1e-9)


def test_canonical_cube_quat_folds_yaw_and_keeps_tilt():
    for yaw, folded in ((0.0, 0.0), (44.0, 44.0), (60.0, -30.0), (100.0, 10.0), (-170.0, 10.0), (225.0, 45.0)):
        q = canonical_cube_quat(_quat_z(yaw))
        assert q[3] >= 0.0
        assert abs(abs(math.degrees(2.0 * math.atan2(q[2], q[3]))) - abs(folded)) < 1e-6
    tilted = canonical_cube_quat(-np.asarray([*(_quat_z(120.0)[:3]), _quat_z(120.0)[3]]))
    np.testing.assert_allclose(canonical_cube_quat(tilted), tilted, atol=1e-12)  # idempotent
    lean = np.asarray([0.0, math.sin(math.radians(10.0)), 0.0, math.cos(math.radians(10.0))])  # 20 deg about y
    assert abs(cube_tilt_deg(canonical_cube_quat(lean)) - 20.0) < 1e-6


def test_tcp_at_ready_pose():
    tcp = tcp_position_base(READY_RIGHT_ARM, *SIM_MOUNT)
    # dual_fr3_lab pick-place: ready TCP x 0.30, about 6.6 cm above the table top (0.345)
    np.testing.assert_allclose(tcp, [0.3069, -0.215, 0.4129], atol=1e-3)


def test_goal_and_start_checks():
    assert goal_error([0.55, -0.20]) is None
    assert "outside the trained" in goal_error([0.70, -0.20])
    assert "right link0 axis" in goal_error([0.65, -0.45])  # inside the rectangle, 0.69 m reach
    assert "from the cube" in goal_error([0.55, -0.20], [0.60, -0.25])
    assert goal_error([0.55, -0.20], [0.55, -0.35]) is None

    standing = np.asarray([0.50, -0.30, CUBE_REST_Z])
    assert cube_start_error(standing, _quat_z(30.0), 20.0) is None
    assert cube_start_error(standing + [-0.055, 0.0, 0.0], _quat_z(0.0), 20.0) is None  # 5 mm outside, vision noise
    assert "top-face marker" in cube_start_error(standing + [0.0, 0.0, 0.05], _quat_z(0.0), 20.0)
    assert "tilt" in cube_start_error(standing, _quat_y(30.0), 20.0)


def test_gripper_queue_matches_the_sim_delayed_gripper():
    queue = GripperCommandQueue()
    assert not queue.busy and queue.update(0.3) is None
    assert queue.update(-0.2) is True and queue.busy  # close sent
    assert queue.update(0.5) is None and queue.busy  # open requested while closing: waits
    queue.on_result()
    assert queue.busy  # the waiting open is not sent yet
    assert queue.update(0.5) is False and queue.busy and not queue.released
    queue.on_result()
    assert not queue.busy and queue.released
    assert queue.update(0.0) is None  # 0 is open, as in sim (close when < 0)


def test_pick_place_result():
    goal = np.asarray([0.55, -0.20, CUBE_REST_Z])
    cube = goal + [0.01, -0.01, 0.0]
    tcp = cube + [0.0, 0.0, 0.05 + 0.05]
    result = pick_place_result(cube, _quat_y(8.0), goal, tcp, released=True)
    assert result["success"] and not result["success_with_tilt"]  # 8 deg: vision tilt is not in success
    assert not pick_place_result(cube + [0.03, 0.0, 0.0], _quat_z(0.0), goal, tcp, True)["success"]
    # the policy closes the gripper again in the air after success: the open command is not part of success
    assert pick_place_result(cube, _quat_z(0.0), goal, tcp, released=False)["success"]
    assert not pick_place_result(cube, _quat_z(0.0), goal, tcp, True, cube_pose_fresh=False)["success"]
    assert not pick_place_result(cube, _quat_z(0.0), goal, cube + [0.0, 0.0, 0.07], True)["success"]


def test_logger_observation_width(tmp_path):
    assert sum(name.startswith("obs_") for name in FIELDNAMES) == 36  # cube lift unchanged
    logger = LiftCubeRunLogger(tmp_path, "pick_place", {"mode": "shadow"}, obs_dim=OBS_DIM)
    timing = {name: 0.0 for name in ("elapsed_s", "ros_time_ns", "step", "tick_period_ms", "joint_state_age_ms",
                                     "object_pose_age_ms", "object_stamp_age_ms", "inference_ms", "max_abs_delta_rad",
                                     "feedback_max_joint_error_rad", "feedback_command_age_s")}
    gripper = {"gripper_raw_action": 0.0, "gripper_closed_cmd": 0.0, "finger_width_m": 0.08, "gripper_cmd_age_s": 0.0}
    logger.append(timing, gripper, np.zeros(OBS_DIM), np.zeros(8), np.zeros(7), [0.0, 0.0, 0.0, 1.0])
    run_dir = logger.finalize("test")
    rows = list(csv.reader((run_dir / "trace.csv").open()))
    assert "obs_36" in rows[0] and len(rows[1]) == len(rows[0])
    # arm / finger state ages and the vision columns come after the fixed columns; a node that does not report them
    # writes NaN
    tail = [*STATE_AGE_FIELDS, *VISION_FIELDS]
    assert rows[0][-len(tail):] == tail and rows[1][-len(tail):] == ["nan"] * len(tail)


def test_logger_state_age_columns(tmp_path):
    logger = LiftCubeRunLogger(tmp_path, "pick_place", {}, obs_dim=OBS_DIM)
    timing = {name: 0.0 for name in TIMING_FIELDS}
    timing.update(arm_state_age_ms=1.5, arm_state_stamp_age_ms=2.0, finger_state_age_ms=80.0, finger_state_stamp_age_ms=95.0)
    gripper = {name: 0.0 for name in GRIPPER_FIELDS}
    logger.append(timing, gripper, np.zeros(OBS_DIM), np.zeros(8), np.zeros(7), [0.0, 0.0, 0.0, 1.0])
    row = next(csv.DictReader((logger.finalize("test") / "trace.csv").open()))
    assert float(row["arm_state_age_ms"]) == 1.5 and float(row["finger_state_stamp_age_ms"]) == 95.0


def test_vision_injector_off_passes_every_pose_at_once():
    v = CubeVisionInjector()
    v.push(1_000, "a")
    assert v.pop_ready(1_000) == (1_000, "a") and v.pop_ready(2_000) is None
    assert not v.update_carry(5_000_000_000, 0.045, CUBE_REST_Z + 0.1, True)  # no blackout when off


def test_vision_injector_delay():
    ms = 1_000_000
    v = CubeVisionInjector(delay_s=0.3)
    for t in (0, 33, 66):
        v.push(t * ms, t)
    assert v.pop_ready(250 * ms) is None
    assert v.pop_ready(340 * ms) == (33 * ms, 33)  # newest pose at least 300 ms old; the older one is dropped
    assert v.pop_ready(370 * ms) == (66 * ms, 66)


def test_vision_injector_carry_blackout_once():
    ms = 1_000_000
    v = CubeVisionInjector(blackout_s=2.0)
    lifted = CUBE_REST_Z + 0.05
    # closing on nothing passes the holding band in < 0.5 s: no blackout
    assert not v.update_carry(0, 0.05, lifted, True)
    assert not v.update_carry(300 * ms, 0.0, lifted, True)
    # holding steadily but not lifted yet, then lifted
    assert not v.update_carry(1000 * ms, 0.045, CUBE_REST_Z, True)
    assert not v.update_carry(1600 * ms, 0.045, CUBE_REST_Z, True)
    assert v.update_carry(1650 * ms, 0.045, lifted, True)
    v.push(1700 * ms, "hidden")
    assert v.dropped == 1 and v.pop_ready(1700 * ms) is None
    v.push(3700 * ms, "seen")  # after 2 s the camera sees the cube again
    assert v.pop_ready(3700 * ms) == (3700 * ms, "seen")
    assert not v.update_carry(4000 * ms, 0.045, lifted, True)  # once per session
    v.reset_session()
    assert v.dropped == 0 and not v.blacked_out(1700 * ms)


def test_vision_injector_limits():
    for bad in ((-0.1, 0.0), (1.5, 0.0), (0.0, 6.0)):
        try:
            CubeVisionInjector(*bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_cube_run_summary_vision_gaps():
    from fr3_husky_nn_policy.cube_run_summary import vision_gaps

    t = [0.05 * k for k in range(10)]
    age = [30.0, 60.0, 250.0, 300.0, 350.0, 20.0, 40.0, 210.0, 260.0, 310.0]  # one gap inside, one to the end
    width = [0.08, 0.08, 0.045, 0.045, 0.045, 0.045, 0.045, 0.08, 0.08, 0.08]
    gaps = vision_gaps(t, age, width)
    assert len(gaps) == 2
    assert abs(gaps[0]["length_s"] - 0.35) < 1e-9 and gaps[0]["closed"] and abs(gaps[0]["start_s"] - (0.1 - 0.25)) < 1e-9
    assert abs(gaps[1]["length_s"] - 0.31) < 1e-9 and not gaps[1]["closed"]


def test_ood_region_opens_the_rectangle_only():
    from fr3_husky_nn_policy import pickplace_cube_core as core

    upright = [0.0, 0.0, 0.0, 1.0]
    far = [0.59, -0.08, core.CUBE_REST_Z]
    assert core.cube_start_error(far, upright, 20.0, region=core.REAL_REGION) is not None
    assert core.cube_start_error(far, upright, 20.0, region=core.OOD_REGION) is None
    assert core.is_ood(far[:2], (0.50, -0.34), core.REAL_REGION)
    assert not core.is_ood((0.50, -0.05), (0.50, -0.34), core.REAL_REGION)
    # still refused: lying cube, off the table edge, next to the left arm, out of reach, goal on the cube
    lying = [np.sin(np.pi / 4), 0.0, 0.0, np.cos(np.pi / 4)]
    assert core.cube_start_error(far, lying, 20.0, region=core.OOD_REGION) is not None
    for xy in ((0.40, -0.1), (0.50, 0.20), (0.64, 0.05)):
        assert core.cube_start_error([*xy, core.CUBE_REST_Z], upright, 20.0, region=core.OOD_REGION) is not None
    assert core.goal_error((0.50, -0.10), (0.50, -0.05), region=core.OOD_REGION) is not None
