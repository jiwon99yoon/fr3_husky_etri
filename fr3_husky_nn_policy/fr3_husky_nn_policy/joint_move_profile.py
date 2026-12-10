"""Joint-space move profile for policy_move_to_joint (ROS-free, unit-tested).

A minimum-jerk (quintic) path from the measured joint position to a target, sampled at the policy rate. The
controller's PolicyControl path holds each absolute target and (position interface) feeds it to the 1 kHz
limited tracker, the same path the box-lift policy uses.
"""

from __future__ import annotations

import numpy as np

# PolicyControl limits (policy_control_action_server.hpp kLowerLimits / kUpperLimits / kJointLimitMargin).
FR3_LOWER = np.asarray([-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508])
FR3_UPPER = np.asarray([2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508])
JOINT_LIMIT_MARGIN_RAD = 0.02

# Peak of d/dtau of the minimum-jerk blend 10 t^3 - 15 t^4 + 6 t^5 (at tau = 0.5).
MIN_JERK_PEAK_RATE = 1.875


def min_jerk(tau):
    """Blend 0 -> 1 with zero velocity and acceleration at both ends (tau clipped to [0, 1])."""
    t = np.clip(np.asarray(tau, dtype=np.float64), 0.0, 1.0)
    return t**3 * (10.0 + t * (-15.0 + 6.0 * t))


def move_duration(start, target, max_velocity: float, min_duration: float) -> float:
    """Duration [s] so that the fastest joint peaks at max_velocity [rad/s] (at least min_duration)."""
    if not max_velocity > 0.0:
        raise ValueError(f"max_velocity must be > 0, got {max_velocity}")
    distance = float(np.max(np.abs(np.asarray(target, dtype=np.float64) - np.asarray(start, dtype=np.float64))))
    return max(float(min_duration), MIN_JERK_PEAK_RATE * distance / float(max_velocity))


def path_point(start, target, elapsed_s: float, duration_s: float) -> np.ndarray:
    """Joint target on the path at elapsed_s (the target itself from duration_s on)."""
    start = np.asarray(start, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    if duration_s <= 0.0:
        return target.copy()
    return start + min_jerk(elapsed_s / duration_s) * (target - start)


def check_move(start, target, max_distance: float) -> list[str]:
    """Reasons to refuse the move (empty = OK): shape, finite values, joint limits, distance."""
    start = np.asarray(start, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    errors = []
    if target.shape != start.shape or target.size % 7 != 0 or target.ndim != 1:
        return [f"target has {target.size} values, the measured position {start.size}"]
    if not (np.all(np.isfinite(target)) and np.all(np.isfinite(start))):
        return ["non-finite joint value"]
    arms = target.size // 7
    lower = np.tile(FR3_LOWER, arms) + JOINT_LIMIT_MARGIN_RAD
    upper = np.tile(FR3_UPPER, arms) - JOINT_LIMIT_MARGIN_RAD
    for i in np.flatnonzero((target < lower) | (target > upper)):
        errors.append(f"joint {i} target {target[i]:+.4f} outside [{lower[i]:+.4f}, {upper[i]:+.4f}]")
    distance = np.abs(target - start)
    if float(distance.max()) > max_distance:
        i = int(np.argmax(distance))
        errors.append(f"joint {i} is {distance[i]:.3f} rad from the target (> --max-distance {max_distance})")
    return errors
