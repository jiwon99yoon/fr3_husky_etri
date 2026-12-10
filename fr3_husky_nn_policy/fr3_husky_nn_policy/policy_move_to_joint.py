"""Move both arms to a joint pose through the policy controller (works on the position command interface).

``move_to_joint`` (MoveToJoint action) refuses the position command interface: it starts from the measured
position, and the step to the held q_d triggers a Franka discontinuity reflex. This tool instead drives the same
path the box-lift policy uses: a RunPolicyControl goal (isaac_relative_control) and absolute joint targets on
``/policy_joint_command`` at 20 Hz. On the position interface the controller starts its 1 kHz limited tracker from
the held command and follows each target (linear 50 ms segments, velocity/acceleration/jerk limited, output filter
as set), so the robot never sees a step. On the effort interface the targets go to the Isaac PD path instead.

The path is minimum-jerk from the measured position; the fastest joint peaks at ``--max-velocity``. After the
path the final target is held until every joint is within ``--tolerance`` (or ``--settle-timeout``), then the
goal is canceled: the controller brakes to rest and holds that command.

Stop any policy session first (the controller runs one goal at a time and rejects this one otherwise).
Ctrl+C cancels the goal (the controller brakes to rest where the arm is).

    ros2 run fr3_husky_nn_policy policy_move_to_joint \\
      --left-target-positions 0.1170 0.9006 -0.1363 -1.9593 -1.0052 1.5076 0.4869 \\
      --right-target-positions -0.1170 0.9006 0.1363 -1.9593 1.0052 1.5076 1.0839
"""

from __future__ import annotations

import argparse
import sys
import time

import numpy as np
import rclpy
from fr3_husky_msgs.action import RunPolicyControl
from fr3_husky_msgs.msg import PolicyJointCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from .joint_move_profile import check_move, move_duration, path_point
from .observation import DUAL_ARM_JOINT_NAMES

POLICY_DT_S = 0.05  # 20 Hz, the controller's interpolation_period


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--left-target-positions", type=float, nargs=7, required=True, metavar="Q")
    parser.add_argument("--right-target-positions", type=float, nargs=7, required=True, metavar="Q")
    parser.add_argument("--max-velocity", type=float, default=0.30,
                        help="peak joint speed of the fastest joint [rad/s] (default 0.30)")
    parser.add_argument("--min-duration", type=float, default=2.0, help="shortest move [s]")
    parser.add_argument("--max-distance", type=float, default=2.0,
                        help="refuse if any joint is farther than this from its target [rad]")
    parser.add_argument("--tolerance", type=float, default=0.01,
                        help="done when every joint is within this of its target [rad]")
    parser.add_argument("--settle-timeout", type=float, default=3.0,
                        help="hold the final target at most this long after the path [s]")
    parser.add_argument("--max-tracking-error", type=float, default=0.15,
                        help="cancel if a sent target is farther than this from the measured position [rad]")
    parser.add_argument("--joint-states-topic", default="/dual_fr3/joint_states")
    parser.add_argument("--command-topic", default="/policy_joint_command")
    parser.add_argument("--control-action", default="/fr3_policy_control")
    parser.add_argument("--dry-run", action="store_true", help="print the plan, send nothing")
    return parser.parse_args(argv)


class PolicyMoveToJoint(Node):
    def __init__(self, args):
        super().__init__("policy_move_to_joint")
        self.args = args
        self.target = np.asarray([*args.left_target_positions, *args.right_target_positions], dtype=np.float64)
        self.q = np.full(14, np.nan)
        self.q_stamp = np.zeros(14)
        self.create_subscription(JointState, args.joint_states_topic, self._joint_cb, 50)
        self.publisher = self.create_publisher(PolicyJointCommand, args.command_topic, 10)
        self.client = ActionClient(self, RunPolicyControl, args.control_action)
        self.goal_handle = None
        self.status = ""
        self.feedback_error = float("nan")
        self.result = None
        self.sequence = 0
        self.send_times = []

    def _joint_cb(self, msg: JointState):
        index = {name: i for i, name in enumerate(msg.name)}
        now = time.monotonic()
        for out, name in enumerate(DUAL_ARM_JOINT_NAMES):
            i = index.get(name)
            if i is not None and i < len(msg.position) and np.isfinite(msg.position[i]):
                self.q[out] = msg.position[i]
                self.q_stamp[out] = now

    def _feedback_cb(self, feedback_msg):
        status = str(feedback_msg.feedback.status)
        if status != self.status:
            self.get_logger().info(f"controller: {status}")
        self.status = status
        self.feedback_error = float(feedback_msg.feedback.max_joint_error)

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=min(0.005, max(0.0, end - time.monotonic())))

    def fresh_q(self, max_age_s: float = 0.2):
        if np.all(np.isfinite(self.q)) and time.monotonic() - float(self.q_stamp.min()) <= max_age_s:
            return self.q.copy()
        return None

    def send(self, target: np.ndarray):
        self.sequence += 1
        command = PolicyJointCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base"
        command.sequence = self.sequence
        command.robot_name = "dual"
        command.target_positions = target.tolist()
        command.relative_position_offsets = False
        command.gripper_action = 0.0
        self.publisher.publish(command)
        self.send_times.append(time.monotonic())

    def cancel(self, reason: str):
        if self.goal_handle is None:
            return
        self.get_logger().info(f"canceling the goal ({reason}); the controller brakes to rest and holds")
        future = self.goal_handle.cancel_goal_async()
        end = time.monotonic() + 3.0
        while rclpy.ok() and time.monotonic() < end and not future.done():
            rclpy.spin_once(self, timeout_sec=0.01)
        # wait for the result (position interface: after the brake)
        end = time.monotonic() + 3.0
        while rclpy.ok() and time.monotonic() < end and self.result is None:
            rclpy.spin_once(self, timeout_sec=0.01)
        self.goal_handle = None

    def report_period(self):
        if len(self.send_times) > 1:
            gaps = 1000.0 * np.diff(self.send_times)
            self.get_logger().info(f"{len(self.send_times)} commands, period median {np.median(gaps):.1f} ms, "
                                   f"max {gaps.max():.1f} ms (controller command timeout 150 ms)")

    def _result_cb(self, future):
        wrapped = future.result()
        self.result = "no result" if wrapped is None else f"success={wrapped.result.success}, '{wrapped.result.message}'"

    def run(self) -> int:
        log = self.get_logger()
        end = time.monotonic() + 3.0
        while self.fresh_q() is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        q0 = self.fresh_q()
        if q0 is None:
            log.error(f"no fresh joint state for all 14 joints on {self.args.joint_states_topic} in 3 s")
            return 2
        errors = check_move(q0, self.target, self.args.max_distance)
        if errors:
            for e in errors:
                log.error(f"refused: {e}")
            return 2
        duration = move_duration(q0, self.target, self.args.max_velocity, self.args.min_duration)
        distance = np.abs(self.target - q0)
        log.info(f"max |target - q| {distance.max():.3f} rad (joint {int(np.argmax(distance))}), "
                 f"move {duration:.1f} s at peak <= {self.args.max_velocity:.2f} rad/s")
        if float(distance.max()) <= self.args.tolerance:
            log.info(f"already within {self.args.tolerance} rad of the target; nothing to do")
            return 0
        if self.args.dry_run:
            log.info("dry run: nothing sent")
            return 0

        if not self.client.wait_for_server(timeout_sec=3.0):
            log.error(f"action server {self.args.control_action} is not available (controller not running?)")
            return 2
        goal = RunPolicyControl.Goal()
        goal.robot_name = "dual"
        goal.command_timeout_s = 0.15
        goal.max_duration_s = 0.0
        goal.max_policy_target_delta_rad = 0.20
        goal.max_actuator_step_rad = 0.001
        goal.joint_velocity_scale = 0.10
        goal.joint_acceleration_scale = 0.20
        goal.isaac_relative_control = True
        goal.relative_target_refresh_hz = 1000.0
        goal.control_gripper = False
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        end = time.monotonic() + 3.0
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        handle = future.result() if future.done() else None
        if handle is None or not handle.accepted:
            log.error("controller rejected the goal: stop the policy node first "
                      "(ros2 service call /ppo_boxlift_policy_node/stop_policy std_srvs/srv/Trigger {})")
            return 2
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self._result_cb)

        # Re-read q after the goal started (the arm may have settled meanwhile) and plan from it.
        q0 = self.fresh_q()
        if q0 is None:
            self.cancel("joint state went stale")
            return 2
        t0 = time.monotonic()
        next_tick = t0
        settle_start = None
        settled_since = None
        code = 1
        while rclpy.ok():
            if self.result is not None:
                log.error(f"controller ended the goal: {self.result}")
                self.goal_handle = None
                return 1
            now = time.monotonic()
            if now < next_tick:
                rclpy.spin_once(self, timeout_sec=min(0.005, next_tick - now))
                continue
            next_tick += POLICY_DT_S
            q = self.fresh_q()
            if q is None:
                self.cancel("joint state went stale")
                return 1
            elapsed = now - t0
            command = path_point(q0, self.target, elapsed + POLICY_DT_S, duration)
            lag = float(np.max(np.abs(command - q)))
            if lag > self.args.max_tracking_error:
                log.error(f"target {lag:.3f} rad from the measured position (> {self.args.max_tracking_error})")
                self.cancel("tracking error")
                return 1
            self.send(command)
            if elapsed + POLICY_DT_S < duration:
                continue
            error = float(np.max(np.abs(self.target - q)))
            if settle_start is None:
                settle_start = now
            settled_since = (settled_since or now) if error <= self.args.tolerance else None
            if settled_since is not None and now - settled_since >= 0.3:
                code = 0
                break
            if now - settle_start >= self.args.settle_timeout:
                log.warning(f"settle timeout: max |target - q| {error:.4f} rad > {self.args.tolerance}")
                code = 0 if error <= 2.0 * self.args.tolerance else 1
                break
        self.cancel("target reached" if code == 0 else "settle timeout")
        self.spin_for(0.2)
        q = self.fresh_q()
        if q is not None:
            error = np.abs(self.target - q)
            log.info(f"final max |target - q| {error.max():.4f} rad (joint {int(np.argmax(error))}); "
                     f"per joint [mrad]: {np.round(1000.0 * (q - self.target)).astype(int).tolist()}")
        log.info("DONE" if code == 0 else "NOT within tolerance")
        return code


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    args = parse_args(rclpy.utilities.remove_ros_args(argv))
    # Keep the context alive on Ctrl+C so the goal can still be canceled.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = PolicyMoveToJoint(args)
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.cancel("Ctrl+C")
        code = 130
    finally:
        if node.goal_handle is not None:
            node.cancel("exit")
        node.report_period()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
