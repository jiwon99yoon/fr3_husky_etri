#!/usr/bin/env python3
"""Husky SysID: forward/backward/rotation Twist profiles to HuskyMove (/cmd_vel), one folder per trial (CSV, meta, bag).

The Husky moves only while the HuskyMove action (/fr3_husky_husky_move) is executing. HuskyMove filters each Twist message
(new 1/3 + old 2/3, no timeout) and the 1 kHz controller limits acceleration (1.0 m/s^2, 1.0 rad/s^2) before the wheels.
The sim carry task (dual_fr3_lab carry_box/mdp/base_actions.py) has the same two stages with one message per policy step
(20 Hz), so this script sends at 20 Hz by default.

Modes (python3, no build):
  check                          3 s: topic rates, wheel joints, IMU topics + gyro at rest, HuskyMove goal state,
                                 other /cmd_vel publishers
  step  --v V [--w W] --dur T    1 s zeros, (V m/s, W rad/s) for T s, 2 s zeros. W > 0 = turn left (counter-clockwise
                                 seen from above); V and W together = arc
        [--period P]             zigzag: w = W cos(2 pi t / P) for T = whole periods (heading swings +-W P / 2 pi
                                 around the start heading and comes back); --v -V --w -W retraces the same path backward
  pgoal --d D [--dur 8]          the sim carry base prior on /odom: v = clip(1.5 * (D - forward odom travel), -0.25, 0.25)
  summary                        all trials in --out (no robot needed)
Common: --name (trial id, folder name), --bag (record a rosbag2 sqlite3 bag of the trial), --dry (publish to
/husky_sysid/dry_cmd_vel instead, nothing moves: logging check), --yes (no prompts), --meas (what is read by hand).

Safety:
  - |v| <= 0.30 m/s, |w| <= 0.30 rad/s, step |v| T <= 1.3 m and |w| T <= 0.50 rad (29 deg), T <= 6 s,
    zigzag 2 <= P <= 8 s, T <= 10 s, heading peak |W| P / 2 pi <= 0.50 rad,
    pgoal D <= 0.6 m and |v| <= 0.25 m/s, refused otherwise.
  - Every exit path (end, Ctrl+C, SIGTERM, error, e-stop) sends 1 s of zeros (20 messages) before the bag stops.
    One zero message would leave 2/3 of the speed in HuskyMove's filter.
  - Joystick e-stop (button 5 on /joy) aborts the trial and sends zeros. Keep holding the button until the script prints
    "stopped": HuskyMove keeps the last command, so releasing the button with a nonzero command would drive again.
  - step aborts if the odom is older than 0.3 s, or the odom travel / yaw passes G x the planned one + 0.10 m / 10 deg
    (G = --plan_guard, default 1.6: the base moves much more than commanded, e.g. a wrong wheel scale). The yaw limit
    uses the planned peak heading (zigzag: the swing amplitude, steps: the end yaw).
  - pgoal aborts if the odom is older than 0.3 s, or the commanded distance passes G D + 0.05 m (odom scale wrong;
    G = --cmd_guard, default 1.3, up to 2.5 when the base is known to move less than commanded, e.g. 0.5x on 12-23).

Hand readings (--meas), asked before the start and after the stop, saved in meta.json and <out>/meas.csv:
  tape      floor tape-measure reading [cm] under the front pointer (tape numbers growing toward the Husky front);
            also appended to <out>/tape.csv (12-21 format)
  tape_lat  tape + lateral reading [cm] of the tape pointer from the tape's right edge (seen facing the Husky front),
            + = left (works with the tape on either side)
  floor2    two floor tapes across the Husky (numbers growing to the Husky's left), one under the front pointer and one
            under the rear pointer, --floor_L = pointer-to-pointer distance [m]:
            yaw = asin((front - rear) / L) after - before (+ = left turn), centre shift = mean change (+ = left)
  none      nothing (Enter starts)
"""

import argparse
import csv
import glob
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Joy, JointState
from std_msgs.msg import String
from action_msgs.msg import GoalStatusArray

V_MAX = 0.30          # m/s, hard limit of this script (session limit 12-21)
W_MAX = 0.30          # rad/s, hard limit of this script (12-23)
STEP_DUR_MAX = 6.0    # s
ZZ_DUR_MAX = 10.0     # s, zigzag (--period)
ZZ_PERIOD = (2.0, 8.0)  # s
STEP_DIST_MAX = 1.3   # m, |v| * T
STEP_YAW_MAX = 0.50   # rad, |w| * T
PLAN_GUARD = 1.6      # step: abort when odom travel / yaw > G * planned + 0.10 m / 10 deg
PGOAL_D_MAX = 0.6     # m
PGOAL_KP = 1.5        # 1/s, sim CARRY_BASE_PRIOR_KP
PGOAL_VMAX = 0.25     # m/s, sim CARRY_BASE_SCALE[0] (|a| = 1)
PGOAL_GUARD = 1.3     # abort when commanded distance > G * |D| + 0.05 m
PGOAL_GUARD_MAX = 2.5 # 12-23: real travel ~0.5x command, so P control needs ~2.1 D of command
PRE_S = 1.0
POST_S = 2.0
STOP_MSGS = 20
ESTOP_BUTTON = 5      # fr3_husky_ros_controllers.yaml estop_button_index
ACTION_STATUS = '/fr3_husky_husky_move/_action/status'
JS_TOPIC = '/dual_fr3_husky/joint_states'
WHEELS = ('front_left_wheel_joint', 'rear_left_wheel_joint', 'front_right_wheel_joint', 'rear_right_wheel_joint')
CMD_TOPICS = ('/cmd_vel', '/joy_teleop/cmd_vel', '/fr3_husky/cmd_vel')
EVENT_TOPIC = '/husky_sysid/event'
DRY_TOPIC = '/husky_sysid/dry_cmd_vel'
BAG_TOPICS = (JS_TOPIC, '/odom', '/odometry/filtered', '/imu/data', '/imu/data_zupt', '/joy', ACTION_STATUS,
              EVENT_TOPIC, DRY_TOPIC, '/rosout') + CMD_TOPICS
STATUS_NAMES = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
MEAS_FIELDS = ('tape_start_cm', 'tape_end_cm', 'lat_start_cm', 'lat_end_cm',
               'front_start_cm', 'rear_start_cm', 'front_end_cm', 'rear_end_cm')


def cmd_at(v, t_run, period=None):
    """Command during the run phase, t_run = time since the run started: constant, or v cos(2 pi t / P) (zigzag)."""
    return v * math.cos(2.0 * math.pi * t_run / period) if period else v


def expected_profile(v, dur, rate, period=None, pre=PRE_S, post=POST_S):
    """(end, peak |.|) of the travel [m] (or yaw [rad]) of the HuskyMove reference (per-message filter + 1 /s^2 limit
    at 1 kHz), ideal plant. The linear and the angular channel have the same filter and the same limit (1.0)."""
    dt = 0.001
    n_msg_period = int(round(1.0 / rate / dt))
    f = ref = x = peak = 0.0
    total = int(round((pre + dur + post) / dt))
    for k in range(total):
        t = k * dt
        if k % n_msg_period == 0:
            u = cmd_at(v, t - pre, period) if pre <= t < pre + dur else 0.0
            f += (u - f) / 3.0
        ref += max(-dt, min(dt, f - ref))   # 1.0 /s^2 * 1 ms
        x += ref * dt
        peak = max(peak, abs(x))
    return x, peak


def expected_travel(v, dur, rate, pre=PRE_S, post=POST_S):
    """Travel [m] (or yaw [rad]) of the reference for a constant step (see expected_profile)."""
    return expected_profile(v, dur, rate, None, pre, post)[0]


class SysIdNode(Node):
    def __init__(self, topic):
        super().__init__('husky_sysid_cmd')
        self.pub = self.create_publisher(Twist, topic, 10)
        self.ev_pub = self.create_publisher(String, EVENT_TOPIC, 10)
        self.lock = threading.Lock()
        self.odom = None          # (t_rx, x, y, yaw, vx, wz)
        self.estop = False
        self.goal_state = None    # latest status of the newest goal
        self.counts = {}
        self.js_names = None
        self.js_vel = None
        self.gyro = {}            # check: IMU topic -> [(wx, wy, wz), ...]
        self.create_subscription(Odometry, '/odom', self._odom, 20)
        self.create_subscription(Joy, '/joy', self._joy, 20)
        st_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, ACTION_STATUS, self._status, st_qos)

    def _count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1

    def _odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odom = (time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y, yaw,
                         m.twist.twist.linear.x, m.twist.twist.angular.z)
        self._count('/odom')

    def _joy(self, m):
        self.estop = len(m.buttons) > ESTOP_BUTTON and m.buttons[ESTOP_BUTTON] == 1
        self._count('/joy')

    def _status(self, m):
        if m.status_list:
            states = [g.status for g in m.status_list]
            self.goal_state = 2 if 2 in states else states[-1]

    def get_odom(self):
        with self.lock:
            return self.odom

    def send(self, v, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def event(self, text):
        self.ev_pub.publish(String(data=text))


def spin_in_thread(node):
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    return ex, th


def close(node, ex, th):
    ex.shutdown()
    th.join(timeout=2.0)
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:  # noqa: BLE001  already shut down
        pass


def run_check(node, secs):
    """Count messages for secs on the topics the trials need; gyro mean / std at rest."""
    extra = {}

    def counter(key):
        def cb(m):
            node._count(key)
            if key == JS_TOPIC:
                node.js_names = list(m.name)
                node.js_vel = list(m.velocity)
            elif isinstance(m, Imu):
                g = m.angular_velocity
                node.gyro.setdefault(key, []).append((g.x, g.y, g.z))
        return cb

    imu_topics = []
    for name, types in node.get_topic_names_and_types():
        if 'imu' in name.lower():
            imu_topics.append((name, types))
    node.create_subscription(JointState, JS_TOPIC, counter(JS_TOPIC), 50)
    node.create_subscription(Odometry, '/odometry/filtered', counter('/odometry/filtered'), 20)
    for name, types in imu_topics:
        if 'sensor_msgs/msg/Imu' in types:
            node.create_subscription(Imu, name, counter(name), 50)
            extra[name] = True
    node.counts.clear()
    node.gyro.clear()
    time.sleep(secs)
    print(f'--- check ({secs:.0f} s, host {socket.gethostname()}) ---')
    for key in [JS_TOPIC, '/odom', '/odometry/filtered', '/joy'] + sorted(extra):
        n = node.counts.get(key, 0)
        print(f'  {key:32s} {n / secs:8.1f} Hz' + ('   <-- none' if n == 0 else ''))
    print('  IMU topics:', ', '.join(f'{n} [{",".join(t)}]' for n, t in imu_topics) or 'none')
    for key, g in sorted(node.gyro.items()):
        if len(g) < 5:
            continue
        mean = [sum(x[i] for x in g) / len(g) for i in range(3)]
        std = [math.sqrt(sum((x[i] - mean[i]) ** 2 for x in g) / len(g)) for i in range(3)]
        print(f'  gyro at rest {key}: mean x {mean[0]:+.4f} y {mean[1]:+.4f} z {mean[2]:+.4f} rad/s, '
              f'std {max(std):.4f} rad/s')
    if node.js_names is None:
        print(f'  wheels: no {JS_TOPIC} message')
    else:
        miss = [w for w in WHEELS if w not in node.js_names]
        vel = {n: v for n, v in zip(node.js_names, node.js_vel or [])}
        print('  wheels:', 'all 4 present' if not miss else f'MISSING {miss}',
              ' velocity [rad/s]:', ' '.join(f'{vel.get(w, float("nan")):+.3f}' for w in WHEELS))
    od = node.get_odom()
    if od:
        print(f'  odom pose x {od[1]:+.4f} y {od[2]:+.4f} yaw {math.degrees(od[3]):+.2f} deg, v {od[4]:+.4f} m/s, '
              f'w {od[5]:+.4f} rad/s')
    print('  HuskyMove goal:', STATUS_NAMES.get(node.goal_state, 'no goal yet') if node.goal_state is not None else 'no goal yet')
    print('  e-stop button 5 held:', node.estop)
    for t in CMD_TOPICS:
        pubs = [i.node_name for i in node.get_publishers_info_by_topic(t) if i.node_name != 'husky_sysid_cmd']
        subs = [i.node_name for i in node.get_subscriptions_info_by_topic(t)]
        print(f'  {t:22s} publishers {pubs or "-"}  subscribers {subs or "-"}')


def start_bag(path):
    cmd = ['ros2', 'bag', 'record', '-s', 'sqlite3', '--include-hidden-topics', '-o', path] + list(BAG_TOPICS)
    log = open(path + '_record.log', 'w')
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return p, log


def stop_bag(p, log):
    if p is None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGTERM)
        p.wait(timeout=5)
    except ProcessLookupError:
        pass
    log.close()


class Abort(Exception):
    pass


def ask_start(meas):
    """Hand readings before the start; the last Enter starts the trial. KeyboardInterrupt / EOFError = cancel."""
    r = {}
    if meas in ('tape', 'tape_lat'):
        last = 'tape START [cm], then Enter = start (empty = no value), Ctrl+C = cancel > '
        if meas == 'tape_lat':
            r['lat_start_cm'] = read_cm(input('lateral START [cm] (tape right edge -> pointer, + = left) > '))
        r['tape_start_cm'] = read_cm(input(last))
    elif meas == 'floor2':
        r['front_start_cm'] = read_cm(input('FRONT tape START [cm] (under the front pointer) > '))
        r['rear_start_cm'] = read_cm(input('REAR tape START [cm] (under the rear pointer), then Enter = start, '
                                           'Ctrl+C = cancel > '))
    else:
        input('Enter = start, Ctrl+C = cancel > ')
    return r


def ask_end(meas):
    r = {}
    if meas in ('tape', 'tape_lat'):
        r['tape_end_cm'] = read_cm(input('tape END [cm] (empty = none) > '))
        if meas == 'tape_lat':
            r['lat_end_cm'] = read_cm(input('lateral END [cm] (empty = none) > '))
    elif meas == 'floor2':
        r['front_end_cm'] = read_cm(input('FRONT tape END [cm] (empty = none) > '))
        r['rear_end_cm'] = read_cm(input('REAR tape END [cm] (empty = none) > '))
    return r


def floor_yaw(m, L):
    """floor2 readings -> (yaw change deg, + = left turn; centre shift cm, + = left) or (None, None)."""
    keys = ('front_start_cm', 'rear_start_cm', 'front_end_cm', 'rear_end_cm')
    if L is None or any(m.get(k) is None for k in keys):
        return None, None
    th0 = math.asin(max(-1.0, min(1.0, (m['front_start_cm'] - m['rear_start_cm']) / (100.0 * L))))
    th1 = math.asin(max(-1.0, min(1.0, (m['front_end_cm'] - m['rear_end_cm']) / (100.0 * L))))
    shift = 0.5 * ((m['front_end_cm'] + m['rear_end_cm']) - (m['front_start_cm'] + m['rear_start_cm']))
    return math.degrees(th1 - th0), shift


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=('check', 'step', 'pgoal', 'summary'))
    ap.add_argument('--v', type=float, default=0.0, help='step speed [m/s], + forward, - backward')
    ap.add_argument('--w', type=float, default=0.0, help='step yaw rate [rad/s], + left (counter-clockwise), - right')
    ap.add_argument('--dur', type=float, default=None, help='step: time at V [s]; pgoal: control time [s] (default 8)')
    ap.add_argument('--period', type=float, default=None,
                    help='step zigzag: w = W cos(2 pi t / P) [s], --dur a whole number of periods')
    ap.add_argument('--d', type=float, default=0.0, help='pgoal distance [m], + forward')
    ap.add_argument('--odom_scale', type=float, default=1.0, help='pgoal: real travel / odom travel (from step trials)')
    ap.add_argument('--cmd_guard', type=float, default=PGOAL_GUARD,
                    help=f'pgoal: abort when commanded distance > G |d| + 0.05 m (default {PGOAL_GUARD}, max {PGOAL_GUARD_MAX})')
    ap.add_argument('--plan_guard', type=float, default=PLAN_GUARD,
                    help=f'step: abort when odom travel / yaw > G x planned + 0.10 m / 10 deg (default {PLAN_GUARD})')
    ap.add_argument('--meas', choices=('tape', 'tape_lat', 'floor2', 'none'), default='tape',
                    help='hand readings before / after (default tape)')
    ap.add_argument('--floor_L', type=float, default=None, help='floor2: front-to-rear pointer distance [m]')
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--name', default=None, help='trial id, e.g. f015_1')
    ap.add_argument('--out', default=os.path.expanduser('~/jw_ws/bags/husky_sysid_261221'))
    ap.add_argument('--bag', action='store_true')
    ap.add_argument('--dry', action='store_true', help=f'publish to {DRY_TOPIC}: nothing moves')
    ap.add_argument('--yes', action='store_true')
    ap.add_argument('--secs', type=float, default=3.0, help='check duration')
    a = ap.parse_args()

    if a.mode == 'summary':
        return summary(a.out)
    if a.mode == 'step':
        dmax = ZZ_DUR_MAX if a.period else STEP_DUR_MAX
        if a.dur is None or not (0.0 < a.dur <= dmax):
            sys.exit(f'step needs 0 < --dur <= {dmax}')
        if a.v == 0.0 and a.w == 0.0:
            sys.exit('step needs --v and/or --w')
        if abs(a.v) > V_MAX + 1e-9 or abs(a.w) > W_MAX + 1e-9:
            sys.exit(f'step needs |--v| <= {V_MAX} m/s and |--w| <= {W_MAX} rad/s (got {a.v}, {a.w})')
        if a.period is not None:
            n_per = a.dur / a.period if a.period > 0 else 0.0
            if a.w == 0.0 or not (ZZ_PERIOD[0] <= a.period <= ZZ_PERIOD[1]) or abs(n_per - round(n_per)) > 1e-6 \
                    or round(n_per) < 1:
                sys.exit(f'zigzag needs --w, {ZZ_PERIOD[0]} <= --period <= {ZZ_PERIOD[1]} s and --dur = a whole number '
                         f'of periods (got --w {a.w}, --period {a.period}, --dur {a.dur})')
            yaw_amount = abs(a.w) * a.period / (2.0 * math.pi)
        else:
            yaw_amount = abs(a.w) * a.dur
        if abs(a.v) * a.dur > STEP_DIST_MAX + 1e-9 or yaw_amount > STEP_YAW_MAX + 1e-9:
            sys.exit(f'step needs |v| T <= {STEP_DIST_MAX} m and |w| T (zigzag |w| P / 2 pi) <= {STEP_YAW_MAX} rad '
                     f'(got {abs(a.v) * a.dur:.2f} m, {yaw_amount:.2f} rad)')
        if not (1.0 <= a.plan_guard <= 3.0):
            sys.exit('--plan_guard must be in [1.0, 3.0]')
    if a.mode == 'pgoal':
        a.dur = 8.0 if a.dur is None else a.dur
        a.w = 0.0
        a.period = None
        if not (0.0 < abs(a.d) <= PGOAL_D_MAX) or not (0.0 < a.dur <= 12.0):
            sys.exit(f'pgoal needs 0 < |--d| <= {PGOAL_D_MAX} m and 0 < --dur <= 12 s')
        if not (0.5 <= a.odom_scale <= 2.0):
            sys.exit('--odom_scale must be in [0.5, 2.0]')
        if not (PGOAL_GUARD <= a.cmd_guard <= PGOAL_GUARD_MAX):
            sys.exit(f'--cmd_guard must be in [{PGOAL_GUARD}, {PGOAL_GUARD_MAX}]')
    if a.meas == 'floor2' and (a.floor_L is None or not (0.2 <= a.floor_L <= 1.5)):
        sys.exit('--meas floor2 needs --floor_L in [0.2, 1.5] m (front-to-rear pointer distance)')
    if a.mode != 'check' and not a.name:
        sys.exit('--name is required for step / pgoal')

    topic = DRY_TOPIC if a.dry else '/cmd_vel'
    try:  # keep the ROS context alive on Ctrl+C so the zeros still go out (rclpy's handler would shut it down)
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = SysIdNode(topic)
    ex, th = spin_in_thread(node)
    if a.mode == 'check':
        time.sleep(0.5)
        run_check(node, a.secs)
        close(node, ex, th)
        return

    time.sleep(1.0)  # discovery, first odom / status
    if not a.dry and node.goal_state != 2:
        state = STATUS_NAMES.get(node.goal_state, 'no goal')
        close(node, ex, th)
        sys.exit(f'HuskyMove is not executing ({state}): start it first (T2), or use --dry')
    if node.estop:
        close(node, ex, th)
        sys.exit('e-stop button is held: release it first')
    # teleop_twist_joy is always there (sends only while LB is held); anything else (keyboard) mixes into the same filter
    others = [i.node_name for t in CMD_TOPICS for i in node.get_publishers_info_by_topic(t)
              if i.node_name != 'husky_sysid_cmd' and 'teleop_twist_joy' not in i.node_name]
    if others:
        print(f'WARNING: other /cmd_vel publishers {others} (keyboard?). They mix into the same filter: stop them.')
    od0 = node.get_odom()
    if od0 is None and (a.mode == 'pgoal' or not a.dry):
        close(node, ex, th)
        sys.exit('no /odom: the trial needs it (guards)')

    exp = exp_yaw = exp_yaw_peak = None
    if a.mode == 'step':
        exp = expected_travel(a.v, a.dur, a.rate)
        exp_yaw, exp_yaw_peak = expected_profile(a.w, a.dur, a.rate, a.period)
        parts = []
        if a.v:
            parts.append(f'v {a.v:+.2f} m/s')
        if a.w:
            parts.append(f'w {a.w:+.2f} rad/s' + (f' x cos(2 pi t / {a.period:g} s)' if a.period else ''))
        if a.period:
            plan = (f'step {" + ".join(parts)} for {a.dur:.1f} s -> about {exp:+.3f} m, {math.degrees(exp_yaw):+.1f} deg '
                    f'(zigzag, heading swing +-{math.degrees(exp_yaw_peak):.1f} deg), '
                    f'guard {a.plan_guard:g} x plan + 0.10 m / {a.plan_guard:g} x swing + 10 deg')
        else:
            plan = (f'step {" + ".join(parts)} for {a.dur:.1f} s -> about {exp:+.3f} m, {math.degrees(exp_yaw):+.1f} deg'
                    + (' (left turn)' if a.w > 0 else ' (right turn)' if a.w < 0 else '')
                    + f', guard {a.plan_guard:g} x plan + 0.10 m / 10 deg')
    else:
        plan = (f'pgoal d {a.d:+.2f} m on /odom x {a.odom_scale:.3f}, {a.dur:.1f} s, |v| <= {PGOAL_VMAX}, '
                f'guard {a.cmd_guard:g} d + 0.05 = {a.cmd_guard * abs(a.d) + 0.05:.2f} m')
    print(('[DRY: nothing moves] ' if a.dry else '') + plan)
    m0 = {}
    if not a.yes:
        try:
            m0 = ask_start(a.meas)
        except (KeyboardInterrupt, EOFError):
            print('\ncanceled'); close(node, ex, th); return

    stamp = time.strftime('%y%m%d_%H%M%S')
    tdir = os.path.join(a.out, f'{a.name}_{stamp}')
    os.makedirs(tdir, exist_ok=True)
    bag_p = bag_log = None
    if a.bag:
        bag_p, bag_log = start_bag(os.path.join(tdir, 'bag'))
        time.sleep(2.5)
        if bag_p.poll() is not None:
            print(f'bag recorder exited (see {tdir}/bag_record.log), continuing without bag')
            bag_p = None

    def on_term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)

    rows = []
    period = 1.0 / a.rate
    od_start = node.get_odom()
    p0 = (od_start[1], od_start[2], od_start[3]) if od_start else None
    seq = 0
    cmd_int = 0.0
    cmd_yaw = 0.0
    status = 'completed'
    t0 = time.monotonic()
    t_next = t0
    total = PRE_S + a.dur + POST_S
    phase = None

    def fwd_travel(od):
        if od is None or p0 is None:
            return float('nan')
        return ((od[1] - p0[0]) * math.cos(p0[2]) + (od[2] - p0[1]) * math.sin(p0[2])) * a.odom_scale

    def odom_dyaw(od):
        if od is None or p0 is None:
            return float('nan')
        return math.atan2(math.sin(od[3] - p0[2]), math.cos(od[3] - p0[2]))

    def log_row(ph, v, w, od):
        rows.append((time.time(), node.get_clock().now().nanoseconds * 1e-9, seq, ph, v, w,
                     *(od[1:] if od else (float('nan'),) * 5),
                     (time.monotonic() - od[0]) * 1e3 if od else float('nan'), fwd_travel(od)))

    try:
        while True:
            t = time.monotonic() - t0
            if t >= total:
                break
            od = node.get_odom()
            if node.estop:
                raise Abort('e-stop button')
            if not a.dry and (od is None or time.monotonic() - od[0] > 0.3):
                raise Abort('odom stale')
            if a.mode == 'step' and not a.dry:
                tr, yw = fwd_travel(od), odom_dyaw(od)
                if abs(tr) > a.plan_guard * abs(exp) + 0.10:
                    raise Abort(f'odom travel {tr:+.3f} m > {a.plan_guard:g} x plan {exp:+.3f} + 0.10 (wheel scale?)')
                if abs(yw) > a.plan_guard * exp_yaw_peak + math.radians(10.0):
                    raise Abort(f'odom yaw {math.degrees(yw):+.1f} deg > {a.plan_guard:g} x plan '
                                f'{math.degrees(exp_yaw_peak):.1f} + 10 (wheel scale?)')
            w = 0.0
            if t < PRE_S:
                ph, v = 'pre', 0.0
            elif t < PRE_S + a.dur:
                ph = 'run'
                if a.mode == 'step':
                    v, w = a.v, cmd_at(a.w, t - PRE_S, a.period)
                else:
                    rem = a.d - fwd_travel(od)
                    v = max(-PGOAL_VMAX, min(PGOAL_VMAX, PGOAL_KP * rem))
                    if abs(cmd_int) > a.cmd_guard * abs(a.d) + 0.05:
                        raise Abort(f'commanded distance {cmd_int:+.3f} m > {a.cmd_guard:g} d + 0.05 (odom scale?)')
            else:
                ph, v = 'post', 0.0
            v = max(-V_MAX, min(V_MAX, v))
            w = max(-W_MAX, min(W_MAX, w))
            if ph != phase:
                node.event(f'{a.name} {ph} v={v:+.3f} w={w:+.3f}')
                phase = ph
            node.send(v, w)
            cmd_int += v * period
            cmd_yaw += w * period
            log_row(ph, v, w, od)
            seq += 1
            t_next += period
            time.sleep(max(0.0, t_next - time.monotonic()))
    except KeyboardInterrupt:
        status = 'ctrl-c'
    except Abort as e:
        status = f'abort: {e}'
    except Exception as e:  # noqa: BLE001  any error still stops the base
        status = f'error: {e!r}'
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # a second Ctrl+C must not cut the zeros short
        for _ in range(STOP_MSGS):
            node.send(0.0, 0.0)
            log_row('stop', 0.0, 0.0, node.get_odom())
            seq += 1
            time.sleep(period)
        node.event(f'{a.name} end {status}')
        time.sleep(0.5)
        od_end = node.get_odom()
        stop_bag(bag_p, bag_log)

    head = ('t_wall', 't_ros', 'seq', 'phase', 'v_cmd', 'w_cmd', 'odom_x', 'odom_y', 'odom_yaw', 'odom_vx', 'odom_wz',
            'odom_age_ms', 'odom_fwd_scaled')
    with open(os.path.join(tdir, 'cmd.csv'), 'w', newline='') as f:
        w_ = csv.writer(f)
        w_.writerow(head)
        w_.writerows(rows)
    fwd = lat = dyaw = float('nan')
    if p0 and od_end:
        dx, dy = od_end[1] - p0[0], od_end[2] - p0[1]
        c, s = math.cos(p0[2]), math.sin(p0[2])
        fwd, lat = dx * c + dy * s, -dx * s + dy * c
        dyaw = math.degrees(math.atan2(math.sin(od_end[3] - p0[2]), math.cos(od_end[3] - p0[2])))
    meta = dict(name=a.name, mode=a.mode, v=a.v, w=a.w, period=a.period, dur=a.dur, d=a.d, odom_scale=a.odom_scale, cmd_guard=a.cmd_guard,
                plan_guard=a.plan_guard, meas=a.meas, floor_L_m=a.floor_L, rate=a.rate, dry=a.dry,
                topic=topic, status=status, start=stamp, host=socket.gethostname(), n_cmd=len(rows),
                cmd_distance_m=cmd_int, cmd_yaw_rad=cmd_yaw,
                expected_travel_m=exp, expected_yaw_rad=exp_yaw, expected_yaw_peak_rad=exp_yaw_peak,
                odom_forward_m=fwd, odom_lateral_m=lat, odom_dyaw_deg=dyaw, bag=bool(bag_p))
    print(f'stopped ({status}). odom: forward {fwd:+.4f} m, lateral {lat:+.4f} m, yaw {dyaw:+.2f} deg; '
          f'commanded {cmd_int:+.3f} m, {math.degrees(cmd_yaw):+.1f} deg')
    m1 = {}
    signal.signal(signal.SIGINT, signal.default_int_handler)
    if not a.yes:
        try:
            m1 = ask_end(a.meas)
        except (KeyboardInterrupt, EOFError):
            print()
    for k in MEAS_FIELDS:
        meta[k] = m0.get(k, m1.get(k))
    t0c, t1c = meta['tape_start_cm'], meta['tape_end_cm']
    meta['tape_travel_m'] = (t1c - t0c) / 100.0 if t0c is not None and t1c is not None else None
    l0, l1 = meta['lat_start_cm'], meta['lat_end_cm']
    meta['lat_shift_cm'] = l1 - l0 if l0 is not None and l1 is not None else None
    meta['floor_dyaw_deg'], meta['floor_shift_cm'] = floor_yaw(meta, a.floor_L)
    with open(os.path.join(tdir, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    if a.meas in ('tape', 'tape_lat'):  # 12-21 format, read by the 12-21 runsheet and husky_sysid_fit.py
        new = not os.path.exists(os.path.join(a.out, 'tape.csv'))
        with open(os.path.join(a.out, 'tape.csv'), 'a', newline='') as f:
            w_ = csv.writer(f)
            if new:
                w_.writerow(('name', 'folder', 'status', 'tape_start_cm', 'tape_end_cm', 'tape_travel_m', 'odom_forward_m'))
            w_.writerow((a.name, os.path.basename(tdir), status, t0c, t1c, meta['tape_travel_m'], round(fwd, 5)))
    mcols = ('name', 'folder', 'status', 'meas', 'v', 'w', 'dur', 'd') + MEAS_FIELDS + (
        'floor_L_m', 'tape_travel_m', 'lat_shift_cm', 'floor_dyaw_deg', 'floor_shift_cm',
        'odom_forward_m', 'odom_lateral_m', 'odom_dyaw_deg')
    new = not os.path.exists(os.path.join(a.out, 'meas.csv'))
    with open(os.path.join(a.out, 'meas.csv'), 'a', newline='') as f:
        w_ = csv.writer(f)
        if new:
            w_.writerow(mcols)
        w_.writerow([os.path.basename(tdir) if k == 'folder' else meta.get(k) for k in mcols])
    if meta['tape_travel_m'] is not None and abs(fwd) > 0.02:
        print(f'tape {meta["tape_travel_m"]:+.4f} m, odom {fwd:+.4f} m -> tape / odom {meta["tape_travel_m"] / fwd:.3f}'
              + (f', tape / plan {meta["tape_travel_m"] / exp:.3f}' if exp else ''))
    if meta['lat_shift_cm'] is not None:
        print(f'lateral shift {meta["lat_shift_cm"]:+.1f} cm (+ = left), odom lateral {100.0 * lat:+.1f} cm')
    if meta['floor_dyaw_deg'] is not None:
        fy = meta['floor_dyaw_deg']
        print(f'floor yaw {fy:+.2f} deg, odom yaw {dyaw:+.2f} deg -> odom / floor '
              + ('%.3f' % (dyaw / fy) if abs(fy) > 1.0 else '-')
              + (f', floor / plan {fy / math.degrees(exp_yaw):.3f}' if exp_yaw and abs(exp_yaw) > 0.02 else '')
              + f'; centre shift {meta["floor_shift_cm"]:+.1f} cm (+ = left)')
    print(f'saved {tdir}' + (' (cmd.csv, meta.json, bag/)' if bag_p else ' (cmd.csv, meta.json)'))
    close(node, ex, th)


def read_cm(text):
    text = text.strip()
    if not text:
        return None
    try:
        return float(text)
    except ValueError:
        print(f'not a number: {text!r}, kept empty')
        return None


def summary(out):
    rows = []
    for mp in sorted(glob.glob(os.path.join(out, '*', 'meta.json'))):
        with open(mp) as f:
            m = json.load(f)
        rows.append(m)
    rows.sort(key=lambda m: m['start'])
    print(f'{len(rows)} trials in {out}')
    print(f'{"name":10s} {"start":13s} {"mode":5s} {"v":>6s} {"w":>6s} {"dur/d":>6s} {"expect":>7s} {"odom":>8s} '
          f'{"tape":>8s} {"tape/od":>7s} {"lat cm":>6s} {"yaw":>6s} {"floor":>6s} {"bag":3s} status')

    def f(x, n=3):
        return '-' if x is None or x != x else f'{x:+.{n}f}'

    for m in rows:
        arg = m['dur'] if m['mode'] == 'step' else m['d']
        tp = m.get('tape_travel_m')
        od = m.get('odom_forward_m')
        ratio = '-' if tp is None or od is None or od != od or abs(od) < 0.02 else '%.3f' % (tp / od)
        lat = m.get('odom_lateral_m')
        lat_s = '-' if lat is None or lat != lat else '%+.1f' % (100.0 * lat)
        bag = 'y' if m.get('bag') else '-'
        print('%-10s %-13s %-5s %+6.2f %+6.2f %6.2f %7s %8s %8s %7s %6s %6s %6s %-3s %s' % (
            m['name'], m['start'], m['mode'], m['v'], m.get('w', 0.0), arg, f(m.get('expected_travel_m')), f(od, 4),
            f(tp, 4), ratio, lat_s, f(m.get('odom_dyaw_deg'), 1), f(m.get('floor_dyaw_deg'), 1), bag, m['status']))


if __name__ == '__main__':
    main()
