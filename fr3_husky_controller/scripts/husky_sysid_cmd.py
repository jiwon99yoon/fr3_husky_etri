#!/usr/bin/env python3
"""Husky SysID: forward/backward Twist profiles to HuskyMove (/cmd_vel), one folder per trial (command CSV, meta, bag).

The Husky moves only while the HuskyMove action (/fr3_husky_husky_move) is executing. HuskyMove filters each Twist message
(new 1/3 + old 2/3, no timeout) and the 1 kHz controller limits acceleration (1.0 m/s^2) before the wheels. The sim carry
task (dual_fr3_lab carry_box/mdp/base_actions.py) has the same two stages with one message per policy step (20 Hz), so
this script sends at 20 Hz by default.

Modes (python3, no build):
  check                      3 s: topic rates, wheel joints, IMU topics, HuskyMove goal state, other /cmd_vel publishers
  step  --v V --dur T        1 s zeros, V m/s for T s, 2 s zeros. angular.z is always 0
  pgoal --d D [--dur 8]      the sim carry base prior on /odom: v = clip(1.5 * (D - forward odom travel), -0.25, 0.25)
Common: --name (trial id, folder name), --bag (record a rosbag2 sqlite3 bag of the trial), --dry (publish to
/husky_sysid/dry_cmd_vel instead, nothing moves: logging check), --yes (no Enter prompt).

Safety:
  - |v| <= 0.30 m/s, step T <= 6 s, pgoal D <= 0.6 m and |v| <= 0.25 m/s, refused otherwise.
  - Every exit path (end, Ctrl+C, SIGTERM, error, e-stop) sends 1 s of zeros (20 messages) before the bag stops.
    One zero message would leave 2/3 of the speed in HuskyMove's filter.
  - Joystick e-stop (button 5 on /joy) aborts the trial and sends zeros. Keep holding the button until the script prints
    "stopped": HuskyMove keeps the last command, so releasing the button with a nonzero command would drive again.
  - pgoal aborts if the odom is older than 0.3 s, or the commanded distance passes G D + 0.05 m (odom scale wrong;
    G = --cmd_guard, default 1.3, up to 2.5 when the base is known to move less than commanded, e.g. 0.5x on 12-23).

Tape: step / pgoal ask for the floor tape-measure reading [cm] before the start and after the stop (pointer on the
Husky, tape numbers growing toward the Husky front), and append them to <out>/tape.csv. `summary` prints all trials
in <out> with the odom and tape travel (no robot needed).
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
STEP_DUR_MAX = 6.0    # s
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


def expected_travel(v, dur, rate, pre=PRE_S, post=POST_S):
    """Travel [m] of the HuskyMove reference (per-message filter + 1 m/s^2 limit at 1 kHz) for a step, ideal plant."""
    dt = 0.001
    n_msg_period = int(round(1.0 / rate / dt))
    f = ref = x = 0.0
    total = int(round((pre + dur + post) / dt))
    for k in range(total):
        t = k * dt
        if k % n_msg_period == 0:
            u = v if pre <= t < pre + dur else 0.0
            f += (u - f) / 3.0
        ref += max(-dt, min(dt, f - ref))   # 1.0 m/s^2 * 1 ms
        x += ref * dt
    return x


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

    def send(self, v):
        msg = Twist()
        msg.linear.x = float(v)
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
    """Count messages for secs on the topics the trials need."""
    extra = {}

    def counter(key):
        def cb(m):
            node._count(key)
            if key == JS_TOPIC:
                node.js_names = list(m.name)
                node.js_vel = list(m.velocity)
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
    time.sleep(secs)
    print(f'--- check ({secs:.0f} s, host {socket.gethostname()}) ---')
    for key in [JS_TOPIC, '/odom', '/odometry/filtered', '/joy'] + sorted(extra):
        n = node.counts.get(key, 0)
        print(f'  {key:32s} {n / secs:8.1f} Hz' + ('   <-- none' if n == 0 else ''))
    print('  IMU topics:', ', '.join(f'{n} [{",".join(t)}]' for n, t in imu_topics) or 'none')
    if node.js_names is None:
        print(f'  wheels: no {JS_TOPIC} message')
    else:
        miss = [w for w in WHEELS if w not in node.js_names]
        vel = {n: v for n, v in zip(node.js_names, node.js_vel or [])}
        print('  wheels:', 'all 4 present' if not miss else f'MISSING {miss}',
              ' velocity [rad/s]:', ' '.join(f'{vel.get(w, float("nan")):+.3f}' for w in WHEELS))
    od = node.get_odom()
    if od:
        print(f'  odom pose x {od[1]:+.4f} y {od[2]:+.4f} yaw {math.degrees(od[3]):+.2f} deg, v {od[4]:+.4f} m/s')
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=('check', 'step', 'pgoal', 'summary'))
    ap.add_argument('--v', type=float, default=0.0, help='step speed [m/s], + forward, - backward')
    ap.add_argument('--dur', type=float, default=None, help='step: time at V [s]; pgoal: control time [s] (default 8)')
    ap.add_argument('--d', type=float, default=0.0, help='pgoal distance [m], + forward')
    ap.add_argument('--odom_scale', type=float, default=1.0, help='pgoal: real travel / odom travel (from step trials)')
    ap.add_argument('--cmd_guard', type=float, default=PGOAL_GUARD,
                    help=f'pgoal: abort when commanded distance > G |d| + 0.05 m (default {PGOAL_GUARD}, max {PGOAL_GUARD_MAX})')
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
        if a.dur is None or not (0.0 < a.dur <= STEP_DUR_MAX):
            sys.exit(f'step needs 0 < --dur <= {STEP_DUR_MAX}')
        if not (0.0 < abs(a.v) <= V_MAX + 1e-9):
            sys.exit(f'step needs 0 < |--v| <= {V_MAX} m/s (got {a.v})')
    if a.mode == 'pgoal':
        a.dur = 8.0 if a.dur is None else a.dur
        if not (0.0 < abs(a.d) <= PGOAL_D_MAX) or not (0.0 < a.dur <= 12.0):
            sys.exit(f'pgoal needs 0 < |--d| <= {PGOAL_D_MAX} m and 0 < --dur <= 12 s')
        if not (0.5 <= a.odom_scale <= 2.0):
            sys.exit('--odom_scale must be in [0.5, 2.0]')
        if not (PGOAL_GUARD <= a.cmd_guard <= PGOAL_GUARD_MAX):
            sys.exit(f'--cmd_guard must be in [{PGOAL_GUARD}, {PGOAL_GUARD_MAX}]')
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
    if od0 is None and a.mode == 'pgoal':
        close(node, ex, th)
        sys.exit('no /odom: pgoal needs it')

    if a.mode == 'step':
        exp = expected_travel(a.v, a.dur, a.rate)
        plan = f'step v {a.v:+.2f} m/s for {a.dur:.1f} s -> about {exp:+.3f} m ({"forward" if a.v > 0 else "backward"})'
    else:
        plan = (f'pgoal d {a.d:+.2f} m on /odom x {a.odom_scale:.3f}, {a.dur:.1f} s, |v| <= {PGOAL_VMAX}, '
                f'guard {a.cmd_guard:g} d + 0.05 = {a.cmd_guard * abs(a.d) + 0.05:.2f} m')
    print(('[DRY: nothing moves] ' if a.dry else '') + plan)
    tape0 = None
    if not a.yes:
        try:
            tape0 = read_cm(input('tape START [cm], then Enter = start (empty = no value), Ctrl+C = cancel > '))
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
    status = 'completed'
    t0 = time.monotonic()
    t_next = t0
    total = PRE_S + a.dur + POST_S
    phase = None

    def fwd_travel(od):
        if od is None or p0 is None:
            return float('nan')
        return ((od[1] - p0[0]) * math.cos(p0[2]) + (od[2] - p0[1]) * math.sin(p0[2])) * a.odom_scale

    def log_row(ph, v, od):
        rows.append((time.time(), node.get_clock().now().nanoseconds * 1e-9, seq, ph, v,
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
            if t < PRE_S:
                ph, v = 'pre', 0.0
            elif t < PRE_S + a.dur:
                ph = 'run'
                if a.mode == 'step':
                    v = a.v
                else:
                    if od is None or time.monotonic() - od[0] > 0.3:
                        raise Abort('odom stale')
                    rem = a.d - fwd_travel(od)
                    v = max(-PGOAL_VMAX, min(PGOAL_VMAX, PGOAL_KP * rem))
                    if abs(cmd_int) > a.cmd_guard * abs(a.d) + 0.05:
                        raise Abort(f'commanded distance {cmd_int:+.3f} m > {a.cmd_guard:g} d + 0.05 (odom scale?)')
            else:
                ph, v = 'post', 0.0
            v = max(-V_MAX, min(V_MAX, v))
            if ph != phase:
                node.event(f'{a.name} {ph} v={v:+.3f}')
                phase = ph
            node.send(v)
            cmd_int += v * period
            log_row(ph, v, od)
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
            node.send(0.0)
            log_row('stop', 0.0, node.get_odom())
            seq += 1
            time.sleep(period)
        node.event(f'{a.name} end {status}')
        time.sleep(0.5)
        od_end = node.get_odom()
        stop_bag(bag_p, bag_log)

    head = ('t_wall', 't_ros', 'seq', 'phase', 'v_cmd', 'odom_x', 'odom_y', 'odom_yaw', 'odom_vx', 'odom_wz',
            'odom_age_ms', 'odom_fwd_scaled')
    with open(os.path.join(tdir, 'cmd.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    fwd = lat = dyaw = float('nan')
    if p0 and od_end:
        dx, dy = od_end[1] - p0[0], od_end[2] - p0[1]
        c, s = math.cos(p0[2]), math.sin(p0[2])
        fwd, lat = dx * c + dy * s, -dx * s + dy * c
        dyaw = math.degrees(math.atan2(math.sin(od_end[3] - p0[2]), math.cos(od_end[3] - p0[2])))
    meta = dict(name=a.name, mode=a.mode, v=a.v, dur=a.dur, d=a.d, odom_scale=a.odom_scale, cmd_guard=a.cmd_guard,
                rate=a.rate, dry=a.dry,
                topic=topic, status=status, start=stamp, host=socket.gethostname(), n_cmd=len(rows),
                cmd_distance_m=cmd_int, expected_travel_m=expected_travel(a.v, a.dur, a.rate) if a.mode == 'step' else None,
                odom_forward_m=fwd, odom_lateral_m=lat, odom_dyaw_deg=dyaw, bag=bool(bag_p))
    print(f'stopped ({status}). odom: forward {fwd:+.4f} m, lateral {lat:+.4f} m, yaw {dyaw:+.2f} deg; '
          f'commanded {cmd_int:+.3f} m')
    tape1 = None
    signal.signal(signal.SIGINT, signal.default_int_handler)
    if not a.yes:
        try:
            tape1 = read_cm(input('tape END [cm] (empty = none) > '))
        except (KeyboardInterrupt, EOFError):
            print()
    meta.update(tape_start_cm=tape0, tape_end_cm=tape1,
                tape_travel_m=(tape1 - tape0) / 100.0 if tape0 is not None and tape1 is not None else None)
    with open(os.path.join(tdir, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    new = not os.path.exists(os.path.join(a.out, 'tape.csv'))
    with open(os.path.join(a.out, 'tape.csv'), 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(('name', 'folder', 'status', 'tape_start_cm', 'tape_end_cm', 'tape_travel_m', 'odom_forward_m'))
        w.writerow((a.name, os.path.basename(tdir), status, tape0, tape1, meta['tape_travel_m'], round(fwd, 5)))
    if meta['tape_travel_m'] is not None and abs(fwd) > 0.02:
        print(f'tape {meta["tape_travel_m"]:+.4f} m, odom {fwd:+.4f} m -> tape / odom {meta["tape_travel_m"] / fwd:.3f}')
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
    print(f'{"name":10s} {"start":13s} {"mode":5s} {"v":>6s} {"dur/d":>6s} {"expect":>7s} {"odom":>8s} {"tape":>8s} '
          f'{"tape/od":>7s} {"lat cm":>6s} {"yaw":>6s} {"bag":3s} status')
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
        print('%-10s %-13s %-5s %+6.2f %6.2f %7s %8s %8s %7s %6s %6s %-3s %s' % (
            m['name'], m['start'], m['mode'], m['v'], arg, f(m.get('expected_travel_m')), f(od, 4), f(tp, 4),
            ratio, lat_s, f(m.get('odom_dyaw_deg'), 1), bag, m['status']))


if __name__ == '__main__':
    main()
