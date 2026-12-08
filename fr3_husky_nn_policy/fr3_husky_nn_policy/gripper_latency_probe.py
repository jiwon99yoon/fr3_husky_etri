"""Measure Franka gripper command latency and finger speed on the real robot (no arm motion).

Sends franka_msgs Move / Grasp goals in cycles and records every gripper joint state, then reports per command:

- accept:   send -> goal accepted
- motion:   send -> first width sample that moved > ``motion_threshold_m`` from the width at send (upper bound)
- onset:    motion start extrapolated back from that sample with the measured speed (best estimate)
- 90%:      send -> width within 10 % of the travel from the final width
- speed:    finger-width speed from a linear fit of the width updates within 10-90 % of the travel, m/s of total width
- result:   send -> action result
- settle:   last width change -> result (time the server waits after the fingers stopped)

Times use the joint-state header stamp when it is set, else the receive time. The real franka_gripper node
publishes at ~10 Hz but the width value itself only changes every ~0.25 s (2026-11-08), so only samples whose
width changed (state updates) are used for speed and onset; ``update_interval`` reports that period.

Sequence per speed and cycle: open (Move to ``open_width``) -> grasp (Grasp to ``grasp_width``, empty
fingers by default) -> open; with ``--move-close`` also Move to ``move_close_width`` -> open, to compare Move and
Grasp latency. Output: ``<out>/<stamp>/{widths.csv, events.csv, summary.csv, summary.json}``.

    ros2 run fr3_husky_nn_policy gripper_latency_probe --side right --cycles 10 --speeds 0.05 0.1
    ros2 run fr3_husky_nn_policy gripper_latency_probe --analyze data/gripper_latency/<stamp>

Other modes (12-08: what does the hand do with a new goal while one is running? The pick-place node never lets that
happen, ``GripperCommandQueue``; the franka_gripper server would accept the goal and run it in its own thread):

- ``--mode overlap``: per delay d in ``--delays`` and cycle, goal A (grasp; ``--pair open-grasp``: open) without waiting,
  then after d s goal B (the other command), no cancel. Logs both goals' accept / result / status.
- ``--mode cancel``: the same, but A is cancelled at d s (the server calls ``Gripper::stop()``) and B is sent at once
  (``--cancel-then result``: after A's result).
- ``--mode random``: a random 20 Hz open/close request stream for ``--duration`` s, sent by ``--queue``: ``latest``
  (the node's ``GripperCommandQueue``: one goal at a time, the latest request after the result), ``preempt`` (send on
  every change, no cancel) or ``cancel`` (cancel the running goal, then send). Also writes requests.csv (per tick). The
  ``latest`` runs are what dual_fr3_lab scripts/tools/gripper_replay.py replays through the sim gripper model.

``--analyze`` picks the analysis from the run's metadata (pairs.csv for overlap/cancel, random_goals.csv for random).
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
import time
from datetime import datetime
from pathlib import Path

import numpy as np

EVENT_FIELDS = ("index", "cycle", "command", "speed_mps", "target_width_m", "send_ns", "accept_ns", "result_ns",
                "accepted", "success", "error", "width_at_send_m", "width_at_result_m",
                # 12-08 overlap / cancel / random modes (empty in sequence runs)
                "mode", "delay_s", "status", "cancel_ns", "cancel_done_ns", "cancel_code", "in_flight_at_send")
REQUEST_FIELDS = ("tick", "t_ns", "request_close", "sent_close", "in_flight")
GOAL_STATUS = {0: "unknown", 1: "accepted", 2: "executing", 3: "canceling", 4: "succeeded", 5: "canceled", 6: "aborted"}
WIDTH_FIELDS = ("recv_ns", "stamp_ns", "width_m")


def _default_out_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "data" / "gripper_latency"


# --------------------------------------------------------------------------- analysis (ROS-free)
def _load(run_dir: Path):
    with (run_dir / "widths.csv").open() as f:
        rows = list(csv.DictReader(f))
    recv = np.array([int(r["recv_ns"]) for r in rows], dtype=np.int64)
    stamp = np.array([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
    width = np.array([float(r["width_m"]) for r in rows])
    t = np.where(stamp > 0, stamp, recv)
    order = np.argsort(t, kind="stable")
    with (run_dir / "events.csv").open() as f:
        events = list(csv.DictReader(f))
    return t[order], width[order], recv[order], events


def analyze_command(t, w, event, motion_threshold_m=0.001):
    """Latency metrics (s) and speed (m/s) of one command from the width samples."""
    send = int(event["send_ns"])
    result = int(event["result_ns"]) if event["result_ns"] else None
    end = result if result else send + int(10e9)
    before = np.nonzero(t <= send)[0]
    if len(before) == 0:
        return None
    w0 = w[before[-1]]
    sel = (t > send) & (t <= end + int(0.3e9))
    ts, ws = t[sel], w[sel]
    out = {"index": int(event["index"]), "cycle": int(event["cycle"]), "command": event["command"],
           "speed_mps": float(event["speed_mps"]), "width_start_m": round(float(w0), 5),
           "accept_s": (int(event["accept_ns"]) - send) * 1e-9 if event["accept_ns"] else float("nan"),
           "result_s": (result - send) * 1e-9 if result else float("nan"),
           "success": event["success"]}
    moved = np.nonzero(np.abs(ws - w0) > motion_threshold_m)[0]
    if len(moved) == 0:
        out.update(motion_s=float("nan"), onset_s=float("nan"), t90_s=float("nan"), speed_mps_measured=float("nan"),
                   settle_s=float("nan"), width_end_m=round(float(ws[-1] if len(ws) else w0), 5), travel_m=0.0)
        return out
    w_end = ws[-1]
    travel = w_end - w0
    out["width_end_m"], out["travel_m"] = round(float(w_end), 5), round(float(travel), 5)
    out["motion_s"] = (ts[moved[0]] - send) * 1e-9
    frac = (ws - w0) / travel if abs(travel) > 1e-6 else np.zeros_like(ws)
    reach = np.nonzero(frac >= 0.9)[0]
    out["t90_s"] = (ts[reach[0]] - send) * 1e-9 if len(reach) else float("nan")
    # state updates: first sample of each new width value (repeated values are the same stale reading)
    update = np.r_[True, np.abs(np.diff(ws)) > 1e-4]
    ramp = update & (frac > 0.1) & (frac < 0.9)
    if ramp.sum() >= 2:
        slope = np.polyfit((ts[ramp] - send) * 1e-9, ws[ramp], 1)[0]
        out["speed_mps_measured"] = abs(float(slope))
    else:  # one update inside the ramp: first change -> 90 %
        out["speed_mps_measured"] = (abs(travel) * 0.9 - abs(ws[moved[0]] - w0)) / (out["t90_s"] - out["motion_s"]) \
            if len(reach) and out["t90_s"] > out["motion_s"] else float("nan")
    speed = out["speed_mps_measured"]
    out["onset_s"] = (out["motion_s"] - abs(ws[moved[0]] - w0) / speed
                      if np.isfinite(speed) and speed > 1e-3 else out["motion_s"])
    changes = np.nonzero(np.abs(np.diff(ws)) > 0.0005)[0]
    last_move = ts[changes[-1] + 1] if len(changes) else ts[moved[0]]
    out["settle_s"] = (result - last_move) * 1e-9 if result else float("nan")
    return out


def _stats(values):
    v = [x for x in values if np.isfinite(x)]
    if not v:
        return {"n": 0}
    return {"n": len(v), "median": statistics.median(v), "min": min(v), "max": max(v),
            "std": statistics.pstdev(v) if len(v) > 1 else 0.0}


def analyze_sequence(run_dir: Path, motion_threshold_m=0.001, quiet=False):
    t, w, recv, events = _load(run_dir)
    per = [m for m in (analyze_command(t, w, e, motion_threshold_m) for e in events) if m]
    keys = ("accept_s", "onset_s", "motion_s", "t90_s", "speed_mps_measured", "result_s", "settle_s",
            "width_end_m")
    groups = {}
    for m in per:
        if m["travel_m"] == 0.0 and m["command"] == "open" and m["width_start_m"] > 0.075:
            label = "open(already open)"
        else:
            label = m["command"]
        groups.setdefault((label, m["speed_mps"]), []).append(m)
    summary = []
    for (label, speed), ms in sorted(groups.items()):
        row = {"command": label, "speed_mps": speed}
        for k in keys:
            row[k] = _stats([m[k] for m in ms])
        summary.append(row)
    gaps = np.diff(recv) * 1e-9
    changes = t[1:][np.abs(np.diff(w)) > 1e-4]
    update_gaps = np.diff(changes) * 1e-9
    update_gaps = update_gaps[update_gaps < 0.6]  # only while the fingers move
    topic = {"samples": int(len(recv)), "rate_hz": float(1.0 / np.median(gaps)) if len(gaps) else float("nan"),
             "gap_p95_s": float(np.percentile(gaps, 95)) if len(gaps) else float("nan"),
             "gap_max_s": float(gaps.max()) if len(gaps) else float("nan"),
             "width_update_interval_median_s": float(np.median(update_gaps)) if len(update_gaps) else float("nan"),
             "width_update_interval_p95_s": float(np.percentile(update_gaps, 95)) if len(update_gaps) else float("nan")}
    with (run_dir / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(per[0].keys()) if per else ["index"])
        writer.writeheader()
        writer.writerows(per)
    (run_dir / "summary.json").write_text(json.dumps({"groups": summary, "joint_state_topic": topic}, indent=2) + "\n")
    if not quiet:
        print(f"run {run_dir}")
        print(f"joint states: {topic['samples']} samples, {topic['rate_hz']:.1f} Hz, gap p95 "
              f"{1e3 * topic['gap_p95_s']:.0f} ms, max {1e3 * topic['gap_max_s']:.0f} ms; width value changes every "
              f"{1e3 * topic['width_update_interval_median_s']:.0f} ms (p95 "
              f"{1e3 * topic['width_update_interval_p95_s']:.0f}) while moving")
        print(f"{'command':20s} {'speed':>6s} {'n':>3s}  {'accept ms':>11s} {'onset ms':>15s} {'motion ms':>15s} {'90% ms':>15s} "
              f"{'speed m/s':>15s} {'result ms':>15s} {'settle ms':>11s} {'end width mm':>16s}")
        fmt = lambda s, scale=1e3: (f"{scale * s['median']:6.0f} [{scale * s['min']:.0f}-{scale * s['max']:.0f}]"
                                    if s.get("n") else "-")
        fmt_v = lambda s: f"{s['median']:.3f} [{s['min']:.3f}-{s['max']:.3f}]" if s.get("n") else "-"
        for row in summary:
            print(f"{row['command']:20s} {row['speed_mps']:6.3f} {row['motion_s'].get('n', 0) or row['result_s'].get('n', 0):3d}"
                  f"  {fmt(row['accept_s']):>11s} {fmt(row['onset_s']):>15s} {fmt(row['motion_s']):>15s} {fmt(row['t90_s']):>15s} "
                  f"{fmt_v(row['speed_mps_measured']):>15s} {fmt(row['result_s']):>15s} {fmt(row['settle_s']):>11s} "
                  f"{fmt(row['width_end_m']):>16s}")
        print("median [min-max]. motion = send -> first width sample moved > "
              f"{1e3 * motion_threshold_m:.0f} mm (upper bound); onset = motion extrapolated back with the speed; "
              "speed and end width are total finger width (finger_joint1 = width / 2)")
    return summary


def reversal_onset(t, w, t_send_ns, t_end_ns, opening: bool, threshold_m=0.001, speed_mps=0.1):
    """Send -> start of the motion a goal asks for (s), also when the fingers still move the other way at the send.

    Opening: first width sample more than ``threshold_m`` above the lowest width since the send, extrapolated back to
    that minimum at ``speed_mps``. Closing: the same below the highest width. NaN when the fingers never turn.
    """
    i0 = int(np.searchsorted(t, t_send_ns, side="right")) - 1
    if i0 < 0:
        return float("nan")
    idx = np.r_[i0, np.nonzero((t > t_send_ns) & (t <= t_end_ns))[0]]
    ws, ts = w[idx], t[idx]
    ext = np.minimum.accumulate(ws) if opening else np.maximum.accumulate(ws)
    dev = ws - ext if opening else ext - ws
    k = np.nonzero(dev > threshold_m)[0]
    if len(k) == 0:
        return float("nan")
    return float((ts[k[0]] - t_send_ns) * 1e-9 - dev[k[0]] / speed_mps)


def _ns(row, key):
    return int(row[key]) if row.get(key) else None


def pair_metrics(t, w, a, b, motion_threshold_m=0.001) -> dict:
    """Goal A, then goal B (the other command) sent ``delay`` s later while A may still run (overlap / cancel)."""
    a_send, b_send = int(a["send_ns"]), int(b["send_ns"])
    a_res, b_res = _ns(a, "result_ns"), _ns(b, "result_ns")
    end = (b_res or b_send + int(6e9)) + int(0.3e9)
    out = {"mode": a.get("mode", ""), "delay_s": float(a.get("delay_s") or "nan"), "cycle": int(a["cycle"]),
           "a_cmd": a["command"], "b_cmd": b["command"],
           "a_status": a.get("status", ""), "a_success": a.get("success", ""),
           "a_result_s": (a_res - a_send) * 1e-9 if a_res else float("nan"),
           "b_accepted": b.get("accepted", ""), "b_status": b.get("status", ""), "b_success": b.get("success", ""),
           "b_error": b.get("error", ""),
           "b_accept_s": (_ns(b, "accept_ns") - b_send) * 1e-9 if _ns(b, "accept_ns") else float("nan"),
           "b_result_s": (b_res - b_send) * 1e-9 if b_res else float("nan"),
           "a_result_after_b_send_s": (a_res - b_send) * 1e-9 if a_res else float("nan"),
           "cancel_ack_s": ((_ns(a, "cancel_done_ns") - _ns(a, "cancel_ns")) * 1e-9
                            if _ns(a, "cancel_done_ns") and _ns(a, "cancel_ns") else float("nan")),
           "cancel_code": a.get("cancel_code", "")}
    # did A move before B was sent?
    before = np.nonzero(t <= a_send)[0]
    w_a0 = w[before[-1]] if len(before) else float("nan")
    at_b = np.nonzero(t <= b_send)[0]
    out["width_at_a_send_mm"] = 1e3 * w_a0
    out["width_at_b_send_mm"] = 1e3 * w[at_b[-1]] if len(at_b) else float("nan")
    onset = reversal_onset(t, w, b_send, end, opening=b["command"] == "open", threshold_m=motion_threshold_m)
    out["b_onset_s"] = onset
    out["b_start_minus_a_result_s"] = (onset - out["a_result_after_b_send_s"]) if a_res else float("nan")
    sel = (t > b_send) & (t <= end)
    out["width_end_mm"] = 1e3 * w[sel][-1] if sel.any() else float("nan")
    # how far A's motion went on after B was sent (within 1.5 s): closing for a grasp, opening for an open
    seg = w[(t >= b_send) & (t <= b_send + int(1.5e9))]
    if len(seg):
        kept = seg[0] - seg.min() if a["command"] == "grasp" else seg.max() - seg[0]
        out["a_kept_moving_mm"] = 1e3 * float(kept)
    else:
        out["a_kept_moving_mm"] = float("nan")
    # order matters: a hand that drops A when B arrives ends A right at B's send and starts B after that result, which
    # would otherwise read as "waited"
    a_ended_at_b = a_res is not None and (a_res - b_send) * 1e-9 < 0.3
    if b.get("accepted") in ("False", False) or (np.isnan(onset) and b.get("status") == "aborted"):
        verdict = "B refused"
    elif a.get("status") in ("aborted", "canceled"):
        verdict = "A cut short" + (" (B no motion)" if np.isnan(onset) else "")
    elif a_ended_at_b:
        verdict = "A ended at B's send" + (" (B no motion)" if np.isnan(onset) else "")
    elif np.isnan(onset):
        verdict = "B no motion"
    elif a_res and out["b_start_minus_a_result_s"] < -0.15:
        verdict = "B started before A's result"
    else:
        verdict = "B waited for A's result"
    out["verdict"] = verdict
    return out


def analyze_pairs(run_dir: Path, motion_threshold_m=0.001, quiet=False) -> list[dict]:
    t, w, _, events = _load(run_dir)
    rows = [e for e in events if e.get("mode") in ("overlap", "cancel")]
    pairs = []
    by_key = {}
    for e in rows:
        by_key.setdefault((e["cycle"], e["delay_s"]), []).append(e)
    for key, es in by_key.items():
        es = sorted(es, key=lambda e: int(e["send_ns"]))
        if len(es) >= 2:
            pairs.append(pair_metrics(t, w, es[0], es[1], motion_threshold_m))
    pairs.sort(key=lambda p: (p["delay_s"], p["cycle"]))
    if pairs:
        with (run_dir / "pairs.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(pairs[0].keys()))
            writer.writeheader()
            writer.writerows(pairs)
    if not quiet:
        print(f"run {run_dir}: {len(pairs)} pairs")
        print(f"{'mode':7s} {'A->B':11s} {'delay':>5s} {'n':>2s}  {'A status':22s} {'A result s':>10s} "
              f"{'B onset s':>9s} {'B start - A result s':>20s}  verdicts")
        groups = {}
        for p in pairs:
            groups.setdefault((p["mode"], p["a_cmd"] + "->" + p["b_cmd"], p["delay_s"]), []).append(p)
        med = lambda ps, k: float(np.nanmedian([p[k] for p in ps])) if any(np.isfinite(p[k]) for p in ps) else float("nan")
        for (mode, ab, delay), ps in sorted(groups.items()):
            status = ", ".join(f"{k} {v}" for k, v in sorted(_count(p["a_status"] for p in ps).items()))
            verdicts = ", ".join(f"{k} {v}" for k, v in sorted(_count(p["verdict"] for p in ps).items()))
            print(f"{mode:7s} {ab:11s} {delay:5.2f} {len(ps):2d}  {status:22s} {med(ps, 'a_result_s'):10.2f} "
                  f"{med(ps, 'b_onset_s'):9.2f} {med(ps, 'b_start_minus_a_result_s'):20.2f}  {verdicts}")
        print("A status: franka_gripper goal status (succeeded / canceled / aborted). B onset: B send -> fingers turn to "
              "B's direction (extrapolated at 0.1 m/s). B start - A result < 0: the hand started B before A ended.")
    return pairs


def _count(items):
    out = {}
    for x in items:
        out[x] = out.get(x, 0) + 1
    return out


def analyze_random(run_dir: Path, motion_threshold_m=0.001, quiet=False) -> list[dict]:
    t, w, _, events = _load(run_dir)
    events = sorted([e for e in events if e.get("mode") == "random"], key=lambda e: int(e["send_ns"]))
    meta = json.loads((run_dir / "metadata.json").read_text()).get("args", {})
    out = []
    for i, e in enumerate(events):
        send, res = int(e["send_ns"]), _ns(e, "result_ns")
        nxt = int(events[i + 1]["send_ns"]) if i + 1 < len(events) else send + int(6e9)
        end = (res or nxt) + int(0.3e9)
        prev = out[-1] if out else None
        row = {"goal": i, "command": e["command"], "status": e.get("status", ""), "success": e.get("success", ""),
               "in_flight_at_send": e.get("in_flight_at_send", ""),
               "result_s": (res - send) * 1e-9 if res else float("nan"),
               "onset_s": reversal_onset(t, w, send, end, opening=e["command"] == "open", threshold_m=motion_threshold_m),
               "prev_status": prev["status"] if prev else "",
               "prev_result_after_send_s": ((_ns(events[i - 1], "result_ns") - send) * 1e-9
                                            if i > 0 and _ns(events[i - 1], "result_ns") else float("nan"))}
        out.append(row)
    if out:
        with (run_dir / "random_goals.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(out[0].keys()))
            writer.writeheader()
            writer.writerows(out)
    if not quiet:
        req_path = run_dir / "requests.csv"
        n_changes = 0
        if req_path.exists():
            with req_path.open() as f:
                req = [int(r["request_close"]) for r in csv.DictReader(f)]
            n_changes = int(np.sum(np.diff(req) != 0)) if len(req) > 1 else 0
        overl = [r for r in out if r["in_flight_at_send"] in ("True", "1", True)]
        print(f"run {run_dir}: queue {meta.get('queue')}, {n_changes} request changes, {len(out)} goals "
              f"({', '.join(f'{k} {v}' for k, v in sorted(_count(r['status'] for r in out).items()))}); "
              f"{len(overl)} sent while another goal ran")
        for cmd in ("grasp", "open"):
            rs = [r for r in out if r["command"] == cmd]
            if rs:
                print(f"  {cmd:5s} n {len(rs):3d}: onset {np.nanmedian([r['onset_s'] for r in rs]):.2f} s, "
                      f"result {np.nanmedian([r['result_s'] for r in rs]):.2f} s (median)")
        if overl:
            print(f"  goals sent while another ran: previous goal ended {', '.join(f'{k} {v}' for k, v in sorted(_count(r['prev_status'] for r in overl).items()))}; "
                  f"previous result came {np.nanmedian([r['prev_result_after_send_s'] for r in overl]):.2f} s after the new send "
                  f"(median), new goal onset {np.nanmedian([r['onset_s'] for r in overl]):.2f} s")
    return out


def analyze_run(run_dir: Path, motion_threshold_m=0.001, quiet=False):
    meta = json.loads((run_dir / "metadata.json").read_text()) if (run_dir / "metadata.json").exists() else {}
    mode = meta.get("args", {}).get("mode", "sequence")
    if mode in ("overlap", "cancel"):
        return analyze_pairs(run_dir, motion_threshold_m, quiet)
    if mode == "random":
        return analyze_random(run_dir, motion_threshold_m, quiet)
    return analyze_sequence(run_dir, motion_threshold_m, quiet)


# --------------------------------------------------------------------------- probe (ROS)
def run_probe(args) -> Path:
    import rclpy
    from franka_msgs.action import Grasp, Move
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    from rclpy.signals import SignalHandlerOptions

    # Ctrl-C raises KeyboardInterrupt but keeps the context alive, so the recorded data can still be written.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("gripper_latency_probe")
    ns = f"/{args.side}_franka_gripper"
    finger_names = (f"{args.side}_fr3_finger_joint1", f"{args.side}_fr3_finger_joint2")
    samples = []  # buffered until the servers are up, so a failed start leaves no run directory
    latest = {"width": float("nan")}

    def on_joint_state(msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        if not all(n in index and index[n] < len(msg.position) for n in finger_names):
            return
        width = float(sum(msg.position[index[n]] for n in finger_names))
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        samples.append([node.get_clock().now().nanoseconds, stamp, f"{width:.6f}"])
        latest["width"] = width

    node.create_subscription(JointState, f"{ns}/joint_states", on_joint_state, 100)
    move_client = ActionClient(node, Move, f"{ns}/move")
    grasp_client = ActionClient(node, Grasp, f"{ns}/grasp")
    for client, name in ((move_client, "move"), (grasp_client, "grasp")):
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit(f"{ns}/{name} action server not available (robot launch with load_gripper:=true?)")
    t0 = time.monotonic()
    while not np.isfinite(latest["width"]) and time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not np.isfinite(latest["width"]):
        raise SystemExit(f"no {ns}/joint_states with {finger_names}")

    out_dir = Path(args.out).expanduser() / datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%Z")
    out_dir.mkdir(parents=True)
    width_file = (out_dir / "widths.csv").open("w", newline="")
    width_writer = csv.writer(width_file)
    width_writer.writerow(WIDTH_FIELDS)

    def flush_samples():
        width_writer.writerows(samples)
        samples.clear()
        width_file.flush()

    (out_dir / "metadata.json").write_text(json.dumps({"started_at": datetime.now().astimezone().isoformat(),
                                                       "args": vars(args), "gripper_ns": ns}, indent=2) + "\n")
    event_file = (out_dir / "events.csv").open("w", newline="")
    event_writer = csv.DictWriter(event_file, fieldnames=EVENT_FIELDS)
    event_writer.writeheader()
    counter = {"i": 0}

    def wait(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def make_goal(command, speed, width):
        if command == "grasp":
            goal = Grasp.Goal()
            goal.width, goal.speed, goal.force = width, speed, args.force
            goal.epsilon.inner = goal.epsilon.outer = args.epsilon
            return goal, grasp_client
        goal = Move.Goal()
        goal.width, goal.speed = width, speed
        return goal, move_client

    def send(cycle, command, speed, width, mode="sequence"):
        goal, client = make_goal(command, speed, width)
        row = {"index": counter["i"], "cycle": cycle, "command": command, "speed_mps": speed, "target_width_m": width,
               "width_at_send_m": f"{latest['width']:.6f}", "accept_ns": "", "result_ns": "", "accepted": "",
               "success": "", "error": "", "width_at_result_m": "", "mode": mode}
        counter["i"] += 1
        print(f"  cycle {cycle} {command:5s} speed {speed:.3f} -> width {width:.3f} ...", end="", flush=True)
        row["send_ns"] = node.get_clock().now().nanoseconds
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        handle = future.result()
        row["accept_ns"] = node.get_clock().now().nanoseconds
        row["accepted"] = bool(handle is not None and handle.accepted)
        if row["accepted"]:
            result_future = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
            if result_future.done():
                result = result_future.result().result
                row["result_ns"] = node.get_clock().now().nanoseconds
                row["success"], row["error"] = bool(result.success), str(result.error)
                row["status"] = GOAL_STATUS.get(result_future.result().status, result_future.result().status)
            else:
                row["error"] = f"no result within {args.timeout:.0f} s"
        row["width_at_result_m"] = f"{latest['width']:.6f}"
        event_writer.writerow(row)
        event_file.flush()
        flush_samples()
        print(f" accepted {row['accepted']}, success {row['success']}, "
              f"{(int(row['result_ns'] or row['accept_ns']) - row['send_ns']) * 1e-6:.0f} ms, "
              f"width {float(row['width_at_send_m']) * 1e3:.1f} -> {latest['width'] * 1e3:.1f} mm"
              + (f"  ({row['error']})" if row["error"] else ""))
        wait(args.settle)

    # ---- goals that do not block (overlap / cancel / random): callbacks fill the row, written once both ends are in
    pending = []

    def now_ns():
        return node.get_clock().now().nanoseconds

    def send_async(cycle, command, width, mode, delay="", on_done=None, in_flight=""):
        goal, client = make_goal(command, args.speeds[0], width)
        row = {"index": counter["i"], "cycle": cycle, "command": command, "speed_mps": args.speeds[0],
               "target_width_m": width, "width_at_send_m": f"{latest['width']:.6f}", "accept_ns": "", "result_ns": "",
               "accepted": "", "success": "", "error": "", "width_at_result_m": "", "mode": mode, "delay_s": delay,
               "status": "", "cancel_ns": "", "cancel_done_ns": "", "cancel_code": "", "in_flight_at_send": in_flight,
               "_handle": None, "_done": False}
        counter["i"] += 1

        def on_result(future):
            response = future.result()
            row["result_ns"] = now_ns()
            row["status"] = GOAL_STATUS.get(response.status, response.status)
            row["success"], row["error"] = bool(response.result.success), str(response.result.error)
            row["width_at_result_m"] = f"{latest['width']:.6f}"
            row["_done"] = True
            if on_done:
                on_done(row)

        def on_goal(future):
            handle = future.result()
            row["accept_ns"] = now_ns()
            row["accepted"] = bool(handle is not None and handle.accepted)
            if row["accepted"]:
                row["_handle"] = handle
                handle.get_result_async().add_done_callback(on_result)
            else:
                row["_done"] = True
                if on_done:
                    on_done(row)

        row["send_ns"] = now_ns()
        client.send_goal_async(goal).add_done_callback(on_goal)
        pending.append(row)
        return row

    def cancel(row):
        row["cancel_ns"] = now_ns()
        if row["_handle"] is None:  # not accepted yet: cancel as soon as it is
            row["cancel_code"] = "before accept"
            return

        def on_cancel(future):
            row["cancel_done_ns"] = now_ns()
            row["cancel_code"] = str(future.result().return_code)

        row["_handle"].cancel_goal_async().add_done_callback(on_cancel)

    def wait_until(cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            rclpy.spin_once(node, timeout_sec=0.01)
        return cond()

    def write_done(force=False):
        for row in [r for r in pending if r["_done"] or force]:
            event_writer.writerow({k: row.get(k, "") for k in EVENT_FIELDS})
            pending.remove(row)
        event_file.flush()
        flush_samples()

    def ensure(command):
        """Sequential goal to the start state of a pair (logged as mode 'reset')."""
        width = args.grasp_width if command == "grasp" else args.open_width
        send(-1, command, args.speeds[0], width, mode="reset")

    def run_pairs():
        a_cmd, b_cmd = ("grasp", "open") if args.pair == "grasp-open" else ("open", "grasp")
        width = {"grasp": args.grasp_width, "open": args.open_width}
        for delay in args.delays:
            for cycle in range(args.cycles):
                ensure(b_cmd)  # A starts from B's state (grasp-open: from open)
                print(f"  {args.mode} delay {delay:.2f} s cycle {cycle}: {a_cmd} ...", end="", flush=True)
                a = send_async(cycle, a_cmd, width[a_cmd], args.mode, delay)
                wait(delay)
                if args.mode == "cancel":
                    cancel(a)
                    if args.cancel_then == "result":
                        wait_until(lambda: a["_done"], args.timeout)
                b = send_async(cycle, b_cmd, width[b_cmd], args.mode, delay, in_flight=str(not a["_done"]))
                ok = wait_until(lambda: a["_done"] and b["_done"], 2 * args.timeout)
                wait(0.3)
                ms = lambda r: f"{(int(r['result_ns']) - int(r['send_ns'])) * 1e-6:.0f} ms" if r["result_ns"] else "-"
                print(f" A {a['status'] or 'no result'} ({ms(a)}), B {b_cmd} {b['status'] or 'no result'} ({ms(b)}), "
                      f"width now {latest['width'] * 1e3:.1f} mm" + ("" if ok else "  (timeout)"))
                write_done(force=True)
                wait(args.settle)

    def run_random():
        from fr3_husky_nn_policy.pickplace_cube_core import GripperCommandQueue

        rng = np.random.default_rng(args.seed)
        ensure("open")
        req_file = (out_dir / "requests.csv").open("w", newline="")
        req_writer = csv.writer(req_file)
        req_writer.writerow(REQUEST_FIELDS)
        queue = GripperCommandQueue()  # latest: exactly the pick-place node's rule
        state = {"request": False, "sent": False, "current": None}

        def hold():
            lo, hi = args.hold_short if rng.random() < args.short_prob else args.hold_long
            return float(rng.uniform(lo, hi))

        def done(row):
            if state["current"] is row:
                queue.on_result()

        period, start = 0.05, time.monotonic()
        next_tick, next_flip, tick = start, start + hold(), 0
        print(f"  random requests for {args.duration:.0f} s, queue {args.queue}")
        try:
            while time.monotonic() - start < args.duration:
                t_now = time.monotonic()
                if t_now < next_tick:
                    rclpy.spin_once(node, timeout_sec=min(0.005, next_tick - t_now))
                    continue
                next_tick += period
                if t_now >= next_flip:
                    state["request"] = not state["request"]
                    next_flip += hold()
                cur = state["current"]
                busy = cur is not None and not cur["_done"]
                command = None
                if args.queue == "latest":
                    sent = queue.update(-1.0 if state["request"] else 1.0)
                    command = None if sent is None else ("grasp" if sent else "open")
                elif state["request"] != state["sent"]:
                    if args.queue == "cancel" and busy:
                        cancel(cur)
                    command = "grasp" if state["request"] else "open"
                if command:
                    state["sent"] = command == "grasp"
                    width = args.grasp_width if command == "grasp" else args.open_width
                    state["current"] = send_async(tick, command, width, "random", on_done=done, in_flight=str(busy))
                req_writer.writerow([tick, now_ns(), int(state["request"]), int(state["sent"]),
                                     int(any(not r["_done"] for r in pending))])
                tick += 1
                if tick % 20 == 0:
                    write_done()
                    req_file.flush()
            wait_until(lambda: all(r["_done"] for r in pending), 2 * args.timeout)
        finally:
            req_file.close()
            write_done(force=True)

    try:
        if args.mode in ("overlap", "cancel"):
            run_pairs()
        elif args.mode == "random":
            run_random()
        else:
            for speed in args.speeds:
                print(f"speed {speed} m/s")
                send(-1, "open", speed, args.open_width)  # start from open
                for cycle in range(args.cycles):
                    send(cycle, "grasp", speed, args.grasp_width)
                    send(cycle, "open", speed, args.open_width)
                    if args.move_close:
                        send(cycle, "close", speed, args.move_close_width)
                        send(cycle, "open", speed, args.open_width)
            if args.idle_open:  # Move to the current width: pure command overhead
                for cycle in range(args.cycles):
                    send(cycle, "open", args.speeds[-1], args.open_width)
    except KeyboardInterrupt:
        print("\ninterrupted; analysing what was recorded (the last command may still be running on the gripper)")
    finally:
        try:
            wait(0.3)
        except Exception:  # never lose the recorded data over the final spin
            pass
        write_done(force=True)
        flush_samples()
        event_file.close()
        width_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return out_dir


def main(argv=None):
    parser = argparse.ArgumentParser(description="Franka gripper latency / speed probe (arms do not move)")
    parser.add_argument("--side", choices=("left", "right"), default="right")
    parser.add_argument("--cycles", type=int, default=10)
    parser.add_argument("--speeds", type=float, nargs="+", default=[0.1], help="m/s; the cube-lift node uses 0.1")
    parser.add_argument("--grasp-width", type=float, default=0.0)
    parser.add_argument("--epsilon", type=float, default=0.08)
    parser.add_argument("--force", type=float, default=30.0)
    parser.add_argument("--open-width", type=float, default=0.08)
    parser.add_argument("--move-close", action="store_true", help="also time Move-to-close (vs Grasp)")
    parser.add_argument("--move-close-width", type=float, default=0.01)
    parser.add_argument("--idle-open", action="store_true", help="also time Move to the current (open) width")
    parser.add_argument("--settle", type=float, default=1.0, help="s to wait after each result")
    parser.add_argument("--timeout", type=float, default=6.0, help="s per goal response / result")
    parser.add_argument("--motion-threshold", type=float, default=0.001, help="m of width change = motion start")
    parser.add_argument("--out", default=str(_default_out_dir()))
    parser.add_argument("--yes", action="store_true", help="skip the 'fingers clear?' prompt")
    parser.add_argument("--analyze", metavar="RUN_DIR", help="only re-analyse a recorded run")
    # 12-08: a new goal while one runs
    parser.add_argument("--mode", choices=("sequence", "overlap", "cancel", "random"), default="sequence",
                        help="sequence: wait for every result (default); overlap/cancel: goal B d s after goal A; "
                             "random: random 20 Hz request stream")
    parser.add_argument("--delays", type=float, nargs="+", default=[0.3, 0.9, 1.6, 2.3],
                        help="overlap/cancel: s from goal A to goal B (A = grasp on the cube: onset ~0.7, contact ~1.1, "
                             "result ~2.7 s)")
    parser.add_argument("--pair", choices=("grasp-open", "open-grasp"), default="grasp-open",
                        help="overlap/cancel: A then B")
    parser.add_argument("--cancel-then", choices=("now", "result"), default="now",
                        help="cancel: send B right after the cancel request, or after A's result")
    parser.add_argument("--duration", type=float, default=60.0, help="random: s of requests")
    parser.add_argument("--queue", choices=("latest", "preempt", "cancel"), default="latest",
                        help="random: latest = pick-place node (one goal at a time, latest after the result); "
                             "preempt = send on every change; cancel = cancel the running goal, then send")
    parser.add_argument("--hold-short", type=float, nargs=2, default=[0.05, 0.4], help="random: short hold range s")
    parser.add_argument("--hold-long", type=float, nargs=2, default=[0.4, 3.0], help="random: long hold range s")
    parser.add_argument("--short-prob", type=float, default=0.5, help="random: probability of a short hold")
    parser.add_argument("--seed", type=int, default=0, help="random: request stream seed")
    args = parser.parse_args(argv)
    if args.analyze:
        analyze_run(Path(args.analyze), args.motion_threshold)
        return
    if not args.yes:
        what = {"sequence": f"open/close {args.cycles} x {len(args.speeds)} times",
                "overlap": f"run {len(args.delays) * args.cycles} {args.pair} pairs (B sent while A runs, no cancel)",
                "cancel": f"run {len(args.delays) * args.cycles} {args.pair} pairs (A cancelled, then B)",
                "random": f"open/close at random for {args.duration:.0f} s (queue {args.queue})"}[args.mode]
        answer = input(f"{args.side} gripper will {what}. "
                       "Fingers clear (nothing between them unless intended)? [y/N] ")
        if answer.strip().lower() != "y":
            return
    run_dir = run_probe(args)
    analyze_run(run_dir, args.motion_threshold)


if __name__ == "__main__":
    main()
