"""ROS-free tests for the gripper probe analysis of the overlap / cancel / random modes (12-08)."""

import csv
import json

import numpy as np

from fr3_husky_nn_policy.gripper_latency_probe import (EVENT_FIELDS, REQUEST_FIELDS, analyze_run, pair_metrics,
                                                      reversal_onset)

S = 1_000_000_000  # ns


def width_trace(segments, t_end=8.0, dt=0.1, w0=0.076):
    """Piecewise-linear width at 0.1 m/s: segments = [(t_start, target), ...] in s / m."""
    t = np.arange(0.0, t_end, dt)
    w = np.empty_like(t)
    cur, seg = w0, list(segments)
    target, start = w0, 0.0
    for i, ti in enumerate(t):
        while seg and ti >= seg[0][0]:
            start, target = seg.pop(0)
            cur = w[i - 1] if i else w0
            t_seg = start
        if target == cur:
            w[i] = cur
        else:
            step = 0.1 * (ti - t_seg)
            w[i] = max(target, cur - step) if target < cur else min(target, cur + step)
    return (t * S).astype(np.int64), w


def test_reversal_onset_when_still_closing():
    # grasp starts at 0.6 s towards a 47 mm cube (reached at ~0.89 s); open sent at 0.7 s starts at 1.4 s
    t, w = width_trace([(0.6, 0.047), (1.4, 0.076)])
    onset = reversal_onset(t, w, int(0.7 * S), int(4 * S), opening=True)
    assert abs(onset - 0.7) < 0.12


def test_pair_verdicts():
    t, w = width_trace([(0.6, 0.047), (2.8, 0.076)])  # B (open) starts only after A's result at 2.7 s
    a = {"cycle": "0", "command": "grasp", "send_ns": str(0), "result_ns": str(int(2.7 * S)), "status": "succeeded",
         "mode": "overlap", "delay_s": "1.6"}
    b = {"cycle": "0", "command": "open", "send_ns": str(int(1.6 * S)), "accept_ns": str(int(1.61 * S)),
         "result_ns": str(int(3.4 * S)), "status": "succeeded", "accepted": "True", "mode": "overlap", "delay_s": "1.6"}
    m = pair_metrics(t, w, a, b)
    assert m["verdict"] == "B waited for A's result"
    assert abs(m["b_onset_s"] - 1.2) < 0.12

    # the hand drops A when B arrives: A aborted 0.1 s after B's send, B starts 0.5 s after its send
    t, w = width_trace([(0.6, 0.047), (2.1, 0.076)])
    a.update(result_ns=str(int(1.7 * S)), status="aborted")
    m = pair_metrics(t, w, a, b)
    assert m["verdict"] == "A cut short"
    assert abs(m["b_onset_s"] - 0.5) < 0.12

    # B is taken while A still runs: A succeeds at 2.7 s, but the fingers turn at 2.0 s
    t, w = width_trace([(0.6, 0.047), (2.0, 0.076)])
    a.update(result_ns=str(int(2.7 * S)), status="succeeded")
    m = pair_metrics(t, w, a, b)
    assert m["verdict"] == "B started before A's result"

    # cancel at 0.3 s, before A moved: A canceled, B (open) has nothing to do
    t, w = width_trace([])
    a.update(result_ns=str(int(0.35 * S)), status="canceled")
    b.update(send_ns=str(int(0.3 * S)), result_ns=str(int(1.0 * S)))
    m = pair_metrics(t, w, a, b)
    assert m["verdict"] == "A cut short (B no motion)"


def _write_run(tmp_path, mode, events, t, w, requests=None, extra_args=None):
    run = tmp_path / mode
    run.mkdir()
    (run / "metadata.json").write_text(json.dumps({"args": {"mode": mode, **(extra_args or {})}}))
    with (run / "widths.csv").open("w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(("recv_ns", "stamp_ns", "width_m"))
        wr.writerows((int(ti), int(ti), f"{wi:.6f}") for ti, wi in zip(t, w))
    with (run / "events.csv").open("w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=EVENT_FIELDS)
        wr.writeheader()
        for e in events:
            wr.writerow({k: e.get(k, "") for k in EVENT_FIELDS})
    if requests is not None:
        with (run / "requests.csv").open("w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(REQUEST_FIELDS)
            wr.writerows(requests)
    return run


def test_analyze_pairs_writes_pairs_csv(tmp_path):
    t, w = width_trace([(0.6, 0.047), (2.8, 0.076)])
    events = [{"index": 0, "cycle": -1, "command": "open", "send_ns": 0, "mode": "reset", "status": "succeeded"},
              {"index": 1, "cycle": 0, "command": "grasp", "send_ns": 0, "result_ns": int(2.7 * S), "mode": "overlap",
               "delay_s": 1.6, "status": "succeeded", "accepted": True},
              {"index": 2, "cycle": 0, "command": "open", "send_ns": int(1.6 * S), "result_ns": int(3.4 * S),
               "mode": "overlap", "delay_s": 1.6, "status": "succeeded", "accepted": True}]
    run = _write_run(tmp_path, "overlap", events, t, w)
    pairs = analyze_run(run, quiet=True)
    assert len(pairs) == 1 and pairs[0]["verdict"] == "B waited for A's result"
    assert (run / "pairs.csv").exists()


def test_analyze_random(tmp_path):
    t, w = width_trace([(0.6, 0.047), (2.8, 0.076), (4.5, 0.047)])
    events = [{"index": 0, "cycle": -1, "command": "open", "send_ns": 0, "mode": "reset"},
              {"index": 1, "cycle": 0, "command": "grasp", "send_ns": 0, "result_ns": int(2.7 * S), "mode": "random",
               "status": "succeeded", "in_flight_at_send": "False"},
              {"index": 2, "cycle": 40, "command": "open", "send_ns": int(2.0 * S), "result_ns": int(3.4 * S),
               "mode": "random", "status": "succeeded", "in_flight_at_send": "True"},
              {"index": 3, "cycle": 80, "command": "grasp", "send_ns": int(4.0 * S), "result_ns": int(6.5 * S),
               "mode": "random", "status": "succeeded", "in_flight_at_send": "False"}]
    requests = [(k, int(k * 0.05 * S), int(k < 40 or k >= 80), int(k < 40 or k >= 80), 0) for k in range(150)]
    run = _write_run(tmp_path, "random", events, t, w, requests, {"queue": "preempt"})
    goals = analyze_run(run, quiet=True)
    assert [g["command"] for g in goals] == ["grasp", "open", "grasp"]
    assert abs(goals[1]["prev_result_after_send_s"] - 0.7) < 1e-6
    assert (run / "random_goals.csv").exists()
