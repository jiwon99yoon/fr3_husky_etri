"""One-screen summary of a cube pick-place run (ppo_pickplace_cube_policy_node), for the 12-11 vision tests.

    ros2 run fr3_husky_nn_policy cube_run_summary              # newest run under <package>/data/dual_fr3_pick_place_cube
    ros2 run fr3_husky_nn_policy cube_run_summary RUN_DIR
    ros2 run fr3_husky_nn_policy cube_run_summary --all DIR    # one TSV row per run under DIR (5070 analysis)

Vision gaps are counted on the raw pose as received (``object_raw_age_ms``, 12-11 node; older traces fall back to
the policy's ``object_pose_age_ms``): a gap is a run of policy ticks whose pose is older than ``--gap_ms`` (200 ms,
the start check's stale limit), and its length is the largest age in that run. "closed" = the fingers were closed on
something (width < 60 mm) for most of the gap, i.e. the hand was holding the cube (hand occlusion while carrying).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

TASK_DIR = "dual_fr3_pick_place_cube"
CLOSED_WIDTH_M = 0.06


def _float(value) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def _pct(values: list[float], q: float) -> float:
    values = sorted(v for v in values if math.isfinite(v))
    return values[int(q * (len(values) - 1))] if values else math.nan


def vision_gaps(t: list[float], age_ms: list[float], width_m: list[float], gap_ms: float = 200.0) -> list[dict]:
    """Runs of ticks with a pose older than gap_ms: start [s], length [s] (the largest age in the run), closed."""
    gaps, run = [], []
    for k, age in enumerate(age_ms + [0.0]):  # sentinel closes a run that lasts to the end
        if k < len(age_ms) and math.isfinite(age) and age > gap_ms:
            run.append(k)
            continue
        if run:
            length = max(age_ms[i] for i in run) * 1e-3
            closed = sum(width_m[i] < CLOSED_WIDTH_M for i in run) > len(run) / 2
            gaps.append({"start_s": t[run[0]] - age_ms[run[0]] * 1e-3, "length_s": length, "closed": closed})
            run = []
    return gaps


def load(run_dir: Path, gap_ms: float = 200.0) -> dict:
    meta = json.loads((run_dir / "metadata.json").read_text())
    rows = list(csv.DictReader((run_dir / "trace.csv").open()))
    events_path = run_dir / "gripper_events.csv"
    events = list(csv.DictReader(events_path.open())) if events_path.exists() else []
    col = lambda name: [_float(r.get(name)) for r in rows]  # noqa: E731
    t, width = col("elapsed_s"), col("finger_width_m")
    raw = col("object_raw_age_ms")
    raw_known = any(math.isfinite(v) for v in raw)
    age = raw if raw_known else col("object_pose_age_ms")
    final = meta.get("final_cube_vs_goal", {})
    test = meta.get("vision_test") or final.get("vision_test") or {}
    out = {
        "run": run_dir.name,
        "model": Path(str(meta.get("model_path", ""))).name,
        "mode": meta.get("mode", ""),
        "end": meta.get("end_reason", "(not finalized)"),
        "success": final.get("success"),
        "first_success_s": final.get("first_success_s"),
        "error_xy_cm": 100 * _float(final.get("error_xy_m")),
        "tilt_deg": _float(final.get("tilt_deg")),
        "released": final.get("released"),
        "steps": len(rows),
        "delay_ms": 1e3 * _float(test.get("extra_delay_s", 0.0)),
        "blackout_s": _float(test.get("carry_blackout_s", 0.0)),
        "blackout_started_s": test.get("blackout_started_s"),
        "blacked_out": test.get("poses_blacked_out", 0),
        "raw_age_source": "raw" if raw_known else "policy view (pre-12-11 trace)",
        "gaps": vision_gaps(t, age, width, gap_ms),
        "raw_stamp_age_ms": col("object_raw_stamp_age_ms") if raw_known else col("object_stamp_age_ms"),
        "policy_age_ms": col("object_pose_age_ms"),
        "gripper": [(e["command"], e["event"], _float(e["elapsed_s"]), _float(e["finger_width_m"])) for e in events
                    if e["event"] in ("send", "would_send", "result", "rejected")],
    }
    return out


def _gap_text(gaps: list[dict]) -> str:
    if not gaps:
        return "none"
    longest = max(gaps, key=lambda g: g["length_s"])
    held = sum(g["closed"] for g in gaps)
    return (f"{len(gaps)} ({held} while holding), longest {longest['length_s']:.2f} s from {longest['start_s']:.2f} s"
            f"{' while holding' if longest['closed'] else ''}")


def print_run(s: dict) -> None:
    ok = {True: "1", False: "0", None: "-"}[s["success"]]
    first = f" (first {s['first_success_s']} s)" if s["first_success_s"] is not None else ""
    print(f"run      {s['run']}  {s['model']} ({s['mode']}), {s['steps']} ticks")
    print(f"result   success {ok}{first} | xy {s['error_xy_cm']:.1f} cm | tilt {s['tilt_deg']:.1f} deg | "
          f"released {s['released']} | end: {s['end']}")
    if s["delay_ms"] > 0 or s["blackout_s"] > 0:
        started = (f"from {s['blackout_started_s']} s ({s['blacked_out']} poses dropped)"
                   if s["blackout_started_s"] is not None else "NOT TRIGGERED (cube never seen carried)")
        blackout = f", carry blackout {s['blackout_s']:.2f} s {started}" if s["blackout_s"] > 0 else ""
        print(f"injected extra delay {s['delay_ms']:.0f} ms{blackout}")
    else:
        print("injected none")
    st, pa = s["raw_stamp_age_ms"], s["policy_age_ms"]
    print(f"vision   real gaps > 0.2 s: {_gap_text(s['gaps'])} [{s['raw_age_source']}]")
    print(f"         stamp age med {_pct(st, 0.5):.0f} / p95 {_pct(st, 0.95):.0f} ms | policy pose age med "
          f"{_pct(pa, 0.5):.0f} / p95 {_pct(pa, 0.95):.0f} / max {_pct(pa, 1.0):.0f} ms")
    if s["gripper"]:
        text = ", ".join(f"{c} {ev} {ts:.2f} s" + (f" ({1e3 * w:.0f} mm)" if ev == "result" else "")
                         for c, ev, ts, w in s["gripper"][:8])
        more = f" ... (+{len(s['gripper']) - 8})" if len(s["gripper"]) > 8 else ""
        print(f"gripper  {text}{more}")
    longest = max((g["length_s"] for g in s["gaps"]), default=0.0)
    print(f"for the table: success {ok} | xy {s['error_xy_cm']:.1f} cm | tilt {s['tilt_deg']:.1f} | "
          f"longest real gap {longest:.2f} s | blackout from {s['blackout_started_s']}")


TSV = ("run", "model", "mode", "success", "first_success_s", "error_xy_cm", "tilt_deg", "released", "delay_ms",
       "blackout_s", "blackout_started_s", "blacked_out", "n_gaps", "n_gaps_holding", "longest_gap_s",
       "stamp_age_med_ms", "stamp_age_p95_ms", "policy_age_med_ms", "policy_age_max_ms", "end")


def tsv_row(s: dict) -> list:
    return [s["run"], s["model"], s["mode"], s["success"], s["first_success_s"], round(s["error_xy_cm"], 2),
            round(s["tilt_deg"], 2), s["released"], round(s["delay_ms"]), s["blackout_s"], s["blackout_started_s"],
            s["blacked_out"], len(s["gaps"]), sum(g["closed"] for g in s["gaps"]),
            round(max((g["length_s"] for g in s["gaps"]), default=0.0), 3),
            round(_pct(s["raw_stamp_age_ms"], 0.5)), round(_pct(s["raw_stamp_age_ms"], 0.95)),
            round(_pct(s["policy_age_ms"], 0.5)), round(_pct(s["policy_age_ms"], 1.0)), s["end"]]


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run_dir", nargs="?", help=f"run directory (default: newest under <package>/data/{TASK_DIR})")
    parser.add_argument("--all", metavar="DIR", help="one TSV row per run directory under DIR")
    parser.add_argument("--gap_ms", type=float, default=200.0, help="pose age counted as a vision gap [ms]")
    args = parser.parse_args(argv)
    if args.all:
        runs = sorted(p.parent for p in Path(args.all).expanduser().glob("*/metadata.json"))
        print("\t".join(TSV))
        for run in runs:
            try:
                print("\t".join("" if v is None else str(v) for v in tsv_row(load(run, args.gap_ms))))
            except (OSError, ValueError, KeyError) as error:
                print(f"{run.name}\tERROR {error!r}")
        return
    if args.run_dir:
        run_dir = Path(args.run_dir).expanduser()
    else:
        root = Path(__file__).resolve().parents[2] / "data" / TASK_DIR
        runs = [p.parent for p in root.glob("*/metadata.json")]
        if not runs:
            raise SystemExit(f"no run directories under {root}")
        run_dir = max(runs, key=lambda p: p.stat().st_mtime)
    print_run(load(run_dir, args.gap_ms))


if __name__ == "__main__":
    main()
