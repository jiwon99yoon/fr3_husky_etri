"""Check the cube vision pose against a known position before running the pick-place policy (no robot motion).

Listens to the cube pose topic (``geometry_msgs/PoseStamped``, as the pick-place node) for ``--seconds``, brings
each pose into ``base`` with TF exactly as the node does, and prints

- rate, longest gap and gaps > 0.2 s (marker lost),
- mean / std / min-max of x, y, z, tilt and yaw (yaw folded to +-45 deg like the node's ``canonical_cube_quat``),
- largest jump between consecutive poses,
- with ``--expect X Y Z``: mean minus the expected position (e.g. a cube centred between the open fingers at a
  known FK pose, or a taped table mark),
- the TF ``base <- <pose frame>`` used, so a camera calibration change shows up as numbers.

Samples go to ``<out>/<label>_<time>.csv`` and one line per check to ``<out>/summary.csv``. ``--report`` reads that
file (latest check per label) and says whether the offsets are small (all within 1.5 cm), one constant offset
(spread <= 1 cm) or position dependent (calibration), and writes the node's ``object_position_offset_m`` to use into
``<out>/../object_position_offset_m.txt`` (removed when the policy should not run).

12-08 shadow: the cube put at R1 (0.50, -0.05) read (0.569, 0.046), yaw -31 deg, and a second position gave jumps of
6-10 cm and tilt 21-55 deg. Placing the cube with the arm (centred between the fingers at a known FK pose) and
checking here separates a placement error, a calibration offset and vision noise.

    ros2 run fr3_husky_nn_policy cube_pose_check --seconds 10 --expect 0.50 -0.05 0.395 --expect-yaw 0 --label R1
    ros2 run fr3_husky_nn_policy cube_pose_check --report
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from .boxlift_core import transform_pose, yaw_from_quat
from .pickplace_cube_core import canonical_cube_quat, cube_tilt_deg

FIELDS = ("recv_ns", "stamp_ns", "frame_id", "x", "y", "z", "qx", "qy", "qz", "qw", "tilt_deg", "yaw_deg")
SUMMARY_FIELDS = ("time", "label", "n", "expect_x", "expect_y", "expect_z", "expect_yaw", "offset_applied", "mean_x",
                  "mean_y", "mean_z", "xy_std_mm", "xy_range_mm", "max_jump_cm", "tilt_max", "yaw_mean", "gaps",
                  "dx_cm", "dy_cm", "dz_cm", "ok_noise", "ok_tilt", "ok_gap", "ok_offset", "ok_yaw")
GAP_S = 0.2
OFFSET_FILE = "object_position_offset_m.txt"  # next to the day folders; read by the procedure's launch / param set
OFFSET_TOL_CM = 1.5  # training vision noise is 1 cm; the node accepts the start 1 cm outside the region
SPREAD_TOL_CM = 1.0
YAW_TOL_DEG = 5.0


def _default_out_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "data" / "cube_pose_check"


def _fold_yaw(deg: float) -> float:
    return (deg + 45.0) % 90.0 - 45.0


def summarize(rows: list[dict], expect=None, duration_s: float | None = None, expect_yaw: float | None = None) -> dict:
    """ROS-free summary of the recorded poses (``rows`` with FIELDS as numbers)."""
    if not rows:
        return {"n": 0}
    t = np.array([r["recv_ns"] for r in rows], dtype=np.float64) * 1e-9
    xyz = np.array([[r["x"], r["y"], r["z"]] for r in rows], dtype=np.float64)
    tilt = np.array([r["tilt_deg"] for r in rows], dtype=np.float64)
    yaw = np.array([r["yaw_deg"] for r in rows], dtype=np.float64)
    gaps = np.diff(t) if len(t) > 1 else np.zeros(0)
    steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1) if len(xyz) > 1 else np.zeros(0)
    span = duration_s if duration_s else (t[-1] - t[0])
    out = {
        "n": len(rows),
        "rate_hz": len(rows) / span if span > 0 else float("nan"),
        "max_gap_ms": 1e3 * float(gaps.max()) if gaps.size else float("nan"),
        "gaps_over_0p2s": int((gaps > GAP_S).sum()),
        "max_jump_cm": 1e2 * float(steps.max()) if steps.size else 0.0,
    }
    for name, values in (("x", xyz[:, 0]), ("y", xyz[:, 1]), ("z", xyz[:, 2]), ("tilt", tilt), ("yaw", yaw)):
        out[name] = {"mean": float(values.mean()), "std": float(values.std()), "min": float(values.min()),
                     "max": float(values.max())}
    if expect is not None:
        d = xyz.mean(axis=0) - np.asarray(expect, dtype=np.float64)
        out["offset_cm"] = [float(v) for v in 1e2 * d]
        out["offset_xy_cm"] = float(1e2 * math.hypot(d[0], d[1]))
    if expect_yaw is not None:
        out["yaw_error_deg"] = _fold_yaw(out["yaw"]["mean"] - expect_yaw)
    return out


def checks(s: dict) -> dict:
    """Pass / fail per check (None when not applicable)."""
    if s.get("n", 0) == 0:
        return {"ok_noise": False, "ok_tilt": False, "ok_gap": False, "ok_offset": None, "ok_yaw": None}
    xy_std = math.hypot(s["x"]["std"], s["y"]["std"])
    xy_range = max(s["x"]["max"] - s["x"]["min"], s["y"]["max"] - s["y"]["min"])
    return {
        "ok_noise": xy_std <= 0.005 and xy_range <= 0.03 and s["z"]["max"] - s["z"]["min"] <= 0.03,
        "ok_tilt": s["tilt"]["max"] <= 10.0,
        "ok_gap": s["gaps_over_0p2s"] == 0,
        "ok_offset": (s["offset_xy_cm"] <= OFFSET_TOL_CM and abs(s["offset_cm"][2]) <= OFFSET_TOL_CM)
        if "offset_cm" in s else None,
        "ok_yaw": abs(s["yaw_error_deg"]) <= YAW_TOL_DEG if "yaw_error_deg" in s else None,
    }


def verdict(s: dict) -> list[str]:
    """Plain-language checks against what training saw (vision noise 1 cm, delay 1-3 steps, tilt < 20 at start)."""
    if s.get("n", 0) == 0:
        return ["FAIL NO POSES: is the vision node running, is the marker visible, is TF base <- pose frame there?"]
    c = checks(s)
    tag = {True: "OK  ", False: "FAIL"}
    xy_std = math.hypot(s["x"]["std"], s["y"]["std"])
    xy_range = max(s["x"]["max"] - s["x"]["min"], s["y"]["max"] - s["y"]["min"])
    lines = [
        f"{tag[c['ok_noise']]} noise: xy std {1e3 * xy_std:.1f} mm (<= 5), xy range {1e3 * xy_range:.0f} mm (<= 30), "
        f"max jump {s['max_jump_cm']:.1f} cm",
        f"{tag[c['ok_tilt']]} tilt: mean {s['tilt']['mean']:.1f}, max {s['tilt']['max']:.1f} deg "
        "(<= 10 for a standing cube; the node refuses > 20 at start)",
        f"{tag[c['ok_gap']]} dropouts: {s['gaps_over_0p2s']} gaps > 0.2 s, longest {s['max_gap_ms']:.0f} ms, "
        f"rate {s['rate_hz']:.1f} Hz",
    ]
    if c["ok_offset"] is not None:
        dx, dy, dz = s["offset_cm"]
        lines.append(f"{tag[c['ok_offset']]} vs expected: dx {dx:+.1f}, dy {dy:+.1f}, dz {dz:+.1f} cm "
                     f"(|dxy| {s['offset_xy_cm']:.1f} <= {OFFSET_TOL_CM}, |dz| <= {OFFSET_TOL_CM})")
    if c["ok_yaw"] is not None:
        lines.append(f"{tag[c['ok_yaw']]} yaw vs expected: {s['yaw_error_deg']:+.1f} deg (<= {YAW_TOL_DEG:.0f}, "
                     "folded to +-45)")
    return lines


def summary_row(s: dict, label: str, expect, expect_yaw, offset_applied) -> dict:
    c = checks(s)
    row = {k: "" for k in SUMMARY_FIELDS}
    row.update(time=datetime.now().strftime("%H:%M:%S"), label=label, n=s.get("n", 0),
               offset_applied=" ".join(f"{v:.4f}" for v in offset_applied), **c)
    if expect is not None:
        row.update(expect_x=expect[0], expect_y=expect[1], expect_z=expect[2])
    if expect_yaw is not None:
        row["expect_yaw"] = expect_yaw
    if s.get("n", 0):
        row.update(mean_x=round(s["x"]["mean"], 4), mean_y=round(s["y"]["mean"], 4), mean_z=round(s["z"]["mean"], 4),
                   xy_std_mm=round(1e3 * math.hypot(s["x"]["std"], s["y"]["std"]), 2),
                   xy_range_mm=round(1e3 * max(s["x"]["max"] - s["x"]["min"], s["y"]["max"] - s["y"]["min"]), 1),
                   max_jump_cm=round(s["max_jump_cm"], 2), tilt_max=round(s["tilt"]["max"], 1),
                   yaw_mean=round(s["yaw"]["mean"], 1), gaps=s["gaps_over_0p2s"])
        if "offset_cm" in s:
            row.update(dx_cm=round(s["offset_cm"][0], 2), dy_cm=round(s["offset_cm"][1], 2),
                       dz_cm=round(s["offset_cm"][2], 2))
    return row


def report(rows: list[dict]) -> tuple[list[str], np.ndarray | None]:
    """Decision over the latest check per label that had --expect (rows from summary.csv, strings).

    Returns the lines to print and the node ``object_position_offset_m`` to use (None: do not run the policy).
    """
    latest: dict[str, dict] = {}
    for r in rows:
        if r.get("expect_x", "") != "" and r.get("dx_cm", "") != "":
            latest[r["label"]] = r
    if not latest:
        return ["no checks with --expect yet"], None
    lines = ["label   dx    dy    dz cm | noise tilt gaps yaw | offset applied"]
    for label, r in latest.items():
        flags = " ".join("ok" if r[k] == "True" else ("--" if r[k] == "" else "FAIL")
                         for k in ("ok_noise", "ok_tilt", "ok_gap", "ok_yaw"))
        lines.append(f"{label:6s} {float(r['dx_cm']):+5.1f} {float(r['dy_cm']):+5.1f} {float(r['dz_cm']):+5.1f} | "
                     f"{flags} | {r['offset_applied']}")
    bad_vision = [k for k, r in latest.items() if not all(r[f] == "True" for f in ("ok_noise", "ok_tilt", "ok_gap"))]
    d = np.array([[float(r[k]) for k in ("dx_cm", "dy_cm", "dz_cm")] for r in latest.values()])
    mean = d.mean(axis=0)
    spread = float(np.max(np.linalg.norm(d - mean, axis=1)))
    worst = float(np.max(np.hypot(d[:, 0], d[:, 1])))
    applied = {r["offset_applied"] for r in latest.values()}
    lines.append(f"mean offset dx {mean[0]:+.1f}, dy {mean[1]:+.1f}, dz {mean[2]:+.1f} cm; "
                 f"largest |dxy| {worst:.1f} cm; spread around the mean {spread:.1f} cm")
    if len(applied) > 1:
        lines.append("RESULT MIXED: the checks used different --offset values; redo them with one setting")
        return lines, None
    prev = np.array([float(v) for v in next(iter(applied)).split()])
    if bad_vision:
        lines.append(f"VISION UNSTABLE at {', '.join(bad_vision)}: "
                     "fix the marker / lighting there or leave those pairs out")
    if worst <= OFFSET_TOL_CM and abs(mean[2]) <= OFFSET_TOL_CM:
        lines.append(f"RESULT ALL OK: keep object_position_offset_m {format_offset(prev)}")
        return lines, prev
    if spread <= SPREAD_TOL_CM:
        total = np.round(prev - 1e-2 * mean, 3)
        lines.append(f"RESULT CONSTANT OFFSET: use object_position_offset_m {format_offset(total)} "
                     "(includes the --offset used in these checks)")
        return lines, total
    lines.append("RESULT POSITION-DEPENDENT OFFSET: the camera calibration (rotation) is off; "
                 "a constant correction will not do. Do not run the policy; send summary.csv and the csv files "
                 "to the 5070")
    return lines, None


def format_offset(offset) -> str:
    """As the node parameter / launch argument: ``[dx, dy, dz]`` in metres."""
    return "[" + ", ".join(f"{float(v):.3f}" for v in offset) + "]"


def _print(s: dict, label: str, transform_text: str) -> None:
    print(f"\n== {label}: {s.get('n', 0)} poses")
    if transform_text:
        print(transform_text)
    if s.get("n", 0):
        for name, unit in (("x", "m"), ("y", "m"), ("z", "m"), ("tilt", "deg"), ("yaw", "deg")):
            v, d = s[name], 4 if unit == "m" else 1
            print(f"  {name:4s} mean {v['mean']:+.{d}f}  std {v['std']:.{d}f}  "
                  f"min {v['min']:+.{d}f}  max {v['max']:+.{d}f} {unit}")
    for line in verdict(s):
        print(line)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--topic", default="/cube_tf")
    parser.add_argument("--base-frame", default="base")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--expect", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"))
    parser.add_argument("--expect-yaw", type=float, default=None, help="expected cube yaw, deg (folded to +-45)")
    parser.add_argument("--offset", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("DX", "DY", "DZ"),
                        help="add this to every pose like the node's object_position_offset_m (to verify a correction)")
    parser.add_argument("--report", action="store_true", help="only print the decision over today's summary.csv")
    parser.add_argument("--label", default="check")
    parser.add_argument("--out", type=Path, default=None,
                        help="folder for the csv files (default data/cube_pose_check/<day>)")
    args = parser.parse_args()
    out_dir = args.out or (_default_out_dir() / datetime.now().strftime("%Y%m%d"))
    summary_path = out_dir / "summary.csv"
    if args.report:
        if not summary_path.exists():
            print(f"no {summary_path}")
            return
        with summary_path.open() as f:
            lines, offset = report(list(csv.DictReader(f)))
        print("\n".join(lines))
        offset_path = out_dir.parent / OFFSET_FILE
        if offset is None:
            offset_path.unlink(missing_ok=True)
            print(f"removed {offset_path} (no offset to use)")
        else:
            offset_path.write_text(format_offset(offset) + "\n")
            print(f"wrote {format_offset(offset)} to {offset_path}")
        return

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.time import Time as RosTime
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("cube_pose_check")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    rows: list[dict] = []
    frames: dict[str, str] = {}
    skipped = {"tf": 0}

    def on_pose(msg: PoseStamped) -> None:
        p, o = msg.pose.position, msg.pose.orientation
        position = np.array([p.x, p.y, p.z], dtype=np.float64)
        quat = np.array([o.x, o.y, o.z, o.w], dtype=np.float64)
        if not np.all(np.isfinite(position)) or np.linalg.norm(quat) < 1e-6:
            return
        quat = quat / np.linalg.norm(quat)
        frame = msg.header.frame_id or args.base_frame
        if frame != args.base_frame:
            try:
                tr = tf_buffer.lookup_transform(args.base_frame, frame, RosTime()).transform
            except TransformException:
                skipped["tf"] += 1
                return
            trans = [tr.translation.x, tr.translation.y, tr.translation.z]
            rot = [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w]
            if frame not in frames:
                frames[frame] = (f"  TF {args.base_frame} <- {frame}: xyz {np.round(trans, 4).tolist()}, "
                                 f"quat xyzw {np.round(rot, 4).tolist()}")
            position, quat = transform_pose(trans, rot, position, quat)
        elif frame not in frames:
            frames[frame] = f"  pose already in {frame}"
        position = position + np.asarray(args.offset, dtype=np.float64)
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        rows.append({"recv_ns": time.time_ns(), "stamp_ns": stamp_ns,
                     "frame_id": frame, "x": position[0], "y": position[1], "z": position[2], "qx": quat[0],
                     "qy": quat[1], "qz": quat[2], "qw": quat[3], "tilt_deg": cube_tilt_deg(quat),
                     "yaw_deg": math.degrees(float(yaw_from_quat(canonical_cube_quat(quat))))})

    node.create_subscription(PoseStamped, args.topic, on_pose, 10)
    print(f"listening to {args.topic} for {args.seconds:.0f} s (cube must stay still) ...", flush=True)
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{args.label}_{datetime.now().strftime('%H%M%S')}.csv"
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    if skipped["tf"]:
        print(f"  {skipped['tf']} poses skipped: no TF {args.base_frame} <- pose frame")
    s = summarize(rows, args.expect, args.seconds, args.expect_yaw)
    _print(s, args.label, "\n".join(frames.values()))
    new = not summary_path.exists()
    with summary_path.open("a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        if new:
            writer.writeheader()
        writer.writerow(summary_row(s, args.label, args.expect, args.expect_yaw, args.offset))
    print(f"saved {path} (+ a line in {summary_path.name})")


if __name__ == "__main__":
    main()
