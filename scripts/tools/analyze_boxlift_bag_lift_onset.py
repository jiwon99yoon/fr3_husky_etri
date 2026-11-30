"""Step 1 of the torque-adaptation idea: is the box mass visible in the arms' external wrench at lift onset, and is slip visible?

Reads the 11-05 real box-lift bags (rosbag2 sqlite3, standard msgs only: joint_states 1 kHz, external wrench 1 kHz per arm,
box_tf 30 Hz, policy command 20 Hz). For each bag:
  - t_cmd   : first policy command
  - squeeze : first time |Fy_L| + |Fy_R| (base frame) exceeds SQUEEZE_N above the pre-command baseline
  - t_lift  : first time box z rises LIFT_M above its pre-command mean
  - dFz     : (Fz_L + Fz_R) - baseline, i.e. the vertical load the two arms carry (negative = pulled down); compare with -m g
  - slip    : TCP z rise minus box z rise between t_lift - 0.1 s and t_lift + SLIP_WIN (plate climbs the face when > 0)
  - tilt    : box roll/pitch angle from the quaternion
Writes a summary CSV and a figure grid (dFz, box z, TCP z around t_lift).

    source /opt/ros/jazzy/setup.bash && python3 scripts/tools/analyze_boxlift_bag_lift_onset.py --bags <dir with bag_*.tar.zst> --out <dir>
"""
import argparse
import csv
import glob
import math
import os
import shutil
import sqlite3
import subprocess
import sys

import numpy as np

sys.path.insert(0, "/home/dyros/etri_ws/src/fr3_husky_etri/fr3_husky_nn_policy/fr3_husky_nn_policy")
from fr3_kinematics import fr3_link7_in_link0  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from geometry_msgs.msg import PoseStamped, WrenchStamped  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from fr3_husky_msgs.msg import PolicyJointCommand  # noqa: E402

G = 9.81
BOX_MASS = 0.53  # kg, real box 501~561 g
TCP = np.array([0.0, 0.0, 0.132])
ROOT_Z = 0.405
SQUEEZE_N = 4.0
LIFT_M = 0.01
SLIP_WIN = 0.5


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


MOUNT = {"left": rz(math.pi / 6), "right": rz(-math.pi / 6)}
MOUNT["left"][:3, 3] = (0.0, 0.215, ROOT_Z)
MOUNT["right"][:3, 3] = (0.0, -0.215, ROOT_Z)


def tcp_z(side, q):
    T = MOUNT[side] @ fr3_link7_in_link0(q)
    return (T[:3, 3] + T[:3, :3] @ TCP)[2]


def read_topic(con, name, T):
    tid = {r[1]: r[0] for r in con.execute("select id,name from topics")}[name]
    rows = con.execute("select timestamp,data from messages where topic_id=? order by timestamp", (tid,)).fetchall()
    return [(t * 1e-9, deserialize_message(d, T)) for t, d in rows]


def quat_tilt_deg(q):  # x, y, z, w -> angle between body z and world z
    x, y, z, w = q
    zz = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def analyze(db, name):
    con = sqlite3.connect(db)
    js = read_topic(con, "/dual_fr3/joint_states", JointState)
    wl = read_topic(con, "/left_franka_robot_state_broadcaster/external_wrench_in_base_frame", WrenchStamped)
    wr = read_topic(con, "/right_franka_robot_state_broadcaster/external_wrench_in_base_frame", WrenchStamped)
    box = read_topic(con, "/box_tf", PoseStamped)
    cmd = read_topic(con, "/policy_joint_command", PolicyJointCommand)
    con.close()
    if not cmd or len(box) < 10:
        return None, None
    t0 = cmd[0][0]
    names = js[0][1].name
    idx = {s: [names.index(f"{s}_fr3_joint{i}") for i in range(1, 8)] for s in ("left", "right")}
    tj = np.array([t for t, _ in js]) - t0
    q = {s: np.array([[m.position[i] for i in idx[s]] for _, m in js]) for s in idx}
    tau = {s: np.array([[m.effort[i] for i in idx[s]] for _, m in js]) for s in idx}
    tw = np.array([t for t, _ in wl]) - t0
    f = {}
    for s, w in (("left", wl), ("right", wr)):
        f[s] = np.array([[m.wrench.force.x, m.wrench.force.y, m.wrench.force.z] for _, m in w])
    nw = min(len(f["left"]), len(f["right"]), len(tw))
    tw, fL, fR = tw[:nw], f["left"][:nw], f["right"][:nw]
    tb = np.array([t for t, _ in box]) - t0
    bz = np.array([m.pose.position.z for _, m in box])
    tilt = np.array([quat_tilt_deg((m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w)) for _, m in box])

    pre = tw < 0
    if pre.sum() < 100:
        pre = tw < tw[0] + 0.5
    fz0 = fL[pre, 2].mean() + fR[pre, 2].mean()
    fy0 = np.abs(fL[pre, 1]).mean() + np.abs(fR[pre, 1]).mean()
    dfz = fL[:, 2] + fR[:, 2] - fz0
    sq = np.abs(fL[:, 1]) + np.abs(fR[:, 1]) - fy0
    bz0 = bz[tb < 0].mean() if (tb < 0).sum() > 3 else bz[:5].mean()
    lift_i = np.argmax(bz - bz0 > LIFT_M) if (bz - bz0 > LIFT_M).any() else None
    sq_i = np.argmax((sq > SQUEEZE_N) & (tw > 0)) if ((sq > SQUEEZE_N) & (tw > 0)).any() else None
    t_sq = tw[sq_i] if sq_i is not None else float("nan")
    t_lift = tb[lift_i] if lift_i is not None else float("nan")

    def tcpz_at(t):
        j = np.searchsorted(tj, t)
        j = min(max(j, 0), len(tj) - 1)
        return {s: tcp_z(s, q[s][j]) for s in q}

    def box_at(t):
        j = min(max(np.searchsorted(tb, t), 0), len(tb) - 1)
        return bz[j]

    res = {"bag": name, "t_cmd_s": round(t0, 3), "t_squeeze": t_sq, "t_lift": t_lift, "rows_cmd": len(cmd)}
    if lift_i is not None:
        for lab, dt in (("dFz_lift+0.3", 0.3), ("dFz_lift+0.6", 0.6), ("dFz_lift+1.0", 1.0)):
            k = (tw > t_lift + dt - 0.05) & (tw < t_lift + dt + 0.05)
            res[lab] = float(dfz[k].mean()) if k.any() else float("nan")
        k = (tw > t_sq - 0.05) & (tw < t_sq + 0.05) if sq_i is not None else np.zeros_like(tw, bool)
        res["dFz_at_squeeze"] = float(dfz[k].mean()) if k.any() else float("nan")
        res["box_rise_max_m"] = float((bz - bz0).max())
        a, b = t_lift - 0.1, t_lift + SLIP_WIN
        za, zb = tcpz_at(a), tcpz_at(b)
        res["tcp_rise_L"] = zb["left"] - za["left"]
        res["tcp_rise_R"] = zb["right"] - za["right"]
        res["box_rise"] = box_at(b) - box_at(a)
        res["slip_L"] = res["tcp_rise_L"] - res["box_rise"]
        res["slip_R"] = res["tcp_rise_R"] - res["box_rise"]
        res["tilt_max_deg"] = float(tilt[tb > t_lift].max()) if (tb > t_lift).any() else float("nan")
        res["tilt_pre_deg"] = float(tilt[tb < t_lift].mean())
        # squeeze torque: joint1 effort change from pre-command baseline at t_lift
        for s in ("left", "right"):
            j = min(np.searchsorted(tj, t_lift), len(tj) - 1)
            res[f"dtau1_{s}"] = float(tau[s][j, 0] - tau[s][tj < 0, 0].mean()) if (tj < 0).any() else float("nan")
    res["expected_mg_N"] = -BOX_MASS * G
    series = {"tw": tw, "dfz": dfz, "sq": sq, "tb": tb, "bz": bz - bz0, "tilt": tilt, "t_lift": t_lift, "t_sq": t_sq,
              "tj": tj, "tcpL": None, "tcpR": None}
    if lift_i is not None:
        sel = (tj > t_lift - 1.0) & (tj < t_lift + 2.0)
        sub = np.where(sel)[0][::20]
        series["tj"] = tj[sub]
        series["tcpL"] = np.array([tcp_z("left", q["left"][j]) for j in sub])
        series["tcpR"] = np.array([tcp_z("right", q["right"][j]) for j in sub])
    return res, series


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bags", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    tmp = os.path.join(args.out, "_extract")
    results, allseries = [], []
    for tz in sorted(glob.glob(os.path.join(args.bags, "bag_*.tar.zst"))):
        name = os.path.basename(tz).replace(".tar.zst", "")
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(tmp)
        subprocess.run(["tar", "-I", "zstd", "-xf", tz, "-C", tmp], check=True)
        dbs = glob.glob(os.path.join(tmp, "**", "*.db3"), recursive=True)
        if not dbs:
            print(name, "no db3")
            continue
        res, series = analyze(dbs[0], name)
        if res is None:
            print(name, "no policy command / box data")
            continue
        results.append(res)
        allseries.append(series)
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items()})
    shutil.rmtree(tmp, ignore_errors=True)
    keys = sorted({k for r in results for k in r}, key=lambda k: (k != "bag", k))
    with open(os.path.join(args.out, "step1_summary.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(results)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    n = len(allseries)
    cols = 3
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(5.2 * cols, 3.2 * rows), squeeze=False)
    for ax, s, r in zip(axes.flat, allseries, results):
        if not np.isfinite(s["t_lift"]):
            ax.set_title(f"{r['bag'][4:]} (no lift)")
            ax.plot(s["tw"], s["dfz"], lw=0.8, color="tab:blue")
            continue
        tl = s["t_lift"]
        k = (s["tw"] > tl - 1.0) & (s["tw"] < tl + 2.0)
        ax.plot(s["tw"][k] - tl, s["dfz"][k], lw=0.8, color="tab:blue", label="dFz L+R [N]")
        ax.axhline(-BOX_MASS * G, color="tab:blue", ls="--", lw=0.8)
        ax.set_ylim(-12, 6)
        ax2 = ax.twinx()
        kb = (s["tb"] > tl - 1.0) & (s["tb"] < tl + 2.0)
        ax2.plot(s["tb"][kb] - tl, 100 * s["bz"][kb], color="tab:red", lw=1.2, label="box z [cm]")
        if s["tcpL"] is not None:
            ax2.plot(s["tj"] - tl, 100 * (s["tcpL"] - s["tcpL"][0]), color="tab:green", lw=1.0, label="TCP L z [cm]")
            ax2.plot(s["tj"] - tl, 100 * (s["tcpR"] - s["tcpR"][0]), color="tab:olive", lw=1.0, label="TCP R z [cm]")
        ax2.set_ylim(-2, 20)
        ax.set_title(f"{r['bag'][4:]}  slip L/R {100*r['slip_L']:.1f}/{100*r['slip_R']:.1f} cm  tilt {r['tilt_max_deg']:.0f} deg", fontsize=9)
        ax.set_xlabel("t - t_lift [s]")
        if ax is axes.flat[0]:
            ax.legend(loc="lower left", fontsize=7)
            ax2.legend(loc="upper left", fontsize=7)
    for ax in axes.flat[n:]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "step1_lift_onset.png"), dpi=110)
    print("wrote", os.path.join(args.out, "step1_summary.csv"), "and step1_lift_onset.png")


if __name__ == "__main__":
    main()
