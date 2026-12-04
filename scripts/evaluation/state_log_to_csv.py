#!/usr/bin/env python3
"""Convert a go1_ctrl/state_log recording to CSV and (optionally) plots.

Record (sim or real robot), start BEFORE pressing any key:
    rosbag record -O run.bag /go1_ctrl/state_log /go1_ctrl/state_log_fields /go1_ctrl/mode

Convert:
    python3 state_log_to_csv.py run.bag            -> run.csv
    python3 state_log_to_csv.py run.bag --plot     -> run.csv + run_plots/*.png
    python3 state_log_to_csv.py run.bag --plot --t0 40 --t1 60   (time window [s])

Field names come from /go1_ctrl/state_log_fields in the bag (see include/go1_ctrl/state_log.h).
Leg order FR, FL, RR, RL; joint order hip, thigh, calf.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np
import rosbag

LEGS = ["FR", "FL", "RR", "RL"]
JOINTS = ["hip", "thigh", "calf"]
MODES = {0: "PASSIVE", 1: "STAND", 2: "GAIT"}


def read_bag(path):
    fields = None
    rows = []
    with rosbag.Bag(path) as bag:
        for topic, msg, _ in bag.read_messages(
            topics=["/go1_ctrl/state_log_fields", "/go1_ctrl/state_log"]
        ):
            if topic.endswith("state_log_fields"):
                fields = msg.data.split(",")
            else:
                rows.append(msg.data)
    if fields is None:
        sys.exit("No /go1_ctrl/state_log_fields in the bag: record it together with state_log.")
    if not rows:
        sys.exit("No /go1_ctrl/state_log messages in the bag.")
    rows = [r for r in rows if len(r) == len(fields)]
    return fields, np.array(rows)


def roll_pitch(w, x, y, z):
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    return np.degrees(roll), np.degrees(pitch)


def plot(fields, data, out_dir):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    col = {name: i for i, name in enumerate(fields)}
    c = lambda name: data[:, col[name]]  # noqa: E731
    t = c("t")
    out_dir.mkdir(parents=True, exist_ok=True)

    def mode_shading(ax):
        mode = c("mode")
        colors = {1: "#e8f0fe", 2: "#e6f4ea"}
        start = 0
        for i in range(1, len(t) + 1):
            if i == len(t) or mode[i] != mode[start]:
                if int(mode[start]) in colors:
                    ax.axvspan(t[start], t[i - 1], color=colors[int(mode[start])], lw=0)
                start = i
        trips = t[c("io_status") < 0]
        if len(trips):
            ax.axvline(trips[0], color="red", ls="--", lw=1, label="first PowerProtect trip")

    # 1. overview: attitude, foot force, power
    roll, pitch = roll_pitch(c("quat_w"), c("quat_x"), c("quat_y"), c("quat_z"))
    power = np.zeros(len(t))
    for leg in LEGS:
        for j in JOINTS:
            power += np.abs(c(f"tau_est_{leg}_{j}") * c(f"dq_{leg}_{j}"))
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 10))
    for a in ax:
        mode_shading(a)
    ax[0].plot(t, roll, label="roll")
    ax[0].plot(t, pitch, label="pitch")
    ax[0].set_ylabel("deg")
    ax[0].set_title("Attitude (blue = STAND, green = GAIT)")
    for leg in LEGS:
        ax[1].plot(t, c(f"foot_force_{leg}"), label=leg)
    ax[1].set_ylabel("foot force")
    ax[1].set_title("Foot force (raw x foot_force_scale on the real robot)")
    ax[2].plot(t, power, color="k")
    ax[2].set_ylabel("W")
    ax[2].set_title("Total mechanical power sum |tau_est * dq|")
    ax[3].plot(t, c("io_status"), color="r")
    ax[3].set_ylabel("io_status")
    ax[3].set_title("PowerProtect result (< 0 = tripped)")
    ax[3].set_xlabel("t [s]")
    for a in ax[:2]:
        a.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(str(out_dir / "overview.png"), dpi=120)  # str(): matplotlib 2.1 (Ubuntu 18.04)
    plt.close(fig)

    # 2-4. per joint: angle, torque, power (one figure each, 4 legs x 3 joints)
    def joint_grid(name, title, series):
        fig, ax = plt.subplots(4, 3, sharex=True, figsize=(13, 10))
        for li, leg in enumerate(LEGS):
            for ji, j in enumerate(JOINTS):
                a = ax[li, ji]
                mode_shading(a)
                for label, fn in series:
                    a.plot(t, fn(leg, j), label=label, lw=0.8)
                a.set_title(f"{leg} {j}", fontsize=9)
        ax[0, 0].legend(fontsize=7)
        for a in ax[-1]:
            a.set_xlabel("t [s]")
        fig.suptitle(title)
        fig.tight_layout()
        fig.savefig(str(out_dir / f"{name}.png"), dpi=120)
        plt.close(fig)

    joint_grid(
        "joint_angles",
        "Joint angle [rad]: measured vs commanded (command matters only where cmd_kp > 0)",
        [("q", lambda l, j: c(f"q_{l}_{j}")), ("cmd_q", lambda l, j: c(f"cmd_q_{l}_{j}"))],
    )
    joint_grid(
        "joint_torques",
        "Joint torque [Nm]: feed-forward command vs motor estimate",
        [("cmd_tau", lambda l, j: c(f"cmd_tau_{l}_{j}")), ("tau_est", lambda l, j: c(f"tau_est_{l}_{j}"))],
    )
    joint_grid(
        "joint_power",
        "Joint power |tau_est * dq| [W]",
        [("power", lambda l, j: np.abs(c(f"tau_est_{l}_{j}") * c(f"dq_{l}_{j}")))],
    )

    # 5. stance forces (Member 5), GAIT only. The stance controller computes a force for every
    # leg, but the blender uses it only in stance, so swing-phase values are hidden.
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    for li, leg in enumerate(LEGS):
        mode_shading(ax[li])
        in_stance = c(f"contact_sched_{leg}") > 0.5
        for axis in "xyz":
            ax[li].plot(t, np.where(in_stance, c(f"stance_F_{leg}_{axis}"), np.nan), label=axis, lw=0.8)
        ax[li].plot(t, 20 * c(f"contact_det_{leg}"), "k:", lw=0.8, label="detected contact x20")
        ax[li].set_title(f"{leg}: stance foot force command [N] (force on the ground)", fontsize=9)
    ax[0].legend(fontsize=7, loc="upper right")
    ax[-1].set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig(str(out_dir / "stance_forces.png"), dpi=120)
    plt.close(fig)


def summary(fields, data):
    col = {name: i for i, name in enumerate(fields)}
    t = data[:, col["t"]]
    mode = data[:, col["mode"]].astype(int)
    print(f"{len(t)} samples, t = {t[0]:.2f} .. {t[-1]:.2f} s "
          f"({len(t) / max(t[-1] - t[0], 1e-9):.0f} Hz)")
    changes = np.flatnonzero(np.diff(mode)) + 1
    for i in [0, *changes]:
        print(f"  t = {t[i]:7.2f} s  -> {MODES.get(mode[i], mode[i])}")
    trips = np.flatnonzero(data[:, col["io_status"]] < 0)
    if len(trips):
        i = trips[0]
        print(f"First PowerProtect trip at t = {t[i]:.3f} s ({MODES.get(mode[i], mode[i])}); "
              f"{len(trips)} tripped cycles")
        worst = []
        for leg in LEGS:
            for j in JOINTS:
                p = abs(data[i, col[f"tau_est_{leg}_{j}"]] * data[i, col[f"dq_{leg}_{j}"]])
                worst.append((p, f"{leg} {j}", data[i, col[f"cmd_tau_{leg}_{j}"]],
                              data[i, col[f"dq_{leg}_{j}"]]))
        worst.sort(reverse=True)
        print("  joints with the highest power at that moment:")
        for p, name, tau, dq in worst[:4]:
            print(f"    {name:9s} power {p:6.1f} W  cmd_tau {tau:6.2f} Nm  dq {dq:6.2f} rad/s")
    else:
        print("No PowerProtect trip recorded.")
    gait_report(fields, data)


GAITS = {0: "walk", 1: "trot", 2: "canter", 3: "gallop"}


def gait_report(fields, data):
    """Per GAIT segment: time upright, tilt, how it ended, and contact detection quality."""
    col = {name: i for i, name in enumerate(fields)}
    c = lambda name: data[:, col[name]]  # noqa: E731
    t, mode = c("t"), c("mode").astype(int)
    roll, pitch = roll_pitch(c("quat_w"), c("quat_x"), c("quat_y"), c("quat_z"))
    in_gait = mode == 2
    starts = np.flatnonzero(in_gait & ~np.r_[False, in_gait[:-1]])
    for s in starts:
        e = s
        while e + 1 < len(t) and in_gait[e + 1]:
            e += 1
        seg = slice(s, e + 1)
        names = sorted({GAITS.get(int(g), "?") for g in c("gait")[seg]})
        ended = "recording ended"
        if e + 1 < len(t):
            nxt = mode[e + 1]
            tilt = max(abs(roll[e]), abs(pitch[e]))
            ended = ("FELL (tilt %.0f deg)" % tilt if nxt == 0 and tilt > 30
                     else "-> " + MODES.get(nxt, str(nxt)))
        print(f"\nGAIT {'/'.join(names)}: t = {t[s]:.2f} .. {t[e]:.2f} s ({t[e] - t[s]:.1f} s), {ended}")
        print(f"  max |roll| {np.abs(roll[seg]).max():5.1f} deg, max |pitch| {np.abs(pitch[seg]).max():5.1f} deg, "
              f"commanded speed up to {np.hypot(c('cmd_vel_x')[seg], c('cmd_vel_y')[seg]).max():.2f} m/s")
        if "contact_sched_FR" not in col:
            continue
        print("  contact detection vs schedule (scheduled stance / swing):")
        for leg in LEGS:
            sch = c(f"contact_sched_{leg}")[seg] > 0.5
            det = c(f"contact_det_{leg}")[seg] > 0.5
            tt = t[seg]
            st_ok = (det & sch).sum() / max(sch.sum(), 1)
            sw_false = (det & ~sch).sum() / max((~sch).sum(), 1)
            # touchdown delay: scheduled stance start -> first detected contact
            delays = []
            for i in np.flatnonzero(sch & ~np.r_[True, sch[:-1]]):
                j = i
                while j < len(sch) and sch[j] and not det[j]:
                    j += 1
                if j < len(sch) and sch[j]:
                    delays.append(tt[j] - tt[i])
            d = f"{1000 * np.median(delays):4.0f} ms" if delays else "   - "
            print(f"    {leg}: detected in {100 * st_ok:5.1f} % of stance, falsely in {100 * sw_false:5.1f} % of swing,"
                  f" touchdown delay {d}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--plot", action="store_true", help="also write PNG plots next to the CSV")
    ap.add_argument("--t0", type=float, default=-math.inf, help="start of the time window [s]")
    ap.add_argument("--t1", type=float, default=math.inf, help="end of the time window [s]")
    ap.add_argument("--out-dir", help="write data.csv and plots/ into this folder "
                    "(default: <bag>.csv and <bag>_plots/ next to the bag)")
    args = ap.parse_args()

    bag = Path(args.bag)
    fields, data = read_bag(str(bag))
    t = data[:, fields.index("t")]
    data = data[(t >= args.t0) & (t <= args.t1)]
    if len(data) == 0:
        sys.exit("No samples in the requested time window.")

    if args.out_dir:
        out_dir = Path(args.out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        out_csv = out_dir / "data.csv"
        plot_dir = out_dir / "plots"
    else:
        out_csv = bag.with_suffix(".csv")
        plot_dir = bag.with_name(bag.stem + "_plots")
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(fields)
        w.writerows(data.tolist())
    print(f"Wrote {out_csv} ({len(data)} rows, {len(fields)} columns)")

    summary(fields, data)
    if args.plot:
        plot(fields, data, plot_dir)
        print(f"Wrote plots to {plot_dir}/")


if __name__ == "__main__":
    main()
