#!/usr/bin/env python3
"""Replay a recorded run through the stance controller with changed gains (Member 5).

Gazebo has no real sensor noise, so it cannot show stance chatter. This runs the logged
sensor data of a real run (record_run.sh output) through the C++ StanceController
(stance_replay binary) with the run's own stance parameters plus your changes, and prints
how much the stance motor torque jumps from one cycle to the next.

  rosrun go1_ctrl stance_replay.py ~/go1_runs/<run>                      # validate
  rosrun go1_ctrl stance_replay.py ~/go1_runs/<run> vel_filter_tau=0.02 kd_vel_xy=80

The first line ("as logged") is the robot's actual command. "replay" with no changes should
match it closely, which shows the replay is faithful. Open loop: the robot would have moved
differently with other gains, so treat the numbers as a comparison, not a prediction.
"""
import argparse
import os
import subprocess
import sys
import tempfile

import numpy as np
import yaml

LEGS = ["FR", "FL", "RR", "RL"]
JOINTS = ["hip", "thigh", "calf"]


def find_binary():
    try:
        out = subprocess.run(["catkin_find", "go1_ctrl", "stance_replay"], capture_output=True,
                             text=True).stdout.split()
        if out:
            return out[0]
    except OSError:
        pass
    p = os.path.expanduser("~/unitree_ws/devel/lib/go1_ctrl/stance_replay")
    if os.path.exists(p):
        return p
    sys.exit("stance_replay binary not found, run catkin_make first")


def load_csv(path):
    with open(path) as f:
        header = f.readline().strip().split(",")
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    return {n: data[:, i] for i, n in enumerate(header)}


def param_args(stance):
    args = []
    for k, v in stance.items():
        if isinstance(v, bool):
            args.append(f"{k}={'true' if v else 'false'}")
        elif isinstance(v, (list, tuple)):
            args.append(f"{k}=" + ",".join(str(float(x)) for x in v))
        elif isinstance(v, (int, float)):
            args.append(f"{k}={float(v)}")
    return args


def stance_jump(t, tau, kd, dq, sched, valid):
    """p95 of the per-cycle change of the motor torque tau + kd (0 - dq) on stance legs."""
    worst = 0.0
    per_leg = {}
    for leg in LEGS:
        k = sched[leg] & valid
        kk = k[1:] & k[:-1]
        if kk.sum() < 10:
            continue
        leg_worst = 0.0
        for j in JOINTS:
            x = f"{leg}_{j}"
            tot = tau[x] - kd[x] * dq[x]
            leg_worst = max(leg_worst, np.percentile(np.abs(np.diff(tot))[kk], 95))
        per_leg[leg] = leg_worst
        worst = max(worst, leg_worst)
    return worst, per_leg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("changes", nargs="*", help="stance parameter changes, name=value or name=v1,v2,v3")
    args = ap.parse_args()

    run = os.path.expanduser(args.run_dir)
    with open(os.path.join(run, "params.yaml")) as f:
        params = yaml.safe_load(f)
    stance = params.get("stance", {}) or {}
    log = load_csv(os.path.join(run, "data.csv"))

    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "replay.csv")
        cmd = [find_binary(), os.path.join(run, "data.csv"), out] + param_args(stance) + args.changes
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit(r.stderr)
        rep = load_csv(out)

    g = log["mode"] == 2
    t = log["t"][g]
    # Rows where the robot sent the same angles again (frozen data) say nothing about noise.
    q = np.c_[[log[f"q_{l}_calf"][g] for l in LEGS]].T
    valid = np.r_[True, ~np.all(np.diff(q, axis=0) == 0, axis=1)]
    sched = {l: log[f"contact_sched_{l}"][g] > 0.5 for l in LEGS}
    dq = {f"{l}_{j}": log[f"dq_{l}_{j}"][g] for l in LEGS for j in JOINTS}
    # The robot's command: only where the blender used pure torque control (kp = 0).
    pure = {l: np.all([log[f"cmd_kp_{l}_{j}"][g] == 0 for j in JOINTS], axis=0) for l in LEGS}

    log_tau = {f"{l}_{j}": log[f"cmd_tau_{l}_{j}"][g] for l in LEGS for j in JOINTS}
    log_kd = {f"{l}_{j}": log[f"cmd_kd_{l}_{j}"][g] for l in LEGS for j in JOINTS}
    rep_tau = {f"{l}_{j}": rep[f"tau_{l}_{j}"] for l in LEGS for j in JOINTS}
    rep_kd = {f"{l}_{j}": rep[f"kd_{l}_{j}"] for l in LEGS for j in JOINTS}
    if len(rep["t"]) != len(t):
        sys.exit(f"row count mismatch: {len(rep['t'])} replayed, {len(t)} logged")

    # Fidelity: replay vs logged torque where the leg was under pure torque control.
    err = []
    for l in LEGS:
        for j in JOINTS:
            x = f"{l}_{j}"
            err.append(np.abs(rep_tau[x] - log_tau[x])[pure[l] & sched[l]])
    err = np.concatenate(err)

    pure_sched = {l: sched[l] & pure[l] for l in LEGS}
    j_log, pl_log = stance_jump(t, log_tau, log_kd, dq, pure_sched, valid)
    j_rep, pl_rep = stance_jump(t, rep_tau, rep_kd, dq, pure_sched, valid)

    print(f"run: {os.path.basename(run.rstrip('/'))}, {t[-1] - t[0]:.1f} s of GAIT")
    print(f"changes: {' '.join(args.changes) if args.changes else '(none)'}")
    if err.size:
        print(f"replay vs logged torque (pure torque stance rows): median {np.median(err):.3f}, "
              f"p95 {np.percentile(err, 95):.3f} Nm")
    fmt = lambda pl: " ".join(f"{k} {v:5.2f}" for k, v in pl.items())
    print(f"stance torque jump p95, as logged: {j_log:5.2f} Nm   ({fmt(pl_log)})")
    print(f"stance torque jump p95, replay   : {j_rep:5.2f} Nm   ({fmt(pl_rep)})")
    ye = rep["yaw_error"]
    if np.any(ye != 0):
        print(f"heading-hold error: max {np.degrees(np.abs(ye)).max():.1f} deg")


if __name__ == "__main__":
    main()
