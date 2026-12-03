#!/usr/bin/env python3
"""Calibrate the Go1 foot force sensors from two recorded runs (record_run.sh folders).

    force [N] = scale * (raw - offset)          per foot, FR FL RR RL

Procedure (real robot, config/foot_force.yaml UNCALIBRATED or already calibrated: both work,
the script undoes whatever calibration was active from the run's params.yaml):

 1. RIG run (offsets): robot hanging, feet free in the air.
        roslaunch go1_ctrl real.launch power_protect:=1 hang:=true
        rosrun go1_ctrl record_run.sh calib_rig "feet in the air"
    Press 2 (stand) and wait ~5 s, then press 1 and Ctrl+C. Nothing may touch the feet.

 2. GROUND run (scales): robot standing on a flat floor.
        roslaunch go1_ctrl real.launch power_protect:=<level that stands> hang:=false
        rosrun go1_ctrl record_run.sh calib_ground "standing, rocked by hand"
    Press 2, wait until the stand has finished (~3 s), then for ~20 s gently and SLOWLY push
    the body left/right and front/back (a few cm) so every foot sees a range of loads.
    Press 1 with the robot supported, Ctrl+C.

 3. Compute and write config/foot_force.yaml:
        python3 calibrate_foot_force.py --rig ~/go1_runs/<rig run> --ground ~/go1_runs/<ground run> --write

Reference force: the ground force estimated from the measured joint torques
(torque_grf in the state log, F = (J^T)^-1 tau). In Gazebo it matched the true contact force
within ~5 % while standing; while walking it is not reliable, so only quasi-static STAND
samples are used. The magnitude |F| is used because the controller thresholds (contact 15 N,
support 10 N) were tuned on the Gazebo sensor, which reports |F|.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import yaml

LEGS = ["FR", "FL", "RR", "RL"]
MG = 13.1 * 9.81
STAND, PASSIVE = 1, 0


def load_run(run_dir):
    run_dir = Path(run_dir).expanduser()
    with open(run_dir / "data.csv") as f:
        r = csv.reader(f)
        header = next(r)
        data = np.array([[float(v) for v in row] for row in r])
    col = {n: i for i, n in enumerate(header)}
    if "torque_grf_FR_z" not in col:
        sys.exit(f"{run_dir}: recorded with an older logger (no torque_grf columns). Re-record.")

    # Undo the calibration that was active during the run -> raw sensor values.
    offset, scale = np.zeros(4), np.ones(4)
    p = run_dir / "params.yaml"
    if p.exists():
        params = yaml.safe_load(open(p)) or {}
        for key, arr in (("foot_force_offset", offset), ("foot_force_scale", scale)):
            v = params.get(key)
            if isinstance(v, (int, float)):
                arr[:] = v
            elif isinstance(v, list) and len(v) == 4:
                arr[:] = v
    else:
        print(f"note: {run_dir} has no params.yaml, assuming the run was uncalibrated")
    raw = np.stack([data[:, col[f"foot_force_{l}"]] / scale[i] + offset[i] for i, l in enumerate(LEGS)], 1)
    est = np.stack([np.linalg.norm(data[:, [col[f"torque_grf_{l}_{a}"] for a in "xyz"]], axis=1) for l in LEGS], 1)
    est_z = np.stack([data[:, col[f"torque_grf_{l}_z"]] for l in LEGS], 1)
    dq = np.abs(data[:, [i for n, i in col.items() if n.startswith("dq_")]]).sum(1)
    return dict(t=data[:, col["t"]], mode=data[:, col["mode"]].astype(int), raw=raw, est=est,
                est_z=est_z, dq=dq, dir=run_dir)


def settled_stand(run, settle=2.5, max_dq=1.0):
    """STAND samples after the 2 s stand interpolation, with the joints nearly still."""
    t, mode = run["t"], run["mode"]
    mask = np.zeros(len(t), bool)
    entries = np.flatnonzero((mode == STAND) & (np.r_[-1, mode[:-1]] != STAND))
    for i in entries:
        mask |= (mode == STAND) & (t >= t[i] + settle)
        # stop at the next mode change
        later = np.flatnonzero((mode != STAND) & (np.arange(len(t)) > i))
        if len(later):
            mask[later[0]:] &= False
    return mask & (run["dq"] < max_dq)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rig", help="run folder with the feet in the air (offsets)")
    ap.add_argument("--ground", required=True, help="run folder standing on the ground (scales)")
    ap.add_argument("--write", action="store_true", help="write config/foot_force.yaml")
    ap.add_argument("--force", action="store_true", help="write even if the checks fail")
    args = ap.parse_args()

    ground = load_run(args.ground)

    # ---- offsets ----
    if args.rig:
        rig = load_run(args.rig)
        m = np.isin(rig["mode"], [PASSIVE, STAND])
        offset = np.median(rig["raw"][m], axis=0)
        spread = np.percentile(rig["raw"][m], 95, axis=0) - np.percentile(rig["raw"][m], 5, axis=0)
        print("Offsets from the rig run (feet in the air), raw units:")
        for i, l in enumerate(LEGS):
            print(f"  {l}: {offset[i]:8.1f}   (5-95 % spread {spread[i]:.1f})")
        if rig["est"][m].max() > 40:
            print("  WARNING: large joint torques on the rig - was a foot touching something?")
    else:
        offset = None
        print("No --rig run: offsets are fitted from the ground run (less reliable).")

    # ---- scales ----
    m = settled_stand(ground)
    if m.sum() < 500:
        sys.exit(f"Only {m.sum()} usable STAND samples in the ground run (need >= 500 = 1 s). "
                 "Stand for longer and push more slowly.")
    raw, est = ground["raw"][m], ground["est"][m]
    print(f"\nGround run: {m.sum()} settled STAND samples ({m.sum() / 500:.1f} s)")
    scale = np.zeros(4)
    fitted_offset = np.zeros(4)
    for i, l in enumerate(LEGS):
        x, y = raw[:, i], est[:, i]
        A = np.c_[x, np.ones_like(x)]
        k, b = np.linalg.lstsq(A, y, rcond=None)[0]        # free line y = k x + b
        fitted_offset[i] = -b / k if abs(k) > 1e-9 else np.nan
        if offset is None:
            scale[i] = k
        else:
            xo = x - offset[i]
            scale[i] = np.sum(xo * y) / np.sum(xo * xo)      # line through the rig offset
        off_i = fitted_offset[i] if offset is None else offset[i]
        resid = y - scale[i] * (x - off_i)
        load_range = np.percentile(y, 95) - np.percentile(y, 5)
        msg = (f"  {l}: scale {scale[i]:.4f} N/unit  load {y.mean():5.1f} N "
               f"(range {load_range:4.1f} N)  fit error {np.sqrt(np.mean(resid ** 2)):4.1f} N RMS"
               f"  offset from ground fit {fitted_offset[i]:7.1f}")
        if load_range < 8:
            msg += "  <- little load variation: rock the robot more"
        print(msg)
    if offset is None:
        offset = fitted_offset

    cal = (raw - offset) * scale
    print(f"\nCheck while standing: calibrated sum {cal.sum(1).mean():6.1f} N, "
          f"torque estimate sum |F| {est.sum(1).mean():6.1f} N, vertical {ground['est_z'][m].sum(1).mean():6.1f} N, "
          f"m*g = {MG:.1f} N")
    print("Mean calibrated force per foot:", "  ".join(f"{l} {cal[:, i].mean():5.1f}" for i, l in enumerate(LEGS)))
    ratio = cal.sum(1).mean() / est.sum(1).mean()
    bad = (not np.all(np.isfinite(scale))) or np.any(scale <= 0) or abs(ratio - 1) > 0.15
    if bad:
        print(f"\nCALIBRATION LOOKS WRONG: calibrated total is {ratio:.0%} of the torque estimate "
              "(or a scale is <= 0). Check that the rig run had the feet free and that the ground "
              "run was rocked slowly. Use --force to write it anyway.")

    text = (
        "# Real-robot foot force calibration, per foot (FR, FL, RR, RL), loaded by real.launch.\n"
        "#   force [N] = scale * (raw - offset)\n"
        f"# Computed by calibrate_foot_force.py from\n"
        f"#   rig:    {Path(args.rig).expanduser() if args.rig else '(none, offsets fitted from the ground run)'}\n"
        f"#   ground: {ground['dir']}\n"
        f"foot_force_offset: [{', '.join(f'{v:.2f}' for v in offset)}]\n"
        f"foot_force_scale: [{', '.join(f'{v:.5f}' for v in scale)}]\n"
    )
    print("\n" + text)
    if args.write and bad and not args.force:
        print("(not written: the calibration failed the checks above)")
    elif args.write:
        out = Path(__file__).resolve().parents[2] / "config" / "foot_force.yaml"
        out.write_text(text)
        print(f"Wrote {out}")
    else:
        print("(not written: add --write to save it to config/foot_force.yaml)")


if __name__ == "__main__":
    main()
