#!/usr/bin/env python3
"""Member 6: contact and transition summary of go1_ctrl runs (baseline for the contact work).

Reads data.csv files written by record_run.sh / state_log_to_csv.py and splits each run into
segments of constant (gait, commanded forward speed) while in GAIT, plus the STAND that follows
each gait. Writes one row per segment.

    python3 contact_baseline_summary.py ~/go1_runs/*_baseline_* --out baseline_summary.csv

Per segment:
  duration_s           time spent in the segment
  agree_<leg>          fraction of cycles where detected contact == scheduled contact
  lost_<leg>           fraction of cycles scheduled in stance but detected NOT in contact
                       (foot unloaded mid-stance, or a late touchdown)
  swingc_<leg>         fraction of cycles scheduled in swing but detected IN contact
                       (early touchdown, late liftoff or scuffing)
  late_td_ms_<leg>     mean delay from scheduled touchdown to detected touchdown [ms]
  flips_per_s_<leg>    detected contact changes per second (chatter if far above 2 / period)
  max_roll_deg, max_pitch_deg
  liftoff_jump_nm      median over liftoffs of the largest one-cycle change of the motor torque
                       (tau + kp (q_des - q) + kd (dq_des - dq), any joint of that leg) within
                       30 ms after the scheduled liftoff, averaged over the legs
  touchdown_jump_nm    the same within 30 ms after each detected touchdown
  fell                 1 if the run went to PASSIVE (fall / safety stop) during or right after it

For a "stop" segment (Phase 4 safe stop: still GAIT, feet being planted; needs the
`stopping` log column) and the STAND segment after a gait, only duration, max roll / pitch
and fell are filled.
Uses only the standard library, so it also runs under python2.
"""
from __future__ import division, print_function

import argparse
import csv
import glob
import math
import os
import sys

LEGS = ["FR", "FL", "RR", "RL"]
GAITS = {0: "walk", 1: "trot", 2: "canter", 3: "gallop"}
PASSIVE, STAND, GAIT = 0, 1, 2


def roll_pitch(qw, qx, qy, qz):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    return math.degrees(roll), math.degrees(pitch)


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        try:
            out.append({k: float(v) for k, v in r.items() if v not in ("", None)})
        except ValueError:
            continue
    return out


def held_speed(rows, hold=1.0):
    """Commanded forward speed, held over dips shorter than `hold` seconds.

    The log records the speed AFTER main.cpp's changes: Walk zeroes it while it waits for
    support, many times per second. Taking the maximum over the last `hold` seconds keeps
    the operator's command (speed increases show at once, decreases after `hold`).
    """
    out, window = [], []
    for r in rows:
        t, v = r["t"], round(r.get("cmd_vel_x", 0.0), 2)
        window.append((t, v))
        while window and window[0][0] < t - hold:
            window.pop(0)
        out.append(max(w for _, w in window))
    return out


def segments(rows):
    """Split into (kind, gait, speed, rows) with kind GAIT or STAND-after-gait."""
    segs, cur, key = [], [], None
    last_gait = None
    speeds = held_speed(rows)
    for r, speed in zip(rows, speeds):
        mode = int(r["mode"])
        if mode == GAIT and r.get("stopping", 0.0) > 0.5:
            k = ("stop", int(r["gait"]), None)
            last_gait = int(r["gait"])
        elif mode == GAIT:
            k = ("gait", int(r["gait"]), speed)
            last_gait = int(r["gait"])
        elif mode == STAND and last_gait is not None:
            k = ("stand", last_gait, None)
        else:
            k = None
            if mode == PASSIVE:
                last_gait = None
        if k != key:
            if key is not None and cur:
                segs.append((key, cur))
            cur, key = [], k
        if k is not None:
            cur.append(r)
    if key is not None and cur:
        segs.append((key, cur))
    return segs


JOINTS = ["hip", "thigh", "calf"]


def motor_torque(r, leg):
    out = []
    for j in JOINTS:
        k = "%s_%s" % (leg, j)
        if "cmd_tau_" + k not in r:
            return None
        out.append(r["cmd_tau_" + k] + r["cmd_kp_" + k] * (r["cmd_q_" + k] - r["q_" + k])
                   + r["cmd_kd_" + k] * (r["cmd_dq_" + k] - r["dq_" + k]))
    return out


def median(v):
    v = sorted(v)
    return v[len(v) // 2] if v else None


def transition_jumps(seg, leg, window=0.03):
    """Median largest one-cycle motor torque change after liftoffs and after touchdowns."""
    tau = [motor_torque(r, leg) for r in seg]
    if any(t is None for t in tau):
        return None, None
    step = [0.0] + [max(abs(a - b) for a, b in zip(tau[i], tau[i - 1])) for i in range(1, len(seg))]
    lo, td = [], []
    for i in range(1, len(seg)):
        events = []
        if seg[i - 1]["contact_sched_" + leg] > 0.5 and seg[i]["contact_sched_" + leg] < 0.5:
            events.append(lo)
        if seg[i - 1]["contact_det_" + leg] < 0.5 and seg[i]["contact_det_" + leg] > 0.5:
            events.append(td)
        for ev in events:
            j, m = i, 0.0
            while j < len(seg) and seg[j]["t"] - seg[i]["t"] <= window:
                m = max(m, step[j])
                j += 1
            ev.append(m)
    return median(lo), median(td)


def went_passive_after(rows, seg_rows, window=3.0):
    t_end = seg_rows[-1]["t"]
    for r in rows:
        if t_end <= r["t"] <= t_end + window and int(r["mode"]) == PASSIVE:
            return 1
    return 0


def summarize(run, rows):
    out = []
    for (kind, gait, speed), seg in segments(rows):
        if kind == "gait" and seg[-1]["t"] - seg[0]["t"] < 1.0:  # passing through a speed on the way up
            continue
        dur = seg[-1]["t"] - seg[0]["t"]
        rp = [roll_pitch(r["quat_w"], r["quat_x"], r["quat_y"], r["quat_z"]) for r in seg]
        row = {
            "run": run,
            "segment": kind,
            "gait": GAITS.get(gait, gait),
            "cmd_vx": "" if speed is None else speed,
            "duration_s": round(dur, 2),
            "max_roll_deg": round(max(abs(a) for a, _ in rp), 1),
            "max_pitch_deg": round(max(abs(b) for _, b in rp), 1),
            "fell": went_passive_after(rows, seg),
        }
        if kind == "gait":
            lo_all, td_all = [], []
            for leg in LEGS:
                lo, td = transition_jumps(seg, leg)
                if lo is not None:
                    lo_all.append(lo)
                if td is not None:
                    td_all.append(td)
            row["liftoff_jump_nm"] = round(sum(lo_all) / len(lo_all), 1) if lo_all else ""
            row["touchdown_jump_nm"] = round(sum(td_all) / len(td_all), 1) if td_all else ""
            for leg in LEGS:
                sched = [int(r["contact_sched_" + leg]) for r in seg]
                det = [int(r["contact_det_" + leg]) for r in seg]
                t = [r["t"] for r in seg]
                row["agree_" + leg] = round(sum(a == b for a, b in zip(sched, det)) / len(seg), 3)
                row["lost_" + leg] = round(sum(a and not b for a, b in zip(sched, det)) / len(seg), 3)
                row["swingc_" + leg] = round(sum(b and not a for a, b in zip(sched, det)) / len(seg), 3)
                flips = sum(1 for i in range(1, len(det)) if det[i] != det[i - 1])
                row["flips_per_s_" + leg] = round(flips / dur, 2) if dur > 0 else ""
                # delay from each scheduled touchdown to the next detected touchdown (<= 0.3 s)
                delays, i = [], 1
                while i < len(seg):
                    if sched[i] and not sched[i - 1]:
                        j = i
                        while j < len(seg) and not det[j] and t[j] - t[i] <= 0.3:
                            j += 1
                        if j < len(seg) and det[j]:
                            delays.append(t[j] - t[i])
                    i += 1
                row["late_td_ms_" + leg] = round(1e3 * sum(delays) / len(delays), 1) if delays else ""
        out.append(row)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run folders (with data.csv) or data.csv files; globs allowed")
    ap.add_argument("--out", default="contact_baseline_summary.csv")
    args = ap.parse_args()

    paths = []
    for p in args.runs:
        for q in sorted(glob.glob(p)) or [p]:
            paths.append(os.path.join(q, "data.csv") if os.path.isdir(q) else q)

    table = []
    for p in paths:
        if not os.path.isfile(p):
            print("skip (no data.csv): " + p, file=sys.stderr)
            continue
        run = os.path.basename(os.path.dirname(os.path.abspath(p)))
        table += summarize(run, load(p))
    if not table:
        sys.exit("no segments found")

    cols = ["run", "segment", "gait", "cmd_vx", "duration_s", "max_roll_deg", "max_pitch_deg", "fell",
            "liftoff_jump_nm", "touchdown_jump_nm"]
    for prefix in ("agree_", "lost_", "swingc_", "late_td_ms_", "flips_per_s_"):
        cols += [prefix + leg for leg in LEGS]
    with open(args.out, "w") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in table:
            w.writerow({c: r.get(c, "") for c in cols})

    for r in table:
        extra = ""
        if r["segment"] == "gait":
            extra = "  agree %s  flips/s %s  jump lo/td %s/%s Nm" % (
                "/".join(str(r["agree_" + l]) for l in LEGS),
                "/".join(str(r["flips_per_s_" + l]) for l in LEGS),
                r["liftoff_jump_nm"], r["touchdown_jump_nm"])
        print("%-40s %-5s %-6s vx=%-5s %6.1fs roll %5.1f pitch %5.1f fell %d%s" % (
            r["run"][:40], r["segment"], r["gait"], r["cmd_vx"], r["duration_s"],
            r["max_roll_deg"], r["max_pitch_deg"], r["fell"], extra))
    print("\nwrote " + args.out)


if __name__ == "__main__":
    main()
