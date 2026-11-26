#!/usr/bin/env python3
"""Member 7: reproducible phase-level contact diagnostics from committed CSVs.

Run from go1_ctrl repository root:
    python3 scripts/evaluation/analyze_contact_phase_diagnostics.py --results-dir docs/results

Reports observed signal relationships, NOT ground-truth physical foot contact.
Uses Python standard library only; never writes/changes repository data.
"""

import argparse
import csv
from collections import Counter
from pathlib import Path
from statistics import median

LEGS = ("FR", "FL", "RR", "RL")
GAITS = ("walk", "trot", "canter", "gallop")


def read_rows(path):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    required = {"time_s"}
    for leg in LEGS:
        required |= {f"{leg}_scheduled", f"{leg}_detected", f"{leg}_force_N"}
    if not rows:
        raise ValueError(f"No data in {path}")
    missing = required - set(rows[0])
    if missing:
        raise ValueError(f"Missing columns in {path}: {sorted(missing)}")
    # Integer-index arrays, preserving ROS diagnostic sample order.
    return [
        dict(
            time=float(r["time_s"]),
            scheduled={leg: float(r[f"{leg}_scheduled"]) > 0.5 for leg in LEGS},
            detected={leg: float(r[f"{leg}_detected"]) > 0.5 for leg in LEGS},
            force={leg: float(r[f"{leg}_force_N"]) for leg in LEGS},
        )
        for r in rows
    ]


def pattern(r):
    return tuple(leg for leg in LEGS if r["scheduled"][leg])


def segments(rows):
    out, current = [], []
    for r in rows:
        if current and pattern(r) != pattern(current[-1]):
            out.append(current)
            current = []
        current.append(r)
    if current:
        out.append(current)
    return out


def pct(n, d):
    return f"{100 * n / d:.2f}%" if d else "undefined"


def label(pattern_tuple):
    return "+".join(pattern_tuple) if pattern_tuple else "NONE"


def overall(rows):
    scheduled = missed = 0
    by_pattern = Counter()
    by_leg = Counter()
    for r in rows:
        p = pattern(r)
        n = sum(not r["detected"][leg] for leg in p)
        scheduled += len(p)
        missed += n
        by_pattern[p] += n
        for leg in p:
            by_leg[(leg, "scheduled")] += 1
            by_leg[(leg, "missed")] += int(not r["detected"][leg])
    return scheduled, missed, by_pattern, by_leg


def analyze_pattern(rows, sought_pattern, edge_s, target_leg=None, support_n=10.0):
    """Discard first and last contiguous recording segments (truncated possible)."""
    entries = []
    for seg in segments(rows)[1:-1]:
        if pattern(seg[0]) != sought_pattern:
            continue
        t0, t1 = seg[0]["time"], seg[-1]["time"]
        if t1 <= t0:
            continue
        entries.append((seg, t0, t1))

    per_zone = {z: Counter() for z in ("edge", "interior")}
    leg_miss = Counter()
    eligible_patterns = Counter()
    buckets = Counter()
    target_missed_forces = []
    target_other_both_detected = 0
    target_other_both_gt20 = 0
    detected_at_start = detected_at_end = 0
    per_interval_miss = []

    for seg, t0, t1 in entries:
        if target_leg:
            detected_at_start += seg[0]["detected"][target_leg]
            detected_at_end += seg[-1]["detected"][target_leg]
            per_interval_miss.append(
                100 * sum(not r["detected"][target_leg] for r in seg) / len(seg)
            )
        for r in seg:
            zone = ("edge" if min(r["time"] - t0, t1 - r["time"]) < edge_s
                    else "interior")
            c = per_zone[zone]
            for leg in sought_pattern:
                c["scheduled"] += 1
                c["missed"] += not r["detected"][leg]
                if not r["detected"][leg]:
                    leg_miss[(zone, leg)] += 1

            if zone != "interior":
                continue

            eligible = tuple(leg for leg in sought_pattern if r["force"][leg] > support_n)
            eligible_patterns[eligible] += 1
            if target_leg is not None:
                f = r["force"][target_leg]
                buckets["samples"] += 1
                buckets["excluded"] += f <= support_n
                if not r["detected"][target_leg]:
                    buckets["missed"] += 1
                    buckets["missed_excluded"] += f <= support_n
                    target_missed_forces.append(f)
                    other = [leg for leg in sought_pattern if leg != target_leg]
                    target_other_both_detected += all(r["detected"][leg] for leg in other)
                    target_other_both_gt20 += all(r["force"][leg] > 20 for leg in other)
                    buckets["miss_force_<5"] += f < 5
                    buckets["miss_force_5to15"] += 5 <= f <= 15
    return dict(entries=entries, per_zone=per_zone, leg_miss=leg_miss,
                eligible_patterns=eligible_patterns, buckets=buckets,
                target_forces=target_missed_forces,
                other_detected=target_other_both_detected,
                other_gt20=target_other_both_gt20,
                detected_at_start=detected_at_start,
                detected_at_end=detected_at_end,
                per_interval_miss=per_interval_miss)


def show_pattern(rows, p, edge_s, target=None, support_n=10.0):
    a = analyze_pattern(rows, p, edge_s, target, support_n)
    print(f"  Pattern {label(p)}: {len(a['entries'])} complete intervals")
    for zone in ("edge", "interior"):
        c = a["per_zone"][zone]
        print(f"    {zone}: {c['missed']}/{c['scheduled']} "
              f"({pct(c['missed'], c['scheduled'])}) missed scheduled leg-samples")
        if target:
            m = a["leg_miss"][(zone, target)]
            d = c["scheduled"] // len(p) if p else 0
            print(f"      target {target}: {m}/{d} ({pct(m, d)})")
    if target:
        b = a["buckets"]
        n, misses = b["samples"], b["missed"]
        print(f"    Interior {target}: {misses}/{n} missed ({pct(misses,n)})")
        if misses:
            print(f"    Missed force mean: {sum(a['target_forces'])/misses:.2f} N;")
            print(f"      <5 N: {b['miss_force_<5']}/{misses} "
                  f"({pct(b['miss_force_<5'],misses)}); "
                  f"5–15 N: {b['miss_force_5to15']}/{misses} "
                  f"({pct(b['miss_force_5to15'],misses)})")
            print(f"    Other scheduled legs both detected: "
                  f"{a['other_detected']}/{misses}; both force>20 N: "
                  f"{a['other_gt20']}/{misses}")
        print(f"    Target <= {support_n:g} N: {b['excluded']}/{n} "
              f"({pct(b['excluded'],n)}); missed & excluded: "
              f"{b['missed_excluded']}/{misses} ({pct(b['missed_excluded'],misses)})")
        print(f"    Detected interval start/end: {a['detected_at_start']}/"
              f"{a['detected_at_end']} of {len(a['entries'])}; "
              f"median per-interval miss rate: "
              f"{median(a['per_interval_miss']):.2f}%" if a['entries'] else "")
        print("    Eligible support patterns (interior): " + ", ".join(
            f"{label(k)}={v}" for k, v in a["eligible_patterns"].most_common()))
    return a


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-dir", type=Path, default=Path("docs/results"))
    parser.add_argument("--edge-ms", type=float, default=20)
    parser.add_argument("--support-force", type=float, default=10)
    args = parser.parse_args()
    edge_s = args.edge_ms / 1000.0
    for gait in GAITS:
        path = args.results_dir / f"ground_{gait}_improved_contacts_trial02.csv"
        if not path.exists():
            raise SystemExit(f"Missing dataset: {path}")
        rows = read_rows(path)
        scheduled, missed, by_pattern, by_leg = overall(rows)
        print(f"\n{'=' * 14} {gait.upper()} {'=' * 14}")
        print(f"GAIT time-samples: {len(rows)}")
        print(f"Missed scheduled leg-samples: {missed}/{scheduled} "
              f"({pct(missed, scheduled)})")
        print("Missed-sample share by scheduled pattern:")
        for p, n in by_pattern.most_common():
            print(f"  {label(p)}: {n} ({pct(n,missed)} of gait misses)")
        if gait == "trot":
            print("Diagonal-only pattern edges vs interiors:")
            for p in (("FR", "RL"), ("FL", "RR")):
                show_pattern(rows, p, edge_s)
        elif gait == "canter":
            print("Selected three-leg pattern interiors:")
            for p, target in (("FL", "RR", "RL"), "RL"), (("FR", "FL", "RR"), "FR"):
                show_pattern(rows, p, edge_s, target, args.support_force)
        elif gait == "gallop":
            print("Selected three-leg pattern interiors + optimizer eligibility:")
            total_two, total_interior = 0, 0
            for p, target in (("FR", "RR", "RL"), "RR"), (("FR", "FL", "RR"), "FR"):
                a = show_pattern(rows, p, edge_s, target, args.support_force)
                total_two += sum(n for pattern_, n in a["eligible_patterns"].items()
                                 if len(pattern_) == 2)
                total_interior += a["buckets"]["samples"]
            print(f"  Combined selected Gallop patterns: two eligible support legs "
                  f"{total_two}/{total_interior} ({pct(total_two,total_interior)})")


if __name__ == "__main__":
    main()
