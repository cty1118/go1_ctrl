# Member 6: contact detection and transitions — results

## Baseline (Phase 0): placeholder detector and blender

**Setup.** Gazebo (`sim.launch`, `worlds/earth_realtime.world`), main at 8b02c37, Member 4's
placeholder contact detector (force threshold with hysteresis: on above 15 N, off below 5 N)
and transition blender (ramp-in of the stance command over 40 ms at touchdown; hard switch back
to swing at liftoff). One run per gait: STAND, gait at 0 → 0.10 → 0.15 m/s (~10–20 s each),
then STAND (space). Recorded 2026-12-03 with `record_run.sh`.

**Files.**
- `baseline_summary.csv`: one row per segment (gait × speed, and the STAND after each gait),
  from `scripts/evaluation/contact_baseline_summary.py` (see its header for the columns).
- `baseline/<run>/`: `notes.txt`, `summary.txt`, `params.yaml` and `plots/` per run. The
  bags and `data.csv` files (~50 MB and ~80 MB per run) are kept outside git, in
  `~/go1_runs/member6_baseline/`.

**Results.** No falls: every gait finished all three speeds and the STAND after it.

| Gait | Contact agreement | Lost mid-stance (`lost_*`) | Contact in swing (`swingc_*`) | Contact flips / s (expected) |
|---|---|---|---|---|
| Trot   | 0.79–0.85 | 10–16 % on all legs | 4–5 % | 7.8–9.8 (4.4) |
| Walk   | 0.85–0.94 | 4–8 %  | 2–8 % (rear legs at speed) | 2.0–3.2 (1.25) |
| Canter | 0.81–0.96 | 5–15 % on FR, RL; ~1 % on FL, RR | 3–5 % | FR/RL 5.7–6.8, FL/RR ~3 (2.5) |
| Gallop | 0.79–0.95 | 15–17 % on FR, RR; < 2 % on FL, RL | 3–5 % | FR/RR 5–8.5, FL/RL ~3.3 (2.9) |

Expected flips = 2 per gait cycle (one touchdown, one liftoff).

**What this says about the placeholder.**
1. **The main error is losing contact during stance, not short flicker.** A foot scheduled in
   stance reads "no contact" 10–17 % of the time on the affected legs. Its load drops below
   the 5 N release threshold while other feet carry the body (the four-feet-down phase of trot;
   the lightly loaded legs of canter and gallop), then comes back. That roughly doubles the
   contact flips. Gaps shorter than 30 ms are rare (4–65 per run). The estimator and Walk's
   support check both see these false "no contact" readings.
2. **Contact in swing at 3–8 %**: early touchdowns, late liftoffs or scuffing near the ends of
   the swing.
3. **Touchdown delay is ~0 ms in simulation**, because Gazebo's contact sensor is noise-free.
   Delay and false triggers only become a real test with sensor noise added (Phase 5) or on
   the real robot (Phase 6).
4. **STAND after a gait tilts the robot**: max roll 6.7° (trot), 8.0° (walk), **14.1°
   (canter)**, 1.5° (gallop) during the 2 s stand-up, against 1–5° while walking. Canter → STAND
   is the case that fell in an earlier run (Phase 4).

**Targets for the new detector (Phases 2–3).** Lost-in-stance below 2 % on every leg, flips
within 20 % of 2 per cycle, contact in swing only near the ends of the swing, no added falls.
After that: the same numbers with sensor noise added, and STAND roll under 5° from every gait.
