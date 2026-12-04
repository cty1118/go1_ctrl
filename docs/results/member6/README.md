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
1. **Most "lost in stance" is real, not a detector error.** In 73–78 % of those samples the
   foot sensor reads exactly 0 N and the force estimated from the joint torques agrees, so
   the foot is really off the ground. Where it happens in stance shows why:
   - trot: first 40 % of stance. **Late touchdowns**: feet land 40–90 ms after the scheduled
     touchdown. That is about the blender's `late_time` (80 ms), after which it switches an
     airborne leg to the stance command (Phase 3; also swing timing, Member 4);
   - gallop: last 30 % of stance. **Early liftoff / unloading**;
   - walk: start of stance (late touchdown) and the middle (Walk unloads the next leg to
     lift on purpose);
   - canter: spread over the stance of the lightly loaded legs (FR, RL).
2. **Contact in swing at 3–8 %**: early touchdowns, late liftoffs or scuffing near the ends of
   the swing.
3. **Touchdown delay is ~0 ms in simulation**, because Gazebo's contact sensor is noise-free.
4. **STAND after a gait tilts the robot**: max roll 6.7° (trot), 8.0° (walk), **14.1°
   (canter)**, 1.5° (gallop) during the 2 s stand-up, against 1–5° while walking. Canter → STAND
   is the case that fell in an earlier run (Phase 4).

**Corrected targets.** "Lost below 2 %" (first version of this file) was wrong: filling those
gaps from the schedule would feed the estimator and the Walk support check false contacts.
The detector must report the truth, so on clean simulation data it should match the
placeholder. Its value is robustness: with hardware-like noise it must not chatter, and it
must notice a dead foot sensor. The late touchdowns are for the blender (Phase 3) and the swing
timing (Member 4). STAND roll under 5° from every gait stays the Phase 4 target.

## Phase 2: new contact detector

Pipeline (see `include/go1_ctrl/contact_detector.h`): hysteresis (15 / 5 N) with a 4 ms
debounce; a higher start threshold (40 N) in the middle of a scheduled swing; optional
low-pass; contact probability from force and schedule (logged as `contact_prob_*`); foot
sensor health check against the force from the joint torques, with a torque fallback for a
faulty sensor; test noise for simulation. 15 unit tests (`test/test_contact_detector.cpp`).

**Offline replay** of the Phase 0 recordings (`rosrun go1_ctrl replay_contact data.csv ...`,
open loop: same recorded forces, so no change in how the robot moved):

| Gait | Clean sensor: lost / flips per s, placeholder → new | Noise 8 N + 1 % dropouts: flips per s, placeholder → new (→ new + 50 Hz filter) |
|---|---|---|
| Trot   | 13.4 % / 8.4 → 13.5 % / 8.4 | 33.2 → 10.4 (→ 9.1) |
| Walk   | 6.0 % / 2.6 → 6.0 % / 2.7   | 30.1 → 5.2 (→ 3.7) |
| Canter | 5.6 % / 4.7 → 5.6 % / 4.7   | 36.8 → 8.5 (→ 6.3) |
| Gallop | 8.5 % / 5.4 → 8.3 % / 5.4   | 26.0 → 6.4 (→ 5.4) |

- On the clean simulated sensor the new detector matches the placeholder, as intended.
- With noise the placeholder chatters (26–37 flips/s per leg); the new detector stays at 5–10.
- **Dead foot sensor** (one sensor zeroed in the replay): flagged after 3 stances in trot,
  walk and gallop (FR) and canter (FL, RR); the torque fallback then gives contact in 65–90 %
  of that leg's stance (the placeholder: 0 %). Not detected on canter's FR and RL, which carry
  too little weight in mid-stance for the torque check. No false fault on any healthy run.
- Thresholds of the health check (fault 30 N, fallback 25 / 10 N) were chosen with this replay.

**Closed-loop simulation** (`phase2_summary.csv`, recorded 2026-12-03, same protocol as the
baseline, plus one trot run with test noise 8 N + 1 % dropouts):
- No falls in any run, including the noisy trot.
- Contact numbers match the baseline (trot agreement 0.77–0.85, walk 0.82–0.96, canter
  0.82–0.95, gallop 0.79–0.95), as intended on the clean simulated sensor.
- Noisy trot: 8.8–12.3 flips/s per leg against 7.6–9.5 clean, close to the replay's 10.4.
  It kept walking at every speed.
- No sensor fault was flagged in any run (also with the noise).
- STAND after a gait, max roll: trot 0.2°, walk 1.4°, canter 14.3°, gallop 3.9°. Canter →
  STAND still tilts the robot (Phase 4).
- New in the summary: torque jump at liftoff / touchdown (largest one-cycle motor torque change
  within 30 ms, median): trot ~10 / 3–5 Nm, walk ~3.5 / 3 Nm, canter ~6 / 4 Nm, gallop
  ~5.5 / 5.5 Nm. The liftoff is a hard switch from the stance to the swing command.

## Phase 3: transition blender

Changes (see `include/go1_ctrl/transition_blender.h`):
1. **Liftoff fade** (`liftoff_ramp_time` 20 ms): at liftoff the leg's last stance command is
   faded out instead of dropped in one cycle. The held command is used because the stance
   controller's live output for a swing leg pushes the foot down.
2. **Late touchdown** (`late_window` 0.25 → 0.40, `late_time` 80 → 120 ms): trot feet land
   40–90 ms late, so the old limit gave up on some of them and pushed an airborne foot down
   with the stance command. main.cpp now sets the swing controller's reach-down window to
   `late_window` and its touch force to `contact/on_force`, so swing and blender agree on when
   a foot has landed.
3. `reset()` when a gait starts, so no ramp or wait carries over from the previous gait.
4. Blend weight per leg logged (`blend_w_*`). 11 unit tests (`test/test_transition_blender.cpp`):
   the mixed command keeps the motor torque linear, no weight jumps under random schedules,
   liftoff fades the held (not the live) stance command, late / early touchdown, reset.

Phase 3 recordings: see `phase3_summary.csv` once recorded. Targets: liftoff jump down to
about the touchdown level (trot ≤ 5 Nm), no added falls, roll / pitch while walking no worse
than Phase 2.
