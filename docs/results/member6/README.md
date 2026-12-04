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

**Results** (`phase3_summary.csv` against `phase2_summary.csv`, same protocol, no falls):

| Gait | Liftoff jump [Nm] P2 → P3 | Touchdown jump [Nm] | Lost in stance | Max roll while walking |
|---|---|---|---|---|
| Trot   | 9.3–10.5 → 7.1–7.9 | 3.3–4.8 → 5.9–6.5 | 10–17 % → **17–24 %** | 1.1–1.3° → **2.0–2.4°** |
| Walk   | 3.1–3.7 → 1.9–2.3  | ~3 → 2.8–4.1      | 2–11 % → 3–9 %        | ~1.3° → 1.3–1.9° |
| Canter | 5.5–6.3 → 2.9–3.3  | ~4.1 → 3.8–4.6    | similar               | 1.8–2.8° → 1.9–3.2° |
| Gallop | 5.2–5.6 → 3.9–4.2  | 5.3–5.7 → 5.4–5.9 | similar               | 2.2–6.7° → 2.6–5.1° |

- **The liftoff fade works**: the liftoff torque jump fell by 25–50 % in every gait.
- **The longer late-touchdown window made trot worse.** Contact lost in stance moved from the
  first 40 % of stance into 30–50 % (the feet landed later), roll doubled, touchdown jumps
  grew. The swing reach-down lowers the foot at 0.3 m/s, slower than the stance command that
  took over after 80 ms before, so a late foot stayed in the air longer. Walk, canter and
  gallop were unaffected or slightly better.
- **Decision (Phase 4 branch):** keep the fade, return `late_window` / `late_time` to
  0.25 / 80 ms. Faster reach-down (`reach_speed`, Member 4) is the better lever for late
  touchdowns.

## Phase 4: safe stop

Before, the stop key went straight to STAND: a 2 s joint interpolation from wherever the legs
were. A leg in mid-swing dropped or dragged its foot and stance legs were moved while carrying
the body (roll up to 14° after canter).

Now (`include/go1_ctrl/gait_stopper.h`, `fsm.yaml` `safe_stop: true`) the stop key keeps the
gait running at zero speed and plants every foot: a leg scheduled in stance with detected
contact is held in stance from then on, a swinging leg finishes its swing and is planted when
it lands, Walk's CoM shift ramps to zero. Once all four feet are planted and in contact for
0.3 s the robot goes to STAND; after 1.5 s it goes anyway (warning). Key `2` still stands up at
once; a gait key during the stop cancels it. 9 unit tests (`test/test_gait_stopper.cpp`). The
log has `stopping` and `stop_planted_*`; the summary script reports the stop as its own
segment ("stop").

Targets: STAND roll under 5° after every gait, no timeouts, stop duration under ~0.6 s.

**Results** (`phase4_summary.csv`, same protocol, each run ended with the stop key at 0.15 m/s,
no falls, no timeouts):

| Gait | Stop duration | Max roll during stop | Max roll in STAND, P3 → P4 |
|---|---|---|---|
| Trot   | 0.4 s | 0.8° | 4.7° → **0.3°** |
| Walk   | 0.3 s | 0.5° | 5.2° → **1.3°** |
| Canter | 0.6 s | 2.3° | 1.3° (14.3° in P2) → **0.2°** |
| Gallop | 0.5 s | 2.4° | 4.6° → **1.2°** |

The stand-up after a gait is now level in every gait. With the late-touchdown window back at
0.25 / 80 ms, trot is back at its Phase 2 level (max roll 0.8–1.2° while walking) and keeps
the Phase 3 liftoff improvement (7.3–7.7 Nm).

## Walk fix

**Problem** (`phase4_summary.csv`, and the same in a headless re-run): the walk made only
10–15 % of the commanded speed (0.02 m/s at 0.15 m/s). It waited for static support 40 %
of the time and stepped at 56 % of its planned rate. The cause was the static-crawl support
check (`gaits/ground_walk: true`):
- **CoM target:** before every liftoff the body was pulled to the centroid of the other three
  feet, which moved it ~6 cm forward or back and ~4 cm sideways. Lengthwise, that pull
  anchored the body over its feet against the speed command.
- **Waiting:** the next leg lifted only once the CoM was 1 cm inside the triangle. The stance
  controller moves the body sideways slowly (about 0.7 s for each ~5 cm side change, twice per
  cycle), so the walk waited at every side change.
- **Freezing:** a support foot that lost contact for a moment froze the whole cycle, even in
  the middle of a swing.

**Changes:**
- `ground_walk: false`. The walk runs on its own timing like the other gaits, and the balance
  controller carries the CoM on three feet, as it does on two in trot.
- The static mode is still there (`ground_walk: true`) and is better than before:
  - the CoM target is sideways only, just enough to stay `walk_margin` inside the support
    triangle over the whole swing, forward travel included;
  - only a liftoff waits for support, and a swing is never frozen;
  - `walk_liftoff_margin` is configurable.
- Tests: `test/test_gait_scheduler.cpp` (4 tests). The mid-swing freeze test fails on the old
  code.

**Headless sim, same keys, 8 s per speed (vx actual / commanded, max roll):**

| Command | Before | `ground_walk` true, new sway | **`ground_walk` false (new default)** |
|---|---|---|---|
| 0.05 m/s | 9 %, 1.4° | 2 %, 1.0° | 45 %, 1.5° |
| 0.10 m/s | 12 %, 1.3° | 23 %, 1.0° | 76 %, 1.6° |
| 0.15 m/s | 14 %, 2.2° | 36 %, 1.2° | 84 %, 2.1° |
| 0.20 m/s | – | – | 89 %, 4.1° |
| waiting for support | 37–45 % | 40–47 % | 0 % |

Tried and rejected:
- **Grouped footfalls** (duty 0.85, longer 4-leg pause before each side change): no gain
  while waiting for support, slower without the wait.
- **Sway without the wait:** 42–60 % of the commanded speed, and the unloaded foot moved from
  the rear legs to the front legs.
- **Stiffer sideways pull** (`kp_com` 1200): rocked the body onto two feet, fall.

Known limitation without the wait: while a front leg swings, the CoM is on the diagonal of
the support triangle, so the rear foot of that triangle carries little load ("lost in
stance" RR / RL 14–25 %).
