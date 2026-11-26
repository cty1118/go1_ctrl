# Unitree Go1 — Member 7 Contact-Consistency and Gait-Stability Diagnostics

- **Course:** EEL 5669 — Introduction to Robotics
- **Role:** Member 7, Testing and Evaluation
- **Analysis dates:** November 14–25, 2026
- **Platform:** Unitree Go1, ROS Noetic / Gazebo 11, ground-supported simulation (`hang:=false`)
- **Gaits:** Walk, Trot, Canter, Gallop
**Status:** Review draft; no controller modification or new ROS trial is claimed in this report.

> **Primary conclusion.** A high *missed scheduled-contact* percentage is **not equivalent** to a high controller-error rate or proof that a foot physically left the ground. In these trials, Trot mismatches are mainly associated with scheduled support-overlap/transitions; Canter and Gallop also show sustained low *plugin-reported force* in specific scheduled legs. The improved controller remained upright in its four observation windows despite these discrepancies. We have identified concrete mechanisms to test, **not demonstrated causal defects**.

## 1. Purpose and provenance

This follow-up **supplements** [`four_gait_ground_improvement_report.md`](four_gait_ground_improvement_report.md); it does not overwrite or revise the original measurements. It responds to the question of whether measured scheduled-versus-detected contact disagreements indicate actual control errors, and proposes a bounded verification plan.

- Original-controller test revision: [`030c250`](https://github.com/cty1118/go1_ctrl/tree/030c250).
- Improved-controller test revision: [`c472c21`](https://github.com/cty1118/go1_ctrl/tree/c472c21) (`ground-gaits-fix` development). **Do not interpret this report's improved-controller details as describing the configuration currently on `main` or on the Member 7 evaluation branch.**
- Source of the overall before/after table: the previously committed [four-gait evaluation](four_gait_ground_improvement_report.md), which lists trial outcomes, durations, roll/pitch, and missed-contact percentages.
- Source of the *new* phase-specific counts and timing figures: Member 7's read-only analyses of the committed improved-contact CSVs and locally retained ROS bags, reviewed interactively in November 2026 (diagnostic Steps 1–37). The companion [`analyze_contact_phase_diagnostics.py`](../../scripts/evaluation/analyze_contact_phase_diagnostics.py) recomputes the main CSV-derived phase/interior counts. Detailed hysteresis replay and transition-completion statistics were obtained from ad hoc bag analyses and have not yet been packaged as independently rerunnable scripts.
- The ROS plugin implementation examined in the Ubuntu VM was `~/catkin_ws/src/unitree_ros/unitree_gazebo/plugin/foot_contact_plugin.cc`. The actual Gazebo plugin binary was **not** independently matched to a build hash.

## 2. Trial design and outcome

One original and one improved ground-supported trial were recorded per gait. The improved trials progressed through **commanded** forward speeds of 0, 0.05, 0.10, and 0.15 m/s, and were ended by an operator-commanded STAND transition. The original trials ended in PASSIVE following observed falls. **Commanded speed is not measured achieved speed**, and the original/improved trials differ in duration and speed profile; the comparison is descriptive, not controlled causal attribution.

| Gait | Original GAIT time (s) | Improved GAIT time (s) | Max \|roll\|: original → improved (deg) | Max \|pitch\|: original → improved (deg) | Missed scheduled contact: original → improved |
|---|---:|---:|---:|---:|---:|
| Walk | 5.1972 | 22.4464 | 58.47 → 1.765 | 24.87 → 2.739 | 20.18% → 7.63% |
| Trot | 4.0538 | 23.9282 | 58.62 → 0.822 | 18.39 → 1.048 | 31.60% → 18.12% |
| Canter | 1.9142 | 20.9000 | 59.95 → 2.370 | 22.32 → 1.862 | 40.30% → 11.98% |
| Gallop | 3.6164 | 18.3514 | 58.80 → 3.342 | 20.15 → 3.166 | 41.00% → 11.73% |

**Outcome:** all four original trials fell and transitioned to PASSIVE; all four improved trials remained upright during their planned observation windows and returned to STAND by command. Time until operator-commanded STAND is **not** an upper bound on sustainable gait duration.

Existing visual evidence (links relative to `docs/results/`):

![Original vs improved contact mismatch](four_gaits_before_after_contact.png)

![Original vs improved maximum absolute roll](four_gaits_before_after_roll.png)

## 3. Definitions and analysis method

For each controller diagnostic sample and leg, let `scheduled = 1` mean the scheduler requests stance and `detected = 1` mean the controller's contact detector reports contact.

```
missed scheduled-contact rate =
    count(scheduled == 1 and detected == 0)
    / count(scheduled == 1) * 100%
```

The denominator is **scheduled leg-samples**, not robot time-steps. A four-leg scheduled-stance time-step contributes four denominator samples. The metric is neither a false-negative rate against independent ground truth nor an overall classification-error rate (which would also include detected contact when swing was scheduled).

For pattern-level analyses, a scheduled pattern is the set of scheduled legs (FR, FL, RR, RL). Its contiguous run is a *pattern interval*. To separate boundaries from interiors, discard the first/last contiguous segments of a trial as potentially truncated and classify samples within **20 ms of either segment boundary** as `edge`; the remainder is `interior`. Interpret this as an analysis convention, not a physical touchdown label. Interior rates condition on the named pattern and its scheduled legs; individual leg rates further condition on the specified leg. Repeated debug samples share contact-sensor updates and are **not statistically independent**.

The improved [`contact_detector`](https://github.com/cty1118/go1_ctrl/blob/c472c21/include/go1_ctrl/contact_detector.h) uses hysteresis (OFF→ON at **force >15 N**, ON→OFF at **force <5 N**); the original detector uses **force >20 N**. Both use the **magnitude** of the published three-component force. A detected state need not be equivalent to force above 15 N at that instant because hysteresis retains state.

## 4. Detailed findings by gait

### 4.1 Walk — comparatively low mismatch, not zero

In the improved trial, **2,903 of 38,032** scheduled leg-samples were missed (**7.63%**). **57.53%** of the misses occurred during scheduled four-leg stance; additional misses occurred in three-leg patterns. No recorded time-step had zero detected contacts or all four reported forces below 5 N in the analyzed GAIT window. Walk remained upright for its planned observation window. These observations do **not** prove that every stance foot maintained physical contact.

### 4.2 Trot — overlap and support transfer dominate

The improved trial had **6,058/33,432** missed scheduled leg-samples (**18.12%**). Of these misses, **5,317 (87.77%)** occurred when *all four legs* were scheduled for stance, even though the improved Trot scheduler intentionally uses overlapping diagonal-pair support (`period = 0.45 s`, `duty = 0.70`, offsets `[0, 0.5, 0.5, 0]`). Four-leg overlap was observed in **4,803/11,913** GAIT time-samples (**40.32%**), consistent with the configured overlap.

During the two diagonal-only scheduled patterns combined, the missed rate was **741/14,220 (5.21%)**, rather than 18.12%. With the 20 ms phase-edge convention, **737/741** diagonal-only missed leg-samples (**99.46%**) fell at pattern edges; only **4** remained in the interiors. Thus the diagonal-only *interior* mismatch was approximately **4/9,750 (0.04%)**. This does not mean all-four overlap is erroneous; it means the overall mismatch is sensitive to which overlap phases the metric counts.

An event-level diagnostic found **105/105** analyzed diagonal transfers satisfied a force-based completion criterion (both incoming feet >20 N, both outgoing <5 N, held ≥10 ms). From the start of the next diagonal-only schedule, median completion delay was **22.2 ms** for FL+RR → FR+RL and **18.2 ms** for FR+RL → FL+RR. These are *force-criterion timing results* on the recorded trajectory—not proof of a physical contact event, and not a demonstrated cause of instability.

A detector-only offline replay showed sensitivity to measurement logic: on the **original** recorded Trot forces, 20 N detection yielded **31.61%** missed versus **26.46%** with 15/5 N hysteresis; on the **improved** recorded forces, those rates were **28.69%** versus **18.12%**, respectively. Replaying a different detector on a fixed trajectory is **not** a counterfactual simulation of robot behavior under that detector.

**Interpretation:** A substantial share of Trot's reported contact mismatch is a scheduled-overlap/transition phenomenon. Inspect phase timing and loading transfer before claiming a defective Trot controller or reducing thresholds.

### 4.3 Canter — low force persists inside three-leg patterns

The improved trial had **3,518/29,363** missed scheduled leg-samples (**11.98%**). Unlike Trot, some discrepancies persisted more than 20 ms away from phase boundaries:

| Scheduled pattern | Investigated leg | Interior misses / scheduled leg-samples | Miss rate | Other scheduled pair |
|---|---|---:|---:|---|
| FL+RR+RL | RL | 1,091/2,564 | **42.55%** | FL+RR both detected in 100% of RL-miss samples; both >20 N in 93.68% |
| FR+FL+RR | FR | 912/2,561 | **35.61%** | FL+RR both detected in 100% of FR-miss samples; both >20 N in 100% |

Among these missed interior leg-samples, **RL** had force `<5 N` in **331/1,091 (30.34%)** and **5–15 N** in **760/1,091 (69.66%)**; **FR** had `<5 N` in **152/912 (16.67%)** and **5–15 N** in **760/912 (83.33%)**. These are *reported local-frame force-magnitude bins*, not verified vertical ground-reaction forces.

**Interpretation:** Scheduled third-leg loading may be uneven or delayed for substantial portions of Canter's three-leg patterns. Two other scheduled legs remain well loaded according to the same reporting system; this is not evidence of total support loss.

### 4.4 Gallop — scheduled three-leg stance often has two force-eligible legs

The improved trial had **3,001/25,586** missed scheduled leg-samples (**11.73%**). The two strongest three-leg-pattern anomalies were:

| Scheduled pattern | Investigated leg | Interior misses / scheduled leg-samples | Miss rate | Mean force during missed samples |
|---|---|---:|---:|---:|
| FR+RR+RL | RR | 755/782 | **96.55%** | 2.92 N |
| FR+FL+RR | FR | 686/810 | **84.69%** | 2.91 N |

During all 755 RR-miss samples, FR and RL were both detected; in **750/755 (99.34%)** both exceeded 20 N. During all 686 FR-miss samples, FL and RR were both detected; in **679/686 (98.98%)** both exceeded 20 N.

Each pattern appeared in **26 complete intervals**, with median durations near **102 ms**. The investigated leg was detected at the *start* of all 26 intervals in each pattern, but at the *end* of just **3/26** (RR) and **4/26** (FR), respectively. Median missed-detection shares *per interval* were **85.01%** for RR and **76.92%** for FR. Detection at interval start may reflect hysteresis state retention; it is not proof of a new touchdown.

The improved [`stance_controller.cpp`](https://github.com/cty1118/go1_ctrl/blob/c472c21/src/stance_controller.cpp) considers a scheduled leg eligible for balance optimization only when its reported `foot_force > support_force`; [`config/stance.yaml`](https://github.com/cty1118/go1_ctrl/blob/c472c21/config/stance.yaml) sets `support_force = 10 N`. Recomputing that *eligibility rule* from recorded force magnitudes during these two pattern interiors:

| Scheduled pattern | Eligible support legs in most samples | Two eligible / interior samples | Share |
|---|---|---:|---:|
| FR+RR+RL | FR+RL | 678/782 | **86.70%** |
| FR+FL+RR | FL+RR | 698/810 | **86.17%** |
| **Combined, these two patterns only** | **Two of the three scheduled legs** | **1,376/1,592** | **86.43%** |

The recorded `foot_force` also determined contact detection. As a result, strong association between `detected = 0` and optimizer ineligibility is partly expected by design. An ineligible foot still receives a calculated spring-damper/joint command in the stance controller; it does **not** imply zero actuation. The rate above is **not** an estimate of the percentage of Gallop's entire run spent in two-leg support.

**Interpretation:** This is a concrete support-selection/force-allocation interaction for Members 4–6 to inspect. The data do not distinguish whether low-force exclusion sustains unloading or appropriately responds to it. Do **not** change the 10 N threshold on the basis of this association alone.

## 5. Gazebo contact-measurement audit

Member 7 traced the reported force to the Unitree ROS Gazebo implementation in the local Ubuntu VM:

- The Go1 URDF configures a `contact` sensor at **100 Hz** on each calf link, referencing its fixed-lumped foot collision. The FR foot collision is a **sphere of radius 0.020 m**, attached to `FR_calf` by `FR_foot_fixed` at `z = -0.213 m` in the calf frame. One spherical collision geometry **does not guarantee** one generated contact point.
- `unitreeFootContactPlugin` publishes `/visual/<leg>_foot_contact/the_force` as a `geometry_msgs/WrenchStamped`. Its code explicitly comments that the `body_1_wrench()` force is in a **local**, not world/base, coordinate system; example recorded messages have **empty `header.frame_id`**. Consequently **reported `Fz` must not be labeled world-vertical force** without an explicit frame transform and validation.
- The publisher accumulates force components and divides them by `contacts.contact_size()` when nonzero. With one position per record, it is an **average of contact-record force vectors**, not necessarily a summed total support force. Its inner loop iterates contact positions but accesses `wrench(0)` instead of `wrench(j)`: this is a **potential multi-position processing flaw**, whose occurrence in the recorded trials is unknown. No-contact updates publish zeros.
- `unitreeDrawForcePlugin` divides received components by **20 only for rendering**; that visualization scale does **not** alter the values used by the controller.
- `src/sim_io.cpp` converts the incoming XYZ components to Euclidean magnitude `sqrt(Fx² + Fy² + Fz²)`. The detector and optimizer therefore operate on **plugin-reported vector magnitude**. Nominal 100 Hz sensor updates and faster control/debug output imply that adjacent diagnostic samples may reuse a force observation; counts are descriptive, not independent experimental replicates.

**Measurement conclusion:** The missed scheduled-contact metric is reproducible for the controller's *reported* signals, but is **not independently validated foot separation**, and force magnitudes are **not verified summed world-frame vertical ground-reaction forces**. The source-file findings assume the locally inspected plugin source corresponds to the simulator binary; that correspondence has not been separately verified.

## 6. Priority-ordered next experiments and acceptance criteria

| Priority / owner | Controlled action | Evidence required before accepting an improvement |
|---|---|---|
| **P1 — Members 4–6** | Instrument each leg's scheduled flag, detected flag, **optimizer eligibility**, desired GRF, blended command, foot position/velocity and measured force; examine Gallop FR/RR and Canter FR/RL phase interiors. | Identify *when* and *why* each leg unloads; compare force trajectories and posture without increasing falls. |
| **P2 — Member 5** | A/B-test support eligibility / fallback strategy under matched seeds, identical velocity profiles and fixed logging. Avoid an unvalidated blind 10 N-threshold change. | Reduced interior low-force/eligibility mismatch **and** equal or improved roll, pitch, height, fall rate, and command tracking. |
| **P3 — Members 3/4/6** | Check Trot overlap, swing-to-stance blend and force-transfer timing. Test only one timing change at a time. | Lower transition-local mismatch without worsening transfer completion time or body stability. |
| **P4 — Member 1 + Member 7** | Record Gazebo raw contact count, positions, per-point wrenches, collision identities and frame transforms; compare with ROS plugin output in controlled single- and multi-contact cases. | Verified coordinate frame, measured aggregation behavior, and a documented definition of physical contact. |
| **P5 — Member 7 + team** | Run repeated, matched-duration/matched-speed original-versus-candidate trials; include independently measured achieved speed, falls/PASSIVE, max and RMS attitude, height variation, phase-conditioned mismatch and per-cycle summaries. | Repeated evidence with dispersion/uncertainty; no claim of hardware readiness from simulation alone. |

## 7. Reproduction and scope boundaries

From the repository root on the **Member 7 evaluation branch**, reproduce the **CSV-based** counts with:

```bash
python3 scripts/evaluation/analyze_contact_phase_diagnostics.py --results-dir docs/results
```

The script covers per-gait missed scheduled contacts, pattern contributions, 20 ms edge/interior breakdowns, selected Canter/Gallop target legs, and Gallop's 10 N eligibility rule. It does **not** recreate the offline hysteresis counterfactual or the 105 transition timings; those require packaging additional bag-level analysis code.

Committed processed data: `docs/results/ground_<gait>_improved_contacts_trial02.csv`, plus body and velocity CSVs; current plots and the earlier four-gait report are in `docs/results/`. Existing earlier scripts include `scripts/evaluation/analyze_improved_ground_gaits.py`. Original bag assets: [GitHub Release `ground-gait-data-2026-11-14`](https://github.com/cty1118/go1_ctrl/releases/tag/ground-gait-data-2026-11-14). Improved bags retained locally under `~/go1_experiments/`:

```
walk_ground_improved_clean_trial02.bag
trot_ground_improved_trial02.bag
canter_ground_improved_trial02.bag
gallop_ground_improved_trial02.bag
```

**Limitations:** one original and one improved trial per gait; non-identical trial windows and velocity histories; multiple controller changes between revisions; post-hoc, exploratory phase selection; possible repeated force measurements; asynchronous topic sampling; no independently instrumented physical contact or per-foot world-vertical total GRF; no hardware validation. The detailed analyses characterize the recorded runs and should not be presented as statistically generalizable controller guarantees.

## 8. Answer to the professor's question

**Does high contact mismatch mean high controller error?** **Not necessarily.** It measures disagreement between a scheduler's requested stance and a force-threshold detector, not controller failure against a physical ground-truth label. Trot's high percentage largely arises in intentional overlap and near scheduled transitions, while its improved run remained upright. Canter and Gallop additionally show persistent low reported force in selected scheduled legs, making them legitimate targets for controlled gait/stance investigation. These observations establish *where to test* and *what to log*; they do not yet identify a causal control defect.

**Repository integration:** Review this draft and companion script first; then add both files to `member7/ground-trot-failure-analysis` and update [PR #11](https://github.com/cty1118/go1_ctrl/pull/11). **No source-code change, commit, or push is part of this draft.**
