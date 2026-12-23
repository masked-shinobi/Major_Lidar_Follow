# Lesson 20A — Evidence-Based Hybrid Controller Optimization and Safety Refinement

*Autonomous Moving-Target Following Using Deep Reinforcement Learning*

**Decision. Retain Hybrid V4 as the research baseline and Hybrid V5 as the historical restart-safety reference. Neither Lesson 20A candidate passes the safety-first promotion gates.** The Tracking candidate improved following on the development sets but reproduced the historical moving-disk collision and the visible-restart collision. Safety V6 avoided the historical moving-disk collision and cleared both restart regressions, then introduced a follower–obstacle collision on a new Gazebo case. Further SAC training is premature.

The archived evaluation contains **90/90 IR-SIM development episodes, 25/25 targeted Gazebo development episodes and 36/36 secondary-checkpoint episodes**. The smoke, pilot and historical replays are reported separately. These are development findings. Independent Lesson 20B validation remains pending.

[Root-cause audit](ROOT_CAUSE.md) · [Mathematical architecture](ARCHITECTURE.md) · [Safety-first protocol](PROTOCOL.md) · [Configuration](config.json) · [Scenario manifest](development.json)

## Historical evidence and collision diagnosis

The corrected Lesson 19F production run recorded 240/240 episodes, 238 safe completions, zero execution errors, zero target contacts and zero boundary violations. The two unsafe episodes were Gazebo follower–obstacle collisions under Hybrid V4 and V5. Gazebo Hybrid V4 improved following over matched Classical V4 by 33.78 percentage points (pp), with a 95% paired bootstrap interval of [23.40, 44.36] pp. [Lesson 19F production report](../lesson19f/runs/full/REPORT.md)

| Lesson 19F Hybrid V4 | IR-SIM | Gazebo |
|---|---:|---:|
| Horizon following | 50.44% | 49.76% |
| Distance MAE | 0.2750 m | 0.2915 m |
| Safe completions | 30/30 | 29/30 |
| Interventions per episode | 20.30 | 18.30 |
| Mean controller time | 1.74 ms | 3.15 ms |

Both historical hybrids contacted disk0 at **tick 114 on `dynamic-4-F`**. Offline sensor replay reconstructed their decisions. Fresh Gazebo runs reproduced first native contact at 11.465 s and an independent swept gap of −0.624 mm. At tick 96, the command requested zero forward motion and +1.50 rad/s yaw, while world displacement implied +0.130 m/s and −1.189 rad/s. Positive forecast margins therefore depended on motion the follower did not realize. Plan feasibility alternated as obstacle tracking changed. By ticks 108–114 the follower was commanding stops while disk0 continued approaching at 0.19 m/s. The best sampled future gap in an optimistic escape check dropped from 0.298 m at tick 96 to 0.002 m at tick 113. These observations establish command-to-motion disagreement and late loss of clearance. The substep physics cause and exact point at which a feasible escape ceased to exist remain unverified.

At contact the nearest ray was 0.211 m at −97.7°, while the front sector read 1.777 m. The target was visible with zero observer inflation and no recovery. Classical commands of (0, 1.281) plus SAC residual (0.090, −0.065) proposed (0.090, 1.216) in m/s and rad/s. The shield rejected that command and executed (0, 0). At tick 108 the one-step forecast gap was 0.094 m versus a measured swept gap of 0.095 m, while the stopped plan had −0.519 m obstacle slack. The favorable one-step agreement coexisted with an unsafe continuation. [Tick traces and diagnostic methods](ROOT_CAUSE.md) · [V4 trace](hybrid_v4.csv) · [V5 trace](hybrid_v5.csv)

| Historical Gazebo replay arm | Steps | Min. follower gap (m) | Interventions | Unresolved | Outcome |
|---|---:|---:|---:|---:|---|
| Hybrid V4 | 114 | −0.000624 | 44 | 10 | Follower–disk contact |
| Hybrid V5 | 114 | −0.000624 | 44 | 10 | Follower–disk contact |
| Tracking | 114 | −0.000624 | 44 | 10 | Follower–disk contact |
| Safety V6 | 150 | 0.053606 | 78 | 14 | Horizon reached |

All four arms scored 0% following. V6 first yielded at tick 68, issued 14 yields in total and averaged 5.04 ms per controller call with a 14.46 ms p99. The challenger replay ran Tracking and V6, so its comparison file contains only an empty row because the paired summarizer requires a V4 or V5 reference in the same batch. In the Lesson 16B/C restart regressions, V5 and V6 cleared both historical worlds with minimum follower gaps of about 0.627 m and 0.215 m by world. V4 and Tracking cleared the hidden restart and collided at tick 81 on the visible restart. [Original replay means](runs/replay/means.csv) · [Original replay pairs](runs/replay/paired.csv) · [Challenger replay means](runs/challenge/means.csv) · [Challenger comparison file](runs/challenge/paired.csv) · [Restart regression](legacy.csv)

## Dominant tracking bottleneck

Hybrid V4 spent 222.5 executed seconds outside the following band in historical Gazebo, of which 220.6 s (99.1%) were too far and 1.9 s too close. In cases scoring below 20% following, all 99.6 executed missed seconds were too far and 71.6 s were open and aligned. On `empty-4-F` at ticks 41–150, the follower averaged 0.332 m/s commanded forward speed while the target averaged 0.338 m/s, even with a +0.947 mean normalized linear SAC residual. The final distance was 1.246 m. Insufficient sustained catch-up speed was the dominant tracking bottleneck. Saturation above 0.59 m/s occupied 50.9 missed seconds, which limits what a speed adjustment can recover under the existing velocity cap.

| Overlapping conditions within executed misses | IR-SIM (s) | Gazebo (s) | Gazebo cases below 20% (s) |
|---|---:|---:|---:|
| Outside band | 223.0 | 222.5 | 99.6 |
| Too far | 219.2 | 220.6 | 99.6 |
| Too close | 3.8 | 1.9 | 0.0 |
| Target hidden | 15.2 | 20.1 | 10.5 |
| Obstacle avoidance proxy | 34.9 | 31.3 | 11.5 |
| Safety intervention | 41.6 | 37.3 | 12.1 |
| Unresolved safety decision | 3.8 | 4.3 | 1.0 |
| Observer recovery and confirmation | 16.6 | 21.5 | 10.9 |
| Angular command reversal proxy | 4.5 | 3.9 | 1.2 |
| Ineffective motion proxy | 7.2 | 11.9 | 8.3 |
| Open and aligned | 159.1 | 157.3 | 71.6 |

The audit classified all 65 historical flags by observed mechanism. There were 29 unresolved-only episodes, 21 unstable-only, six unresolved and unstable, four unconfirmed-only, three with unconfirmed and unstable events across distinct losses, and two with collision and unresolved decisions. Recovery events retain individual stabilization times and censor reasons. Wheel-to-world disagreement averaged 0.223 m for historical Gazebo V4, with a descriptive correlation of −0.141 against following. Wheel position was logged outside the controller feedback path. Shared motion disturbances remain plausible, and the investigation found no verified integration defect to correct. [All 65 flags](flags.csv) · [All 240 episode condition records](conditions.csv) · [Recovery and odometry definitions](ROOT_CAUSE.md)

## Implemented ablations and rationale

- **Tracking** adds a bounded, independently screened forward-speed proposal on top of Hybrid V4. For target position *p*, range *d*, bearing θ and estimated target velocity *uₜ*, the local range-rate model is *ḋ ≈ pᵀuₜ/d − v cos θ*. The proposal targets *ḋ = −0.8(d − 1)* and adds at most 0.10 m/s under the original 0.6 m/s bound. It requires confirmed visibility, small bearing, open clearance and no recovery or existing intervention. The existing safety checks must accept the revised command.
- **Safety V6** inherits V5 and propagates approaching obstacle tracks against the selected constant-command arc for 30 ticks. It tests separation against the two footprints, fixed padding, track uncertainty growth, a measured-motion allowance and a relative sampling allowance. It substitutes a stop only when the inherited filter accepts the stopped plan. This is a predictive yield heuristic. Braking dynamics and recursive escape feasibility remain unverified.
- The actor stays frozen with a 50-dimensional observation, residual bounds of ±0.10 m/s and ±0.30 rad/s, and final action limits of 0–0.6 m/s and ±1.5 rad/s. Robot parameters, following objective, recovery logic and historical implementations are preserved. The evidence supported isolated tracking and safety tests. Adaptive residual scaling, new recovery logic, odometry correction and a combined candidate were deferred. [Equations and thresholds](ARCHITECTURE.md)

## Development results

The primary development seed was **51000101**. The objective was 1.0 ± 0.20 m for 150 steps at 0.1 s per step. The horizon score counts missed steps after early termination against the 150-step denominator. Executed following, MAE and RMSE use completed steps. Safety uses the common first-event termination rules, the corrected Gazebo contact bridge and independent swept geometry. Development used fresh command schedules and case identifiers with inherited scenario templates. The schedules passed the inherited nominal scenario validator. The observed Gazebo target contact below shows a limit of nominal validation.

Paired comparisons resample whole within-simulator scenario differences 5,000 times and report percentile 95% intervals. The development scenarios informed optimization. Their small paired intervals describe these sets and cannot establish statistical equivalence or independent generalization.

| Simulator and arm | Safe | Horizon % | Executed % | MAE (m) | RMSE (m) | Interventions | Unresolved | Controller mean / mean episode p99 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| IR-SIM Classical V4 | 17/18 | 13.15 | 13.91 | 0.3420 | 0.3944 | 17.11 | 1.50 | 1.72 / 5.02 |
| IR-SIM Hybrid V4 | 18/18 | 47.11 | 47.11 | 0.2725 | 0.3412 | 23.06 | 1.17 | 2.71 / 6.93 |
| IR-SIM Hybrid V5 | 18/18 | 46.26 | 46.26 | 0.2883 | 0.3601 | 26.22 | 1.17 | 2.76 / 6.82 |
| IR-SIM Tracking | 18/18 | 48.59 | 48.59 | 0.2637 | 0.3374 | 22.94 | 1.17 | 2.88 / 6.39 |
| IR-SIM Safety V6 | 18/18 | 43.56 | 43.56 | 0.2938 | 0.3635 | 28.22 | 1.06 | 2.88 / 8.01 |
| Gazebo Classical V4 | 4/5 | 18.93 | 23.02 | 0.4327 | 0.5519 | 25.80 | 2.00 | 2.07 / 4.44 |
| Gazebo Hybrid V4 | 4/5 | 29.07 | 34.32 | 0.3978 | 0.5120 | 32.20 | 4.20 | 3.36 / 7.60 |
| Gazebo Hybrid V5 | 4/5 | 29.07 | 34.32 | 0.3979 | 0.5122 | 38.60 | 4.20 | 3.39 / 7.28 |
| Gazebo Tracking | 4/5 | 34.53 | 39.98 | 0.3346 | 0.4365 | 39.00 | 4.40 | 3.60 / 6.33 |
| Gazebo Safety V6 | 3/5 | 22.27 | 27.67 | 0.3795 | 0.4685 | 43.00 | 7.40 | 3.58 / 7.16 |

Interventions and unresolved counts are means per episode. All development arms stayed below 10 ms mean controller time, with zero boundary violations and zero execution errors in the completed records. Neither candidate met the Gazebo targets for following, MAE, safe completion or intervention count.

| Paired candidate minus reference | IR-SIM following (pp) | Gazebo following (pp) | IR-SIM MAE (m) | Gazebo MAE (m) |
|---|---:|---:|---:|---:|
| Tracking − Hybrid V4 | +1.48 [0.19, 3.41] | +5.47 [0.67, 12.93] | −0.0088 [−0.0137, −0.0045] | −0.0632 [−0.1813, −0.0025] |
| Safety V6 − Hybrid V4 | −3.56 [−8.96, 0.15] | −6.80 [−16.93, 0.00] | +0.0212 [0.0016, 0.0471] | −0.0183 [−0.0896, 0.0348] |
| Safety V6 − Hybrid V5 | −2.70 [−8.04, 0.59] | −6.80 [−16.93, 0.00] | +0.0054 [−0.0011, 0.0163] | −0.0184 [−0.0899, 0.0348] |

[IR-SIM means](runs/ir/means.csv) · [IR-SIM paired comparisons](runs/ir/paired.csv) · [Gazebo means](runs/gazebo/means.csv) · [Gazebo paired comparisons](runs/gazebo/paired.csv)

The largest IR-SIM tracking gain was in multiple-obstacle cases (+5.33 pp). In the two Gazebo dynamic cases, Tracking gained 10.00 pp and V6 lost 17.00 pp. Both challengers matched V4 on empty and single-obstacle IR-SIM cases by horizon score. Category results are descriptive, with three scenarios per IR-SIM category and one or two per Gazebo category.

### Contact ownership and recovery

- **IR-SIM `dev-varied-2`, Classical V4.** Follower–target contact at tick 85. Both ownership flags and swept geometry recorded it. The minimum signed gap was −13.21 mm.
- **Gazebo `dev-occlusion-2`, all five arms.** Target–disk2 contact at tick 61, with first native contact at 6.125 s and a swept gap of −1.59 mm. This accounts for five unsafe episodes. All five kept a positive follower clearance in that scenario.
- **Gazebo `dev-dynamic-0`, Safety V6.** Follower–disk0 contact at tick 145, with first native contact at 14.530 s and a swept gap of −0.622 mm. This was a new unsafe matched case for V6 and independently rules out promotion.

Every target-loss event in the development batches reached confirmed reacquisition. In IR-SIM every arm had five losses. Four stabilized in each hybrid arm, and all five Classical episodes were censored before stability. In Gazebo, Hybrid V4 and V5 each stabilized one of two losses. Tracking and V6 each stabilized their one loss. Classical reacquired once and was censored before stabilization. In the completed Gazebo runs, Tracking raised the mean successive linear command change from 0.0385 to 0.0552 m/s and the angular change from 0.2000 to 0.2094 rad/s relative to V4. It also raised unresolved decisions from 4.20 to 4.40 per episode. Across Gazebo arms, active inference means were 1.02–1.14 ms for the hybrids, active-loop real-time factors were 0.57–0.63, sampled mean process-tree CPU was 126–137%, and mean sampled peak RSS was about 1.08–1.09 GiB. The linked outputs include follower and all-body clearance, category-specific results, intervention percentages, censor reasons, and inference and controller tail latencies.

[IR-SIM failures](runs/ir/failures.json) · [IR-SIM categories](runs/ir/categories.csv) · [Gazebo failures](runs/gazebo/failures.json) · [Gazebo categories](runs/gazebo/categories.csv)

### Smoke, pilot and seed checks

All 15 exploratory IR-SIM smoke episodes completed without contacts, boundary violations or unresolved decisions. Following was 20.89% for Classical V4, 41.33% for Hybrid V4 and V5, 41.78% for Tracking and 27.33% for V6. Tracking gained +0.44 pp [0.00, 1.33], and V6 lost −14.00 pp [−42.00, 0.00] against V4. Each interval uses three matched cases. Smoke scenarios overlap development and do not add independent evidence. [Smoke means](runs/smoke/means.csv) · [Smoke paired comparisons](runs/smoke/paired.csv)

The one-case Gazebo `dev-dynamic-2` pilot was contact-free under both arms. V4 and V6 scored 70.67% and 41.33% following, with MAE of 0.2312 and 0.2798 m and 39 and 54 interventions, respectively. The following difference was −29.33 pp, with one pair and no estimated interval. [Pilot means](runs/pilot/means.csv) · [Pilot paired comparisons](runs/pilot/paired.csv)

All four frozen checkpoints passed open-loop action-limit checks. In the closed-loop secondary-checkpoint subset, all 36 IR-SIM episodes completed safely with no contacts or boundary violations. Each seed used three matched cases and four hybrid arms. All recorded losses reacquired and stabilized. V6 added one unresolved tick at tick 81 on `dev-dynamic-2` under seed 51000102.

| Secondary checkpoint | V4 following % | Tracking − V4 (pp, 95% interval) | V6 − V4 (pp, 95% interval) |
|---|---:|---:|---:|
| 42 | 40.67 | 0.00 [0.00, 0.00] | −5.11 [−15.33, 0.00] |
| 51000102 | 40.44 | +0.22 [0.00, 0.67] | +0.44 [−0.67, 2.00] |
| 51000103 | 40.44 | 0.00 [0.00, 0.00] | −0.67 [−2.00, 0.00] |

Tracking showed little or no following gain on the secondary cases. V6 changed direction across checkpoints. Three cases per seed and IR-SIM-only secondary exposure limit the robustness conclusions. [Open-loop compatibility](compatibility.csv) · [Seed means](runs/seeds/means.csv) · [Seed paired comparisons](runs/seeds/paired.csv) · [Seed failures](runs/seeds/failures.json)

## Verification, integrity and remaining work

- The targeted suite passed all 39 tests again during report verification, including the ROS adapter suite in the Linux workspace with generated SDFs. The archived broader suite recorded 215 passes and six failures. Three lock comparisons used Windows versus WSL source paths with matching file contents. One multiseed test still used a Windows path, one numeric replay exceeded its tolerance by 0.72 × 10⁻⁶, and one radius check compared 0.4000000000000001 with 0.4. Two notebook-dependent modules were excluded because the Linux environment lacks `nbformat`. [Targeted tests](tests.log) · [Broader regression](regression.log) · [Path and replay checks](checks.log)
- A fresh SHA-256 verification passed for 6,013 project files, one hidden notebook checkpoint and 49 Linux archive files. The manifests verify preservation relative to the local starting snapshot. The original actor loader checked all four checkpoint digests. All 344 episode records and traces matched their batch manifests during report verification. An independent recalculation from the episode CSVs reproduced 1,258 paired rows across smoke, pilot, IR-SIM, Gazebo and secondary seeds. [Archived historical verification](verify.log) · [Project manifest](history.sha256) · [Hidden notebook manifest](hidden.sha256) · [Linux archive manifest](archive.sha256)
- The interrupted Gazebo startup was archived. The production launcher uses a per-attempt transport partition and waits for a world-control acknowledgement before issuing the first multi-step request. The scratch investigation identified a startup race that could reproduce the original exception. The specific cause of the original timeout remains unverified. The completed Gazebo summaries include the valid records from before and after the resume. [Gazebo startup and resume investigation](GAZEBO_RESUME.md)
- **SAC retraining is scientifically premature.** The historical evidence implicates catch-up speed and predicted-motion disagreement. The development ablations show tracking gains with the frozen actor and a safety regression from V6. No result isolates the SAC policy as the primary limiting component. Lesson 20B independent validation, Lesson 21 paper preparation and Lesson 22 airport simulation remain outside these results.

![Historical clearance and motion diagnostic](diagnostics.png)

[Historical diagnostic PDF](diagnostics.pdf) · [Smoke PNG](runs/smoke/paired.png) · [Smoke PDF](runs/smoke/paired.pdf) · [IR-SIM PNG](runs/ir/paired.png) · [IR-SIM PDF](runs/ir/paired.pdf) · [Gazebo PNG](runs/gazebo/paired.png) · [Gazebo PDF](runs/gazebo/paired.pdf) · [Seed PNG](runs/seeds/paired.png) · [Seed PDF](runs/seeds/paired.pdf)

## Manual execution

Run from WSL with the existing `~/major_robot_ws` environment. The launcher sources the ROS workspace and uses its Python 3.12 environment. Diagnostic and evaluation commands use the corresponding run folders. Use an independent project copy with fresh Lesson 20A run folders for a clean replication.

```bash
cd '/mnt/d/MAJOR PROJECT'
bash lesson20a/run.sh verify
bash lesson20a/run.sh tests
bash lesson20a/run.sh regression
bash lesson20a/run.sh design
bash lesson20a/run.sh audit
bash lesson20a/run.sh checks
bash lesson20a/run.sh legacy
bash lesson20a/run.sh compatibility
bash lesson20a/run.sh replay
bash lesson20a/run.sh challenge
bash lesson20a/run.sh smoke
bash lesson20a/run.sh pilot
bash lesson20a/run.sh gazebo-plan
```

Full development commands below resume the fixed batches and skip completed valid episodes. The original laptop budget was **15–25 minutes** for a fresh serial pass of 90 IR-SIM, 25 Gazebo and 36 secondary-seed episodes, with up to 30 minutes under load and separate time for integrity verification. The recorded per-episode elapsed times sum to about 14 minutes 10 seconds across those three batches. That sum excludes launcher overhead and interruptions.

```bash
cd '/mnt/d/MAJOR PROJECT'
bash lesson20a/run.sh ir
bash lesson20a/run.sh gazebo
bash lesson20a/run.sh seeds
```
