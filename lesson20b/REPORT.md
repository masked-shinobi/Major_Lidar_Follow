# Lesson 20B — Final independent benchmark implementation

**Original Hybrid V4 remains the primary research controller.** Its previously reproduced visible-restart and moving-obstacle collisions remain known limitations. Selective Safety cleared the historical replays and failed the tracking non-degradation gates. Both Lesson 20A.1 candidates were formally rejected. Their completed development batches contained 36 primary IR-SIM, 18 primary Gazebo and 54 secondary-checkpoint IR-SIM episodes, with 108/108 safe completions. Those development results remain separate from independent benchmark evidence. [Completed gates](../lesson20a1/gate-results.json) · [Historical evidence](EVIDENCE.md)

## Research freeze and comparison

Original Hybrid V4 combines the classical obstacle-aware controller, deterministic frozen SAC actor, original observer and recovery, and Safety Filter V4. The 50-dimensional actor input feeds residuals limited to ±0.10 m/s and ±0.30 rad/s. Commands stay within 0–0.60 m/s and ±1.50 rad/s. The protocol evaluates a 1.0 ± 0.20 m following band over 150 controls at 0.1 s. The architecture manifest identifies the exact checkpoint digests, archived source revision, code and world digests, dependencies and installed simulator geometry. [Architecture](ARCHITECTURE.md) · [Machine-readable freeze](freeze.json) · [Installed runtime versions](runtime-versions.txt) · [Vector architecture figure](publication/architecture.svg)

| Role | Configurations | Episodes |
|---|---|---:|
| Primary | Classical V4 with zero residual and Hybrid V4 actors 51000101, 51000102 and 51000103 | 240 |
| Secondary | Classical V5 with zero residual, Hybrid V5 51000101, Selective Safety 51000101 | 180 |

Each configuration uses the identical 30 admitted scenarios in IR-SIM and Gazebo Harmonic. The seed-42 actor remains archived. Standalone SAC Experiments B and C remain historical evidence with their published failures and separate observation, action and evaluation contracts. [Source index](EVIDENCE.md) · [Editable evidence matrix](evidence_matrix.csv)

## Independence and admission

Registration is frozen. The nominal shortlist contains five candidates per category, supported by ordered reserves and explicit reasons for all 88 nominal rejections. The historical independence inventory included 1,163 seed values, 1,352 unique explicit scenario fingerprints and 1,132 unique materialized geometries. No registered seed or complete parameter fingerprint matched that inventory. Legacy training resets with unrecorded realizations limit that comparison. [Admission design](ADMISSION.md) · [Nominal shortlist](nominal-shortlist.json) · [Full registration](registration.json) · [Historical parameter audit](independence-supplement.json)

**30/30 routes admitted and 420/420 follower episodes completed.** The benchmark includes 210 IR-SIM and 210 Gazebo episodes. One Gazebo episode ended at tick 90 after native contact. See the [generated results](artifacts/core/report/RESULTS.md) and [per-episode records](artifacts/core/report/episodes.csv). The queue reached its quotas after 62 decisions, including 32 nominal rejections. All 30 nominally eligible routes considered passed both target-only repeats. No physical failures occurred. The [trajectory audit](artifacts/core/admission/verified.json) checked 9,000 command pairs and recomputed the swept gaps. Minimum clearance was 0.161218 m nominally and 0.178701 m physically for the target, and 0.800000 m for the parked follower. Both bumper channels reported the positive control at tick 35. The remaining 154 entries were outside the required queue prefixes. [Final admission manifest](artifacts/core/admission/admitted.json) · [Per-repeat verification](artifacts/core/admission/verified_routes.csv) · [Manual batch plan](core-plan.log)

The initial registration, controller sources, thresholds and statistical plan remain frozen. The nested scene template retains a legacy seed field of 180001. The outer scenario seed drives generation and the IR-SIM reset. Gazebo consumes the materialized route. See [admission details](ADMISSION.md).

Target-only admission preserves the Lesson 20A.1 thresholds above 0.15 m nominal and 0.10 m physical. The trace retains initial and swept clearance, target and observer poses, contact messages, actual command echoes and synchronization diagnostics. An independent forced follower–target test verifies both chassis bumper routes. The gating step conditions the scientific population on executable target routes and may favor trajectories with greater clearance or more predictable motion. Every contact occurring after admission remains part of the follower benchmark.

## Statistical and publication outputs

The two confirmatory endpoints are scenario-level horizon-following differences for average Hybrid V4 versus matched Classical V4, one per simulator. The three seed-level contrasts are averaged within each scenario. The analysis uses 5,000 category-stratified paired bootstrap samples, with marginal 95% intervals and Bonferroni-adjusted 97.5% intervals for the two confirmatory effects. Report the effect in percentage points, relative gain, scenario sample SD and practical significance against +2 pp. Seed-specific estimates, across-seed variation, paired distance MAE, category estimates and alternative controller contrasts appear separately in the generated tables.

Safety is a separate endpoint family with Wilson intervals and paired safety discordance on transfer. The transfer analysis includes signed and absolute tracking and MAE differences, changes in the residual advantage, clearance, recovery, timing, resource use and matched world motion response. The protocol makes no formal simulator-equivalence claim. The figure selectors and censoring rules are registered. [Protocol](PROTOCOL.md) · [Residual-SAC learning curves](publication/historical_learning_curves.pdf) · [Standalone B and C curves](publication/historical_standalone_learning_curves.pdf)

The final report generates editable CSV, LaTeX tables and fourteen figures in SVG, PDF and 300 dpi PNG, plus a claim matrix tied to recorded evidence. Main outputs appear in **artifacts/core/report/** after all expected episode receipts verify. Trajectories, early terminations and error/interruption records remain individually accessible.

## Verification

- **71 targeted tests passed** in WSL, comprising 49 inherited adapter, controller and contact tests plus 13 offline admission audit tests and nine Lesson 20B tests for registration, bootstrap, contact attribution, resumption, publication and motion-response evidence. [Targeted tests](recheck-tests.log) · [Audit tests](route-tests.log)
- **238 historical tests passed** in the original Windows environment. The first Windows attempt reached 220 passes and hit 18 fixture permission errors in the default pytest temporary tree. A workspace-local pytest temporary directory resolved that issue. The archived WSL selection had 215 passes and six failures. The [current run](recheck-regression.log) recorded 202 outcomes before interruption. The [last two files](recheck-tail.log) yielded 25 passes and one failure. The seven overlapping tests are counted once. Both outcome sequences matched the archive. Three failures involve the Lesson 15A lock, one uses a Windows path and two involve numerical precision. The Windows count is historical. [Windows regression](windows-regression-final.log) · [WSL regression](wsl-regression.log)
- **9/9 safe smoke completions**, comprising all seven arms in IR-SIM and Classical V4 plus H4-101 in Gazebo. Each reached 150 ticks with zero native/swept contacts or boundary violations. The two separate admission runs had at least 0.638 m target clearance and 0.800 m parked-follower clearance. Both bumper routes reported the positive-control collision at tick 35. The maximum smoke controller call was 14.04 ms. One earlier smoke report exposed a pose-field mapping error in offline motion analysis. The archived attempt and its raw evidence remain available, and the corrected report generated successfully against the final smoke batch. [Smoke admission](artifacts/smoke/admission/admitted.json) · [Smoke results](artifacts/smoke/report/results.csv) · [Raw episode summaries](artifacts/smoke/report/episodes.csv)
- **Smoke replay** verified all nine saved episode receipts and replayed 1,350 detector frames through the corresponding frozen controllers. Commands and residuals matched exactly. Mode, recovery, intervention and unresolved indicators also matched. This check adds no independent episodes. [Replay evidence](artifacts/smoke/replay.json) · [Target-only audit](artifacts/smoke/admission/verified.json)
- **Historical integrity** was checked with the inherited 6,661-entry chain and the local baseline covering 2,212 tracked files and 4,312 files from Lessons 19D through 20A.1. The two counts have separate scope and may overlap other manifests. [Tracked SHA-256](history.sha256) · [Continuation SHA-256](continuations.sha256) · [Verification](historical-verification.log) · [Prior chain](prior-integrity.log)

The current SHA-256 verification covered all 6,524 entries in the two local historical manifests plus seven reporting inputs. [Exit status](recheck.log). The supplemental verification code and historical figure leave the preregistered runtime and reporting files unchanged. [Lesson 19F historical contact figure](publication/historical_contact.pdf)

To reproduce the targeted tests and smoke checks from the project root, run the following commands separately from the timed benchmark.

```bash
bash lesson20b/run.sh tests
bash lesson20b/check.sh tests
bash lesson20b/check.sh smoke
bash lesson20b/check.sh replay
```

## Manual execution

Run from Ubuntu 24.04 WSL2 in the existing ROS 2 Jazzy and Gazebo Harmonic environment. The launcher uses one simulator session at a time, local ROS discovery and isolated Gazebo transport partitions. Re-run the same stage after a technical interruption. Completed valid outcomes, including contact and early termination, are verified and skipped. Run the stages sequentially to preserve the intended resource measurements. Whole-loop deadline timing covers detection, control, stepping and telemetry collection before the current row is serialized. Active real-time factor also includes trace writing.

```bash
set -e
cd '/mnt/d/MAJOR PROJECT'
bash lesson20b/run.sh verify
sha256sum --quiet -c lesson20b/continuations.sha256 lesson20b/reporting.sha256 lesson20b/validation.sha256
bash lesson20b/run.sh admit --split core
bash lesson20b/check.sh core
bash lesson20b/run.sh plan --split core
bash lesson20b/run.sh ir --split core
bash lesson20b/run.sh gazebo --split core
bash lesson20b/run.sh report --split core
```

Budget roughly **2–2.5 hours** including fresh admission, or **1.75–2.25 hours after admission**. Smoke samples took about 24 s per admission repeat, 1.4 s per IR-SIM policy trial and 28 s per Gazebo policy trial. Smoke sizes project to roughly **190–300 MB** for raw traces and evidence. Reserve **1 GB** for exports and retained interrupted attempts. Reported timings depend on simulator startup, WSL loads and rendering. Smoke peak sampled process-tree RSS was about **1.1 GiB**.

## Limits of interpretation

Results will be conditional on 30 admitted scenarios and the frozen actors. Five scenarios per category and three train seeds constrain precision. Simulators share task parameters and differ in physics and motion response. Chassis sensors and swept sampled footprints cover only the monitored channels and contact geometries. Positive target-only clearance does not guarantee that the realized target path stays clear during interacting follower trials. Zero observations leave nonzero risk compatible with the data. Lesson 20B supports no physical deployment, novelty, or state-of-the-art claim.
