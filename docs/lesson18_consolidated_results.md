# Autonomous Moving-Target Following Using Deep Reinforcement Learning

## Consolidated results and handover

**Project** D:\MAJOR PROJECT  
**Python** D:\MAJOR PROJECT\.venv\Scripts\python.exe  
**Jupyter kernel** Major Project - AI ML  
**Latest completed checkpoint** Lesson 18, Notebook 23 training and Notebook 24 production evaluation.

**Outcome.** Experiment C completed and failed its acceptance gate. The project continued with a classical obstacle-aware controller and residual SAC. In Lesson 18, the three new residual SAC actors with V5 achieved **67.90% mean horizon following** against **43.77%** for matched classical V5. The paired gain was **24.13 percentage points** (95% bootstrap CI **19.52 to 28.85**). All three new actors completed all 60 held-out scenarios under either filter with zero observed physical collisions and boundary violations.

## 1. Lesson 14G6 Experiment C

Notebook 11 completed fresh CPU training for 100,000 transitions using seed 42 and mixed Worlds 05–07. It used tracking decay 0.5, physical termination penalty 100 and target-loss penalty 250. All ten 10k-spaced checkpoints were saved and evaluated on three fixed maps with deterministic actions, seed 42 and a 150-step horizon. The archived selection lists zero eligible checkpoints.

| Acceptance criterion | C at 50k, four of six criteria met | C at 80k, highest mean following |
|---|---:|---:|
| Complete all three worlds | 3/3, pass | 3/3, pass |
| Zero unsafe episodes | 0, pass | 0, pass |
| Mean following ≥33.33% | 21.78%, fail | 22.22%, fail |
| Mean distance MAE <1.103 m | 1.09869 m, pass | 1.61636 m, fail |
| Positive following in World 06 | 42.00%, pass | 0.00%, fail |
| Positive following in World 07 | 0.00%, fail | 0.00%, fail |

All ten C checkpoints missed the 33.33% threshold and recorded 0% following in World 07. At 60k, C had 0/3 completions, 3 unsafe episodes, 0% following and 2.51240 m MAE. At 100k, C had 3/3 completions, zero unsafe episodes, 17.56% following, 1.53617 m MAE and zero following in both obstacle worlds.

| Fixed-world reference | Mean following | Mean distance MAE | Completed | Unsafe |
|---|---:|---:|---:|---:|
| Classical obstacle-aware | 44.00% | 0.38122 m | 3/3 | 0 |
| V3 recovery | 33.33% | 1.10277 m | 3/3 | 0 |
| Experiment B at 60k | 22.67% | 0.99773 m | 3/3 | 0 |

The failure triggered Lesson 14G7. Notebook 12 provisionally selected the seed-42 hybrid at 80k, with 68.89% following, 0.28600 m MAE, 3/3 completions and zero unsafe episodes on the fixed maps. Subsequent notebooks covered randomized and dynamic scenarios, predictive filtering, occlusion recovery and component ablation before Lesson 18. The Lesson 18 comparisons use a separate suite and matched classical baselines.

[Experiment C report](../results/metrics/sac_v4_combined_20261219_190555_e3ad56ec/experimental_report.txt) · [Checkpoint acceptance](../results/metrics/sac_v4_combined_20261219_190555_e3ad56ec/acceptance.csv) · [Hybrid branch report](../results/metrics/hybrid_residual_20261219_201427_d44b5d48/experimental_report.txt)

## 2. Notebook 23 production training

Three independently initialized residual SAC actors trained sequentially on CPU with the archived hybrid recipe. The residual adjusts the classical command by up to 0.10 m/s and 0.30 rad/s. Training sampled Worlds 05–07 with the original local residual shield. Predictive filters V4 and V5 were applied during Notebook 24 evaluation. Each seed retained all eight scheduled checkpoints from 10k through 80k, and the analysis used all three fixed-budget 80k models.

| Training seed | Transitions | Gradient updates | Recorded wall time |
|---|---:|---:|---:|
| 51000101 | 80,000 | 19,750 | 818.77 s |
| 51000102 | 80,000 | 19,750 | 814.59 s |
| 51000103 | 80,000 | 19,750 | 830.19 s |

[Notebook 23](../notebooks/05_robot_simulation/23_multiseed_training.ipynb) · [Production training report](../models/lesson18/production_79a4f98456/experimental_report.txt) · [Registered protocol](multiseed_experimental_protocol.md)

## 3. Notebook 24 paired production evaluation

The same 60 held-out scenarios were run for five actors (classical, historical seed 42 and three new residual seeds) crossed with predictive filters V4 and V5, yielding 600 episodes. The suite contained ten scenarios each for empty, single static, multiple static, dynamic, varied target motion and occlusion. Horizon following measures the percentage of 150 planned ticks within 0.20 m of the desired 1 m distance, with missing ticks counted as failures. Distance MAE measures absolute error from the 1 m reference.

| Policy | V4 following | V4 MAE | V4 safe completions | V5 following | V5 MAE | V5 safe completions |
|---|---:|---:|---:|---:|---:|---:|
| Classical | 44.42% | 0.34515 m | 60/60 | 43.77% | 0.35354 m | 60/60 |
| Historical seed 42 | 69.21% | 0.30235 m | 59/60 | 68.28% | 0.31081 m | 59/60 |
| 51000101 | 68.33% | 0.30957 m | 60/60 | 67.13% | 0.32203 m | 60/60 |
| 51000102 | 69.97% | 0.29516 m | 60/60 | 68.38% | 0.30385 m | 60/60 |
| 51000103 | 69.66% | 0.30754 m | 60/60 | 68.18% | 0.31838 m | 60/60 |
| New-seed aggregate | **69.32%** | **0.30409 m** | **180/180** | **67.90%** | **0.31475 m** | **180/180** |

- **Primary comparison.** New residual V5 improved horizon following by **24.13 pp** (95% CI **19.52 to 28.85 pp**). The lower bound exceeded the registered +2 pp practical threshold. Each seed improved (+23.37, +24.61 and +24.41 pp). The analysis averaged the three paired differences within each world and used 5,000 bootstrap resamples of worlds stratified by category. The interval is conditional on the three training seeds. New V5 following ranged from 67.13% to 68.38% (sample SD 0.67 pp), with historical V5 at 68.28% as a descriptive reference.
- **Classical V5 comparison.** New residual V5 had 0.03879 m lower MAE (95% CI 0.02982 to 0.04816 m lower) and 0.03268 m lower mean episode-minimum clearance (95% CI 0.02239 to 0.04216 m lower). It averaged 17.44 filter interventions per episode versus 14.20 for classical V5, and 15.13 ms wall time per tick versus 12.55 ms on this host.
- **V5 relative to V4.** The exploratory comparison on the same three new actors found 1.42 pp lower following (95% CI 0.34 to 2.95 pp lower), 0.01066 m higher MAE (95% CI 0.00392 to 0.01970 m higher) and 0.01371 m higher mean episode-minimum clearance (95% CI 0.00421 to 0.02482 m higher).
- **Safety and coverage.** All new seeds met the observed safety rule with both filters. The historical actor collided with a moving obstacle in scenario dynamic_07 at tick 38 under each filter. There were zero boundary violations across all 600 episodes. New residual V5 exceeded classical V5 in each category mean. Occlusion had the lowest new V5 following, 48.51% versus 30.27% for classical V5. These category comparisons are descriptive.

[Notebook 24](../notebooks/05_robot_simulation/24_multiseed_final_evaluation.ipynb) · [Production evaluation report](../results/metrics/target_occlusion_multiseed_49e900b49b3d/experimental_report.txt) · [Episode data](../results/metrics/target_occlusion_multiseed_49e900b49b3d/episodes.csv) · [Paired comparisons](../results/metrics/target_occlusion_multiseed_49e900b49b3d/paired_comparisons.csv) · [Failure records](../results/metrics/target_occlusion_multiseed_49e900b49b3d/failures.csv)

## 4. Continuation from Lesson 18

The verified conclusion is that residual SAC improved simulated target following over the matched classical controller across the three new seeds. V5 increased mean episode-minimum clearance compared with V4 while reducing following and increasing distance error. Three seeds and 60 scenarios limit generalization, and the 180 new-policy episodes per filter share the same 60 scenarios. Physical safety and filter promotion remain unvalidated.

Use the production training artifacts in models/lesson18/production_79a4f98456 and evaluation artifacts in results/metrics/target_occlusion_multiseed_49e900b49b3d. This audit used saved notebook outputs and artifacts, verified checkpoint presence and the four evaluated model hashes, recomputed the six C criteria, checked complete episode pairings and reproduced the saved Lesson 18 bootstrap analysis. Training and simulator evaluation were left as completed. Any further experiment starts from the completed Lesson 18 checkpoint.

