# Lesson 20A.1 — Targeted Adaptive Tracking and Selective Predictive Safety Refinement

**Retain Hybrid V4 as the research baseline.** Adaptive Tracking reproduced both historical collision classes. Selective Safety cleared both Gazebo crossings and the restart regressions, with a 10 pp tracking loss in the IR-SIM smoke. The baseline retains its documented restart and moving-obstacle limitations. Full development evaluation remains reserved for manual execution.

[Candidate mathematics](ARCHITECTURE.md) · [Registered acceptance criteria](PROTOCOL.md) · [Fresh design and all nominal rejections](development.json)

The archived 151-episode Lesson 20A experiment found +1.48 pp IR-SIM and +5.47 pp Gazebo following for Tracking relative to V4. Tracking reproduced both historical collision classes. Safety V6 resolved those archived collisions and introduced a new contact on `dev-dynamic-0`. Those results inform the bounded ablations below. [Lesson 20A report](../lesson20a/REPORT.md)

## Tracking feasibility

The audit read production and completed Lesson 20A development, secondary-seed, smoke, pilot, replay and challenge traces. For each tick, it projects the measured target and follower displacements over 0.1 s onto the **pre-step** line of sight. The difference gives realized radial closure. Nominal commanded closure is `v c − u_r`, where `c` is the cosine of the bearing and `u_r` is the target radial motion. Projected available closure is `0.60 max(0, c) − u_r`, and optimistic aligned closure is `0.60 − u_r`. The classifier compares the excess above 1.20 m with the positive closure rate multiplied by the remaining **scheduled** episode time, including the measured tick. The classical command was reconstructed from the original visible frame and is zero in observer recovery. SAC values are the proposed physical contributions before saturation and shielding.

| Hybrid V4 pre-step too-far ticks | Time (s) | Target radial (m/s) | Classical (m/s) | SAC (m/s) | Executed (m/s) | Realized forward (m/s) | Bearing cosine | Projected max closure (m/s) | Realized closure (m/s) | At ≥0.59 m/s | Remaining (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Production IR-SIM | 221.2 | 0.275 | 0.321 | +0.079 | 0.400 | 0.400 | 0.943 | 0.293 | 0.103 | 23.2% | 9.62 |
| Production Gazebo | 222.7 | 0.275 | 0.318 | +0.077 | 0.392 | 0.385 | 0.950 | 0.296 | 0.096 | 23.2% | 9.63 |
| Lesson 20A development IR-SIM | 134.6 | 0.277 | 0.325 | +0.081 | 0.397 | 0.397 | 0.953 | 0.299 | 0.109 | 20.9% | 9.42 |
| Lesson 20A development Gazebo | 40.0 | 0.268 | 0.318 | +0.073 | 0.369 | 0.343 | 0.923 | 0.288 | 0.065 | 24.8% | 8.97 |

Production Gazebo classifications put 141.8 s in potentially recoverable open/aligned conditions, 42.4 s under geometry or shield restrictions, 21.2 s under visibility or confirmation restrictions, 16.8 s under poor alignment, and 0.5 s under the optimistic speed/time limit at the current radial rate. The analogous IR-SIM totals were 142.8, 44.2, 16.3, 15.8 and 2.1 s. These are mutually exclusive, in classifier priority order, and count executed **pre-step** observations. Lesson 20A's post-step miss totals use a different sample point. The open/aligned designation is a potential recovery screen. Visibility, the closing rate and obstacle clearance can change in subsequent ticks, and the 0.85 m scan threshold and shield status are geometry proxies.

On production Gazebo `empty-4-F`, ticks 41–150, the target moved radially outward at 0.327 m/s (speed magnitude about 0.338 m/s). The classical term was 0.237 m/s, SAC added 0.095 m/s, and the commanded and realized forward speeds were both 0.332 m/s. Mean alignment was 0.996 and realized radial closure was only 0.0035 m/s. The capped trajectory had 0.271 m/s mean projected closure with 5.55 s mean scheduled time remaining. This is direct evidence of sustained command-limited catch-up in an open case under the original cap. Saturated ticks, poor alignment, censored measurements and restricted geometry explain why the same refinement cannot recover every miss.

[Tick audit](tracking-ticks.csv.gz) · [Grouped audit](tracking-summary.csv)

## Crossing and stop continuation

On historical `dynamic-4-F`, tick 96, V4 requested 0 m/s and +1.50 rad/s, while world displacement indicated +0.130 m/s and −1.189 rad/s. The positive forecast margin then depended on a motion the follower did not realize. By tick 108, the one-step disk gap agreed within about 1 mm while the stopped-plan slack was already −0.519 m. The disk continued toward the follower until native and swept contact at tick 114.

On V6's Lesson 20A `dev-dynamic-0` failure, there were 18 yields, the last at tick 123, and 17 unresolved decisions starting at tick 126. At tick 130 the gap was 0.272 m. Ticks 140–145 commanded zero translation and yaw, but disk0 continued closing at roughly 0.19 m/s. Clearance fell from 0.0806 m at tick 140 to 0.00462 m at 144 and −0.000622 m at 145. Restart and recovery were inactive. The measured V4 trajectory in the matched run remained clear at tick 145 (0.499 m) despite substantial yaw and translation response error. The different histories do not identify a single causal yield tick or prove that a safe late escape existed. The selective candidate uses measured twist in its transient rollout, screens stopping and moving escapes, and logs when its finite library cannot supply a witness.

[Archived crossing audit](../lesson20a/ROOT_CAUSE.md) · [V6 contact and decision trace](../lesson20a/runs/gazebo/51000101_dev-dynamic-0_hybrid_v6_Gazebo/trace.jsonl)

## Target-only scenario feasibility

The nominal target route on archived `dev-occlusion-2` cleared obstacles and walls by at least **0.2053 m**. With the same target commands and an isolated stationary follower, Gazebo reproduced target–disk2 native contact at **6.125 s**, tick **61**, and −1.587 mm independent swept clearance. The sampled target pose was identical at every tick to the archived Hybrid V4 target path. The parked follower stayed clear.

The main discrepancy accumulated in the 2.5 s stopped-turn segment. At tick 55, nominal yaw was −2.844 rad and physical yaw was +1.753 rad, a wrapped deficit of 1.685 rad. At tick 56, the target still rotated at 0.656 rad/s under a zero yaw command. At tick 60 the target realized the requested 0.28 m/s but traveled along the wrong heading, with just 4.38 mm of disk clearance. Measured endpoint position was 0.468 m from nominal at tick 61. The nominal Euler route assumed immediate translation and rotation response. The physical replay establishes integrated turn under-response and restart carryover, with the precise wheel/contact dynamics still unisolated.

The registered admission procedure uses nominal swept clearance before any physical trial, then two isolated target-only Gazebo runs before any full comparison. It requires horizon completion, finite synchronized poses, target and parked-follower clearance above 0.10 m, and zero native contact. Six generated nominal routes passed the 0.15 m nominal threshold and 61 rejected draws retain their layouts, commands and reasons. The archived occlusion case is explicitly rejected by the physical criterion. Its original five controller results are preserved. This procedure is ready for reuse in Lesson 20B.

[Independent physical trace](feasibility/dev-occlusion-2-1/trace.jsonl) · [Contact record](feasibility/dev-occlusion-2-1/result.json) · [Nominal and measured pose comparison](target-discrepancy.csv)

## Historical regression and integrity

The original Windows virtual environment ran the complete historical `tests` suite with **238 passed**. In Ubuntu/WSL, the comparable broad test command reproduced **215 passed, six failed**, with two notebook-dependent modules excluded because this environment lacks `nbformat`. Both excluded modules ran in the Windows suite. No numerical tolerance was changed.

| WSL failure | Cause or reproduced difference |
|---|---|
| `test_architecture_ablation.py::test_checkpoint_contract` | Lesson 15A source lock uses Windows paths. The content digests match after translating the path dialect. |
| `test_occlusion_refinement.py::test_audit_and_frozen_archive` | Same source-lock path discrepancy. |
| `test_target_occlusion.py::test_frozen_smoke_report` | Same source-lock path discrepancy. |
| `test_multiseed_validation.py::test_reference` | A Windows relative path is treated as a single Linux filename. |
| `test_dynamic_environment_evaluation.py::test_fixed_and_frozen` | Replayed common reward differs by 1.71923 × 10⁻⁶, exceeding the original 1 × 10⁻⁶ absolute tolerance. |
| `test_moving_target_following_env_v3.py::test_world_configuration_and_observation[world2-layout2]` | Exact equality compares 0.4000000000000001 with 0.4. |

The unadapted targeted WSL attempt hit 19 checkpoint-path failures because the inherited loader used the POSIX basename operation on a Windows path stored in the manifest. The Lesson 20A.1 path adapter verifies the full archived path suffix, seed, training steps and SHA-256 before using the original model loader. With this scoped adapter, **49 targeted tests passed**, including original adapter parity and the new action, censoring and stop-continuation tests. These outcomes isolate platform path and numeric differences in the historical suite. The physical collision and tracking comparisons provide the behavioral evidence.

The SHA-256 verification covers 598 Lesson 20A files in addition to the inherited manifests for 6,013 project files, one hidden notebook checkpoint and 49 Linux archive files. All 344 original Lesson 20A episode and trace digests also match their per-batch manifests. Batch manifests pin the candidate, feasibility tool, preregistration, frozen model digests and scenario inputs. Each completed episode records the digests of its episode JSON and trace. Aborted backend runs are archived before retry; contact and other completed unsafe outcomes remain final records.

[Windows tests](windows.log) · [WSL tests](wsl-regression.log) · [Targeted tests](tests.log) · [SHA-256 verification log](integrity.log) · [Lesson 20A manifest](lesson20a.sha256) · [Original batch evidence verification](evidence-verification.log) · [Runtime environment](environment.log)

## Historical restart and checkpoint checks

The restart matrix ran both archived worlds with every arm and all four checkpoints (48 runs). Selective Safety cleared all eight matched restart trials with minimum gap 0.2153 m. It reproduced V5 clearance on both archived restart worlds with seed 42. Adaptive Tracking reproduced the V4 and Lesson 20A Tracking contact at tick 81 in visible `stop_resume_017` under checkpoint 42, with −5.83 mm swept clearance. All three Lesson 18 seeds cleared both restart worlds with Adaptive Tracking. The historical checkpoint remains a mandatory regression because it reproduced the original failure.

The frozen-actor open-loop contract passed 450 frames for every arm and each checkpoint across three archived cases. The adaptive arm modified 4, 5 and 4 commands on the three Lesson 18 checkpoints and 9 on checkpoint 42. The selective arm overrode 20, 22, 21 and 21 respectively. These are conditional sensor replays. The manual evaluation includes separate closed-loop checkpoint groups.

[Restart outcomes](legacy-51000101-51000102-51000103-42.csv) · [All-seed action contract](compatibility.csv)

## IR-SIM smoke

Both fresh smoke scenarios completed the independent admission probes twice. The target minimum swept clearance was 2.081 m on `fresh-empty-1` and 0.150 m on `fresh-dynamic-1`. The first dynamic repeat attempt with run index 2 timed out waiting for the first command echo. The retry completed and the aborted attempt remains archived.

All 12 controller runs reached the horizon, with zero contacts, boundary violations or unresolved decisions. Every measured controller call stayed under 27 ms. Scores below are means over the same two cases. Adaptive Tracking computed 219 requests. Of these, 18 were within 0.01 m/s of V4 and all 201 material requests were rejected by the independent safety checks, leaving the V4 smoke trajectories unchanged. Every material request triggered a horizon LiDAR rejection, including 6 with an additional obstacle forecast rejection. The separate short-horizon check accepted those requests. The inherited horizon check retains target returns, which explains the rejections in the empty case. [Reconstructed screening reasons](adaptive-screen.log) Selective Safety overrode 47 dynamic-case decisions and blocked five. The average follower clearance increased by 0.020 m, while following fell 10 pp and interventions increased 5.5 per episode. Those unfavorable smoke effects exceed the registered margins and give no basis for promotion. The full paired non-degradation comparison remains manual.

| Arm | Horizon following | MAE (m) | Interventions/episode |
|---|---:|---:|---:|
| Hybrid V4 | 77.00% | 0.2193 | 29.0 |
| Hybrid V5 | 77.00% | 0.2193 | 29.0 |
| Lesson 20A Tracking | 77.33% | 0.2000 | 30.5 |
| Safety V6 | 70.00% | 0.2340 | 36.0 |
| Adaptive Tracking | 77.00% | 0.2193 | 29.0 |
| Selective Safety | 67.00% | 0.2274 | 34.5 |

[Independent route outcomes](feasibility/smoke.json) · [Smoke means](runs/smoke/means.csv) · [Smoke contrasts](runs/smoke/paired.csv)

On the archived V6 trajectory, the selective model found a negative stopped margin at tick 96 (−0.044 m) alongside a positive sampled moving-escape margin (+0.356 m). By tick 123 both were −0.557 m, and at 144 both remained negative (−0.802 m stopped, −0.207 m best sampled escape). These are conditional model results on recorded inputs. The positive obstacle margin does not itself pass the independent target/wall/LiDAR checks. By tick 108 on `dynamic-4-F`, the selective model returned −0.590 m stopped and −0.107 m best sampled escape. [Archived-input continuation audit](continuations.csv)

## Gazebo collision replays

The six arms ran the same historical `dynamic-4-F` schedule with the corrected contact bridge and independent swept evaluator. V4, V5, Lesson 20A Tracking and Adaptive Tracking reproduced native and swept follower–disk0 contact at tick 114, with a −0.624 mm swept gap. Adaptive Tracking did not change a command in this replay. V6 reached the horizon with 0.0536 m minimum follower clearance and 78 interventions. Selective Safety reached the horizon with 0.4332 m minimum follower clearance and 61 interventions, including 43 predictive overrides. Fourteen additional selective checks were active but found no admitted continuation. Its maximum controller call was 12.48 ms in this replay.

On `dev-dynamic-0`, V6 reproduced the follower–disk0 collision at tick 145, with a −0.622 mm swept gap. Selective Safety cleared the case with 0.5554 m clearance and zero unresolved decisions. Its 54 predictive overrides came with 70 total interventions, up from 25 for V4, and following fell from 30.67% to 27.33%. The historical replay and this regression demonstrate a physical safety benefit with a material intervention cost.

| Arm | Historical crossing (steps / min. gap) | V6 regression world (steps / min. gap) |
|---|---|---|
| Hybrid V4 | Contact at 114 / −0.624 mm | Clear at 150 / 0.359 m |
| Hybrid V5 | Contact at 114 / −0.624 mm | Clear at 150 / 0.359 m |
| Lesson 20A Tracking | Contact at 114 / −0.624 mm | Clear at 150 / 0.190 m |
| Safety V6 | Clear at 150 / 0.054 m | Contact at 145 / −0.622 mm |
| Adaptive Tracking | Contact at 114 / −0.624 mm | Clear at 150 / 0.359 m |
| Selective Safety | Clear at 150 / 0.433 m | Clear at 150 / 0.555 m |

The 12 completed Gazebo replays had no boundary violations or target contacts. The slowest measured controller call was 26.00 ms across all arms, and 19.62 ms for Selective Safety. A first-command echo timeout on the V5 historical replay was archived and resumed. All completed contacts were retained.

[Individual replay scores](runs/replay/episodes.csv) · [Contact and failure evidence](runs/replay/failures.json) · [Replay hashes](runs/replay/records.json) · [Acceptance status](gate-results.json)

## Promotion decision

Adaptive Tracking fails both the frozen seed-42 restart and the historic moving-obstacle gates. Selective Safety resolved both physical crossing cases and preserved the restart protections. Its smoke tracking loss and intervention increase exceed the registered non-degradation margins, and the physical regression replay also shows additional interventions. The complete development non-degradation and deadline gates remain pending manual execution. Neither candidate qualifies for promotion on the bounded evidence. Retain Hybrid V4 as the research baseline with its documented collisions, and conclude controller development. The prerequisite for a combined candidate was unmet.

## Exact manual commands

Run inside the existing Ubuntu 24.04 ROS 2 Jazzy / Gazebo Harmonic workspace. Use a local WSL shell with Gazebo transport networking and the archived Python 3.12 environment.

```bash
cd '/mnt/d/MAJOR PROJECT'
bash lesson20a1/run.sh verify
bash lesson20a1/run.sh tests
bash lesson20a1/run.sh audit
bash lesson20a1/run.sh feasibility generate
bash lesson20a1/run.sh feasibility historical
bash lesson20a1/run.sh target_analysis
bash lesson20a1/run.sh continuations
bash lesson20a1/run.sh legacy 51000101 51000102 51000103 42
bash lesson20a1/run.sh compatibility
bash lesson20a1/run.sh feasibility smoke
bash lesson20a1/run.sh smoke
bash lesson20a1/run.sh plan replay
bash lesson20a1/run.sh replay
```

Complete development evaluation is manual. The eligibility checks are applied before planning any follower comparisons. Resume by rerunning the same command after a transient simulator error. The runner keeps valid contact records and preserves failed attempts in interrupted directories.

```bash
cd '/mnt/d/MAJOR PROJECT'
bash lesson20a1/run.sh feasibility full
bash lesson20a1/run.sh plan ir
bash lesson20a1/run.sh plan gazebo
bash lesson20a1/run.sh plan seeds
bash lesson20a1/run.sh ir
bash lesson20a1/run.sh gazebo
bash lesson20a1/run.sh seeds
bash lesson20a1/run.sh gates
```

The maximum registered workload is 36 primary IR-SIM, 18 primary Gazebo and 54 secondary IR-SIM episodes, plus eight additional target-only physical episodes after the four smoke probes. If any physical route fails, fewer matched trials run and the rejected outcome remains available. Allow **15–25 minutes** for the manual comparison including the remaining physical admission checks, plus file verification. Historical per-episode times were approximately 1.4 s IR-SIM and 26 s Gazebo. Physical smoke probes took roughly 25–35 s each on this host. Disk load, command-bridge startup and retries can increase wall time.

Run the original broader regression from a Windows Command Prompt in the project virtual environment.

```bat
cd /d "D:\MAJOR PROJECT"
.venv\Scripts\python.exe -B -m pytest -p no:cacheprovider -q tests
```

WSL historical comparison with the two dependency exclusions.

```bash
bash lesson20a/run.sh regression
```

