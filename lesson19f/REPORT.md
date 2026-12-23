# Lesson 19F cross-simulator discrepancy audit

**All 72 IR-SIM stops follow from 18 registered target paths that intersect obstacles.** Gazebo's historical contact bridge listened on the wrong transport topics. Correcting the bridge restored physical target–disk reports in static and moving contact replays. A grazing case also exposes a real motion difference: the corrected Gazebo replay clears an obstacle that IR-SIM hits. The historical 120/120 Gazebo safe-completion count and controller comparisons that include post-contact ticks cannot establish safe transfer.

## Historical population

All 240 traces match the registered command sequence through termination. The nominal swept-path test identifies exactly the 18 scenarios below. All four modes hit the same object at the same tick within each scenario. The remaining 12 cases finish in both simulators. Robot positions use metres from the lower-left corner, with heading in radians counterclockwise from +x.

| Scenario indices in order | IR-SIM contact ticks | Layout object | Gazebo model |
|---|---|---|---|
| single 0–4 | 44, 47, 50, 52, 53 | 0 | disk6 |
| multiple 0–4 | 39, 38, 38, 40, 42 | 1 | disk3 |
| dynamic 0–4 | 70, 73, 77, 81, 87 | 0 | disk0 |
| occlusion 2–4 | 53, 49, 47 | 0 | disk2 |

[Historical audit](historical-audit.json) provides every terminal command, pose, obstacle centre and radius, signed gap, owner attribution by geometry, tick and failure classification. All 72 native IR hits have target–obstacle overlap. Sixty-eight Gazebo episodes show sampled swept overlap, all in 17 of these scenarios. Two also show later follower–obstacle overlap (dynamic-1, both classical modes). Occlusion-2 has no Gazebo overlap in the recorded trajectories. Its Classical V4 minimum target gap is +11.15 mm. Historical native messages cannot be recovered retrospectively.

Of 108 flagged episodes, 76 were in IR-SIM and 32 in Gazebo. None had an execution exception. The following combinations partition the file exactly.

| Historical flags | Episodes |
|---|---:|
| Contact only | 64 |
| Contact and unconfirmed recovery | 8 |
| Unstable recovery only | 25 |
| Unresolved safety-filter decision only | 4 |
| Unconfirmed and unstable recovery | 4 |
| Unconfirmed recovery and unresolved decision | 2 |
| Unstable recovery and unresolved decision | 1 |

Unconfirmed means a loss interval ended without confirmed reacquisition. Unstable means reacquisition occurred but the five-tick stability criterion was censored. Different loss intervals in one episode can produce both flags. Unresolved means the safety filter recorded at least one tick without a feasible candidate under its predictive checks. The other 132 records met none of the predicates. Failure membership was verified episode by episode against the historical file.

## Recorded mechanics and replay

Both backends start the follower at (2,5,0) and target at (4,5,0). Their planar body radii are 0.20 and 0.25 m. Obstacle placement, including the radius-indexed Gazebo pool, is checked against generated world files. Each backend receives the same registered target linear and angular commands. IR-SIM advances a differential-drive kinematic model once per interval. Gazebo echoes the commands before advancing twenty 5 ms physics steps. Its drive uses 60 mm wheels separated by 300 mm. Vertical moving obstacles use world motion in IR-SIM and Gazebo velocity control with odometry feedback to the evaluator. IR shuttles reverse before crossing walls. The registered runs require no reversal. On dynamic-0 the first IR disk follows its scheduled centre to numerical precision. At tick 65 the first Gazebo disk trails that path by 0.95 mm, equal to one 5 ms physics step at 0.19 m/s. Its centre differs by 4.05 mm at tick 150 after physical interaction. Both evaluators use the 0–10 m square, while Gazebo also has physical wall boxes.

Gazebo aligns the 10 Hz lidar sample with 50 Hz world odometry after initial warmup. Across the historical population there were zero recorded scan deficits, odometry deficits, timestamp skew or scan delay. This checks synchronization of sampled streams. It does not measure latency of every physics callback.

| Fixed-follower replay | IR termination tick | Historical Gazebo | Corrected Gazebo | Historical Gazebo target error at tick 150 against free path |
|---|---:|---:|---:|---:|
| Empty-0 control | 150 | 150 | 150 | 0.007 m |
| Single-0 static disk | 44 | 150 | 45 | 2.432 m |
| Dynamic-0 moving disk | 70 | 150 | 69 | 0.466 m |

On single-0 the Gazebo target ended at (4.961, 5.728) despite continued forward commands. The corrected route delivered the target body against disk6 at simulation time 4.535 s, inside control tick 45 following 0.1 s warmup. On dynamic-0 it delivered the target body against disk0 at simulation time 7.000 s. These interventions changed message delivery while preserving physics. A separate follower–target positive control recorded both owners and both collision names. The bumper monitors the base-link body. Wheel/caster-ground contacts are outside this channel. Swept disks are a planar diagnostic on straight chords between samples and cannot identify every 3-D or substep event.

The model sensor specifies a generic topic, but the Harmonic Contact system advertised the scoped path ending in `/link/base_link/sensor/bumper/contact`. All 120 archived bridge configurations specify the short source names. Both routes are mentioned in 119 server logs. Creation of a bridge on the configured `/target/contacts` name was insufficient to establish receipt. The evaluator's nonempty-message filter accepts the positive controls once the source is corrected. The same physical event can appear under both owners. At their native contact ticks, Gazebo swept target gaps were −0.91 mm on single-0 and −1.23 mm on dynamic-0. IR-SIM gaps were −3.10 mm and −9.03 mm respectively.

[Historical-route replay](replays/1797919732616072463) · [Corrected-route replay](replays/1797919936879648602) · [Synchronized errors and gaps](replay-comparison.csv) · [Empty control](empty-0-diagnostics.png) · [Static contact](single-0-diagnostics.png) · [Moving contact](dynamic-0-diagnostics.png)

Three additional corrected-route replays held the follower stopped and retained the registered commands. The closest swept target–obstacle gaps below include the terminal interval. A negative value measures disk overlap. The position difference is measured at the last tick available in both simulators. [Traces and trajectory overlays](replays/1797950499262260602)

| Case | IR-SIM outcome | Gazebo outcome | Minimum gap IR / Gazebo | Paired target position difference |
|---|---|---|---|---|
| Multiple-0 | Target contact, tick 39 | Target body against disk3, tick 39 | −14.51 / −0.42 mm | 16.13 mm |
| Occlusion-1 control | Horizon, tick 150 | Horizon, tick 150 | +56.17 / +81.54 mm | 12.60 mm |
| Occlusion-2 grazing case | Target contact, tick 53 | Horizon, tick 150 | −6.49 / +11.15 mm | 34.13 mm |

On occlusion-2 Gazebo reached minimum clearance at tick 58. This case accounts for four IR-SIM contact episodes with no corresponding sampled Gazebo overlap. The other 68 have geometric evidence in the historical Gazebo trajectories. The archive cannot supply physical contact timestamps for each of those 68.

## Wheel odometry

All 18,000 historical Gazebo follower wheel samples match the scan stamps. Subtracting the world start pose aligns the origins, and the initial heading is zero. Mean position disagreement is 0.179 m, mean final displacement disagreement 0.345 m and mean absolute heading disagreement 0.124 rad. Mean travelled lengths are 3.915 m from world pose and 3.953 m from wheels. A modest path-length bias alongside accumulated heading disagreement explains how much larger position errors can arise. The stopped follower in the controlled replays has essentially zero wheel displacement. Even in the empty category the mean disagreement is 0.201 m. Obstacle impacts cannot explain that component. The evidence rules out a missing initial translation or timestamp mismatch in this metric. It does not separately identify wheel slip, scrubbing, actuator response and solver effects. World odometry drives evaluation. [Per-episode wheel comparison](wheel.csv)

## Confirmatory design and smoke outcome

Thirty fresh accepted cases cover all six categories. Sixty-six rejected candidate configurations and their diagnostics remain available. Registration requires 10 cm of nominal swept target clearance. This choice conditions the study on feasible target paths. Results apply to that population. The controller checkpoint and existing observation path are frozen. See [implementation and commands](README.md), [registered plan](registered.json) and [rejections](rejected.json).

The Hybrid V5 smoke on occlusion-4-F reached 150 ticks in both backends with no native or geometric contact. Following was 0% in both. IR-SIM distance MAE was 1.028 m, Gazebo 1.076 m. Minimum all-body clearance was 0.194 m and 0.125 m respectively. Both runs had incomplete recovery and appear in the smoke failure register. A single pair supports neither an interval estimate nor a controller ranking. [Smoke metrics](runs/smoke/episodes.csv)

The 19D research manifest verified all 3,097 entries. A separate 1,004-file production snapshot verified byte for byte on reread. This run directory has no pre-existing trusted checksum manifest available here. The new snapshot establishes preservation during this audit. The historical interrupted episode and diagnostic startup failures remain on disk. The first replay attempt failed to register the layout for IR and encountered sandbox transport restrictions on Gazebo. The first smoke Gazebo startup was similarly interrupted. The resumed runs used local ROS/Gazebo discovery access.

The full evaluation has 240 planned episodes and was left unexecuted. Launch manually with `bash lesson19f/run.sh full`. Budget 60–90 minutes on the existing WSL2 host. Historical recorded episode time totals 54.8 minutes, with additional startup/report overhead and longer expected IR horizons after screening.

## Regression verification

| Suite | Result |
|---|---:|
| [Existing project tests, Windows interpreter](windows-live.log) | 238 passed |
| [Installed Linux 19D adapter](adapter.log) | 13 passed |
| [19E live transfer, including consecutive Gazebo servers and decision replay](live-regression.log) | 9 passed |
| [19F targeted geometry, registration, per-mode attribution, failure evidence, grazing replay and native positive controls](tests-continuation.log) | 9 passed |

The preliminary sandboxed Windows launch could not open its WSL interop socket. Its log is retained alongside the successful rerun. The live 19E tests also exercise controller parity and hidden-data censorship. No retraining, policy selection, reward adjustment or safety-filter changes were used.

During continuation, the full historical audit and both integrity checks passed again. The smoke launcher resumed its two completed records. The three additional replay pairs completed. A targeted pytest invocation initially failed during ROS plugin discovery because the optional launch-testing plugin required `lark`. The successful invocation used the existing project test setting `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`.
