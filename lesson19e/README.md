# Lesson 19E · Paired simulator validation

The published full-run snapshot contains 33 of 240 planned episodes. The smoke runs and their reports are available separately under [runs/](runs/).

Only the smoke protocol and integration checks have run. The 240-episode comparison remains pending.

## Run from Ubuntu 24.04 in WSL

Use the existing Lesson 19D overlay at ~/major_robot_ws, ROS 2 Jazzy and Gazebo Harmonic. The launcher sources env.sh and uses py312 with the Linux archive and system protobuf. Run one experiment at a time on ROS domain 89. Gazebo needs local networking and Ogre2 headless rendering support. No GUI or target operator is required.

```bash
cd '/mnt/d/MAJOR PROJECT'
bash lesson19e/run.sh full
```

Estimated runtime is about 60–90 minutes. The last smoke pair took 30.7 s inside the runner, or 61 minutes for 120 pairs at the same rate. Startup, cache warming, bridge discovery, early exits, CPU load and rendering affect this estimate.

Each invocation prints a new lesson19e/runs/full-<timestamp> path. Resume with the actual directory from that line.

```bash
bash lesson19e/run.sh full --resume "lesson19e/runs/full-<timestamp>"
```

The runner compares the plan and checkpoint digest before resuming. Each completed episode has an atomically renamed episode.json. A recorded error is final for that run. Interrupted folders are retained with an interrupted- prefix and the incomplete slot starts again. Do not change the implementation or overlay mid-run. Interrupt with Ctrl+C. An infrastructure exception produces a traceback and a nonzero final exit code. A hard process crash can require a resume before reports are written.

For a short check, run the two-episode smoke first. The integration tests replay the most recent smoke and exercise two three-tick dynamic server sessions.

```bash
bash lesson19e/run.sh smoke
bash lesson19e/run.sh live-test
sha256sum -c --quiet lesson19d/research.sha256
```

## Design and information boundary

The deterministic generator creates five fresh cases for each of empty, single static, multiple static, dynamic, varied target motion and occlusion. All start at (2,5,0) and (4,5,0) in a 10 m square. The five variants vary turn and speed profiles and, where applicable, geometry or blackout timing. Each of the 150 target velocity pairs is stored in plan.json. Dynamic disks have fixed vertical velocities +0.19 and −0.16 m/s, with starts chosen so their nominal 15 s paths require no reversal. Contacts can change realized paths. Varying only target motion in empty scenes keeps starts consistent across categories. The varied category adds stops, in-place turns and speed changes.

Each case crosses classical and hybrid control with V4 and V5 in both simulators. The Lesson 19D Policy uses the original guarded/search or reserve logic, recovery observer and deterministic SAC. Both hybrids use only seed 51000101, step 80000. The existing loader checks the Lesson 18 manifest, digest and training metadata. No training, reward changes, tuning or checkpoint selection occurs. Physical limits are [0,0.6] m/s and ±1.5 rad/s. Residual scales remain in the archived shield. The controller receives only 46 detector features and visibility. Its own two previous command components complete the 48 features. The classical action appends two components for SAC.

The privileged simulator adapter uses ideal world pose and geometric line of sight. A blackout or blocked ray removes target position and velocity and rebuilds obstacle-only lidar. Hidden target coordinates never enter Policy.step. Visible relative velocity uses successive simulator poses, including on return. Pose differencing, perfect identification, perfect obstacle masks during loss and the absence of detector false positives are optimistic. Scoring uses ground truth even during loss. This is a simulator transfer study only.

## Physics, timing and endpoints

IR-SIM uses the original planar task and 100 ms kinematic integration. Gazebo runs a fresh paused Lesson 19D wheel model with 5 ms physics steps. Stationary warmup ends on a synchronized scan. Each command is published through ROS 2, checked on Gazebo transport and held for 20 physics steps. The server uses simulation clock and scan stamps. Wall time is used for watchdogs, performance and transport diagnostics. A received echo confirms transport delivery, without guaranteeing when the wheel plugin acts. The detector and controller run in the evaluator process. Pausing excludes the free-running dashboard watchdog and most real-time scheduling pressure.

The ROS bridge supplies 36-beam GPU lidar, world odometry, wheel odometry for diagnostics, and body contacts. IR-SIM uses planar ray geometry and native collision flags. Gazebo adds inertia, acceleration transients, friction, possible slip, low perimeter walls and collision surfaces. Beam hits can differ near silhouettes. Body contact sensors may miss wheel-only or very short contacts. Missing contact packets cannot be distinguished from no contact. Swept relative center segments and nominal radii (0.20 m follower and 0.25 m target) plus follower wall gap give a shared clearance proxy. Negative clearance alone does not establish physical contact. Either footprint outside the arena, either robot contacting, or separation over 6 m ends the episode. A safe completion requires all 150 valid intervals without any of these events or execution failure.

Each trace row contains the pre-action detector frame and decision and the resulting post-action positions and errors. Following is 100 times post-step hits within 1 ± 0.20 m divided by 150 even after early stops. MAE averages observed intervals only. Archived event extraction uses confirmed recovery after three visible samples and five consecutive in-band outcomes for stabilization. Times are conditional on reaching the milestone. Missing milestones and interruptions are recorded. Smoothness is mean absolute successive command change per axis, excluding the initial transition. Interventions and unresolved decisions are tick counts.

Gazebo logs clock, scan stamp, nearest odometry skew, message counts and command echo wall latency. Missing counts compare against one scan and five world odometry messages per entity per interval. An unavailable sample, missing echo or timing violation can stop the episode and is recorded in its exception. Skipped counts are unscored planned intervals, including any failed interval. Simulated seconds divided by active wall seconds gives effective real-time factor. Process-tree CPU is core-equivalent percent and may exceed 100%. Peak sampled RSS sums processes, possibly counting shared pages twice. Startup and cleanup are excluded from these active-loop metrics. The cached actor can remain resident during subsequent classical trials. Execution order and operating system load confound timing.

## Reading the results

- REPORT.md includes overall means, effect estimates, intervals and plots. episodes.csv, means.csv and categories.csv preserve the corresponding data. performance.png and one trajectory PNG per case compare outcomes. Trajectories show target in black, dashed Gazebo and solid IR-SIM, with obstacle paths from the first available trace.
- paired.csv pairs by scenario ID. Gazebo minus IR-SIM estimates transfer per controller. Hybrid minus classical and V5 minus V4 isolate controller contrasts within each simulator. Interactions subtract the IR-SIM contrast from the Gazebo contrast on common cases. For each metric with at least two pairs, 5,000 seeded paired scenario resamples yield percentile 95% intervals. Missing values are excluded metric by metric and n is shown. Zero-spanning intervals are inconclusive. No multiplicity adjustment or equivalence claim is made. Categories contain only five fixed examples each.
- diagnostics.csv compares simultaneous frames, decisions and poses. Differences reflect closed-loop path divergence as well as sensor differences. Forward, lateral and yaw integration discrepancies mix slip, physics, sampling and command delay. Wheel drift compares local wheel odometry with world displacement at matching stamps. All starts have zero yaw. Neither metric uniquely identifies slip.
- failures.json indexes premature exits, execution errors, censored recoveries and unresolved decisions. Every episode retains its own episode.json and trace.jsonl when available. Gazebo folders include the generated SDF, bridge configuration and server log.

See [verification notes](VERIFICATION.md) for measured smoke results and previous attempts.
