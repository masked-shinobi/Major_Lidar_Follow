# Frozen controller and simulator contract

The primary research controller is Original Hybrid V4. Its obstacle-aware classical command receives a deterministic residual from the frozen SAC actor when the target is confirmed. The residual limits are ±0.10 m/s and ±0.30 rad/s. The action is clipped to 0–0.60 m/s and ±1.50 rad/s, and the original V4 safety filter selects the executed command. During target loss, the original observer and search recovery drive the candidate. The actor consumes 50 features consisting of 36 normalized lidar rays, four target-relative position and velocity components, two ego-motion components, four wall clearances, two previous-command components and two encoded classical-command components.

The tracking band is 0.80–1.20 m around a desired 1.00 m separation. Each episode schedules 150 ticks of 0.10 s. The common arena is 10 × 10 m. Planar footprint radii are 0.20 m for the follower and 0.25 m for the target. Gazebo uses 0.06 m wheel radius, 0.30 m wheel separation and 0.025 m castors. It advances 20 physics iterations of 0.005 s for each control tick. IR-SIM uses the inherited live-world task. The Gazebo bridge uses scoped chassis contact topics, a command echo, and synchronized scan and world-odometry samples. The independent geometric evaluator checks planar swept pair gaps and boundary gaps in both simulators.

| Label | Controller | SAC training seed |
|---|---|---:|
| C4 | Classical V4, zero residual | — |
| H4-101 | Original Hybrid V4 | 51000101 |
| H4-102 | Original Hybrid V4 | 51000102 |
| H4-103 | Original Hybrid V4 | 51000103 |
| C5 | Classical V5, zero residual | — |
| H5-101 | Hybrid V5 | 51000101 |
| SS-101 | Selective Safety | 51000101 |

Each actor uses the immutable 80,000-transition checkpoint. A classical arm never loads a SAC actor. Installation of the existing path adapter resolves Windows checkpoint paths in WSL while verifying full suffix, seed, step count and archive SHA-256.

| Checkpoint | SHA-256 |
|---|---|
| 51000101 | cd44bd4c90e8587bfaa885bd302fe6ca383f5acf3701c8eba7fbc2c23e70d747 |
| 51000102 | 2404d728e887e133d4c0dab99bcabceb0be745712b4e30650ea518f49d073e33 |
| 51000103 | 078d5d9970aa77b2ef8cd3010e29368bb2e0f2565f835420ecbd58f738605b43 |
| Archived seed 42 | 92673db5b30572de4ed0625e527155dac0257d28c8e22352a50b96a67c7b76dc |

The [machine-readable freeze](freeze.json) records actual checkpoint paths, the historical Git revision, project and installed-asset digests, and the Ubuntu, Python, ROS and Gazebo dependency versions. Each evaluation records the frozen source manifest digest, scenario and admission digests, controller identity and checkpoint digest. Each Gazebo attempt preserves its generated SDF and bridge configuration.

Original Hybrid V4 retains the documented visible-restart collision and the moving-disk collision at tick 114 on the Lesson 19F production case. Selective Safety cleared the two historical physical crossing replays and the restart regressions, then failed the tracking non-degradation gates. It remains an experimental comparison. [Completed Lesson 20A.1 gate results](../lesson20a1/gate-results.json) · [Development and replay evidence](EVIDENCE.md)
