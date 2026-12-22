# Verification · 22 December 2026

[Final smoke report](runs/smoke-1797915101922166972/REPORT.md) · [Paired values](runs/smoke-1797915101922166972/paired.csv) · [Sensor comparison](runs/smoke-1797915101922166972/diagnostics.csv)

Only one distinct evaluation pair was exercised, Hybrid V5 on occlusion-0. The final instrumentation run finished both 15 s horizons. No inference about general transfer or controller ranking is possible with one pair. The bootstrap implementation was checked with constructed matched data.

| Endpoint | IR-SIM | Gazebo |
|---|---:|---:|
| In band over all 150 ticks | 38.67% | 38.67% |
| Distance MAE | 0.35975 m | 0.36918 m |
| Safe completions | 1 | 1 |
| Contacts / boundary violations | 0 / 0 | 0 / 0 |
| Minimum swept clearance | 0.45452 m | 0.45528 m |
| Confirmation from first loss | 2.2 s | 2.2 s |
| Five-tick stability after confirmation | 4.4 s | 4.4 s |
| Interventions / unresolved | 27 / 0 | 28 / 0 |
| Mean linear command change | 0.01832 m/s | 0.01745 m/s |
| Mean angular command change | 0.09071 rad/s | 0.08371 rad/s |
| SAC / controller time | 1.45 / 4.83 ms | 1.42 / 4.69 ms |
| Active real-time factor | 7.37 | 0.697 |
| Process-tree CPU | 89% | 178% |
| Sampled peak RSS | 402 MiB | 1,119 MiB |

Both spent 92 of 150 ticks outside tolerance. Gazebo increased MAE by 9.43 mm and required one additional intervention. It ran below real time and consumed more CPU and memory. The concurrent test workload and process startup make these performance measures indicative only.

## Discrepancies

All 150 Gazebo command intervals produced matching transport echoes, averaging 4.21 ms of wall time with physics paused. The clock advanced 100 ms per command after 100 ms warmup. No missing scans, odometry deficits, delayed scans, measured scan-to-pose skew or skipped intervals appeared. Echo timing includes polling. Late callbacks and actuator response remain possible.

The first follower positions already differed by about 31 mm. Across all ticks the target and follower positions differed by 9.66 mm and 17.78 mm on average. Mean absolute lidar difference was 0.120 m per beam including censored frames. Visibility agreed throughout. Even small pose differences can move beams across obstacle edges. The controller inputs and therefore commands differed after the trajectories diverged.

Wheel-integrated displacement differed from world displacement by 49.9 mm on average over 150 matching samples. World-pose displacement along the previous heading differed from commanded travel by 0.63 mm per interval in Gazebo, with 0.24 mm mean lateral movement and 0.00445 rad mean yaw increment error. IR-SIM matched planar integration to floating-point precision. This is consistent with inertia, within-step turning, initial wheel spin-up, slip or actuator latency. These causes cannot be separated here. Wheel odometry is diagnostic only. Tests of body-axis features against the original controller and replay of all 150 censored Gazebo frames found no decision mismatch at the tested tolerance.

## Evidence and exceptions

- [Windows regression](verification/windows.txt) passed 238 tests with two warnings. The WSL attempt against Windows-specific tests and ungenerated source assets produced 228 passes, 15 failures and 8 errors after resolving missing nbformat. Windows path and kernel checks, frozen manifests, missing generated SDF and floating-point comparisons were involved. The first native run had 220 passes and 18 permission errors on its default temporary directory. A fresh project-local pytest base directory resolved them.
- [Installed Lesson 19D suite](verification/adapter.txt) passed 13 tests using the generated overlay and Linux-normalized manifest. [Lesson 19E](verification/live.txt) passed nine tests with three protobuf deprecation warnings. These include four controller parity cases, hidden-data censorship, scenario structure, statistical interactions, replay and consecutive three-tick dynamic Gazebo sessions. Fixture and layout setup errors found during development were corrected.
- Both pre- and post-run checks of lesson19d/research.sha256 returned exit code 0, with 3,097 entries and no mismatches. This covers exactly the listed files. Manifest digest is 4ceee125360dbbbf4d10f3b1842443f43b25ed56828b0ccc00ea083a27cabe7f. The verified SAC digest is cd44bd4c90e8587bfaa885bd302fe6ca383f5acf3701c8eba7fbc2c23e70d747.
- [Earlier smoke](runs/smoke-1797914821760150566/REPORT.md) resumed after sandbox interface discovery failed at Gazebo startup. [Intermediate failure](runs/smoke-1797915030825256877/failures.json) records a zero-step timeout while trying to observe a command through the same ROS bridge. The final implementation listens independently on Gazebo transport. These attempts remain separate to prevent counting repeated cases as independent evidence. No model or control settings changed.

## Regression commands

From the WSL project root, use a new temporary directory each time.

```bash
.venv/Scripts/python.exe -B -m pytest -q -p no:cacheprovider --basetemp=lesson19e/pytest-$(date +%s%N) tests
(cd ~/major_robot_ws && source env.sh && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 py312/bin/python -m pytest -q -p no:cacheprovider src/follow_sim/tests)
bash lesson19e/run.sh live-test
sha256sum -c --quiet lesson19d/research.sha256
```
