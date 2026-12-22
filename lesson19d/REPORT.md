# Lesson 19D implementation report

**Tested on Ubuntu-24.04 WSL 2, ROS 2 Jazzy and Gazebo Harmonic, 21 December 2026.** See [build, launch, manual controls, bridge map and observation audit](README.md). The Windows project source is in lesson19d. The working overlay is ~/major_robot_ws.

## Single-session dashboard

![Dashboard with split front and rear camera views](dashboard.png)

The GUI now selects all seven layouts inside one Gazebo process. A full world reset stops motion and clears the active segment statistics. The panel waits for the paused reset clock and asks /world/arena/set_pose_vector to place the physical obstacles, retrying while services restart. Unused disks are parked beyond the floor and below the scan plane. The two moving disks have gravity disabled to avoid falling when parked. The GUI periodically announces the layout on /arena/selection so the detector uses the corresponding occlusion geometry, blackout and moving obstacle schedules. Selecting a layout retains the chosen policy and seed. If placement fails, the panel blocks playback and displays Switch failed. Select the layout again.

The target has two 320 × 180 RGB cameras at 8 Hz. The GUI consumes the Gazebo images directly. The control policy receives neither images nor extra ground truth. Statistics refer to observed telemetry in the active segment. The panel excludes hidden samples from distance metrics and reports the fraction of visible ticks within 0.8–1.2 m. Stop packets during a reset are excluded from the tick totals. An expanded [rear view](rear-camera.png) shows the follower. Native Gazebo reset controls were removed from the generated GUI so the panel can manage the selected layout consistently.

The WSLg mouse test ran Mixed → Empty → Single → Multiple → Narrow → Moving → Occlusion → Mixed without closing Gazebo. It exercised the expanded rear view, forward driving and both moving obstacles. The [trace](evidence/seven-scenes.jsonl) has 202 control frames, seven reset stops, 47 intervention frames and no reported body contacts. At 4.1 s in Occlusion the distance was absent and recovery active, followed by reacquisition. Earlier fixed-delay switching could fail during reset. The final run used the clock check and bounded retries. Thirteen offline tests, the camera and layout checks and seven SDF validations passed.

## Earlier graphical demo

![Mixed scene and native Gazebo controls](drive-panel.png)

The default is now demo, combining the Lesson 18A moving lanes with fixed disks at (3, 6.3), (4.6, 3.3) and (8.6, 7.4). All six prior presets remain selectable. The Qt Quick DrivePanel Gazebo plugin owns mouse and keyboard input in the GUI. It renews held commands every 80 ms through /target/input. The single ROS driver handles the 350 ms timeout. No terminal input is required. The panel shows measured separation only while visible, plus controller time and intervention status.

A WSLg test sent mouse events to the newly launched Gazebo window. Play, forward, left, right, both arcs, stop, pause, reset and resume worked. Holding Forward for 1.5 seconds moved the target 0.598 m. Both obstacles moved in opposite directions. The measured gap reached 0.996 m just before pausing. The default demo ran at 0.997× over a short interval and registered five intervention frames and no body contact reports. One timeout was expected on pause.

In the moving preset the measured simulation rate went from 0.698× to 1.001× in short GUI smoke runs on Mesa llvmpipe. Physics now steps at 5 ms instead of 2 ms, reducing physics and clock processing from 500 to 200 steps per simulated second. The GUI removes editing tools and uses a smaller render area. The archived controller still steps at 100 ms. Wheel contact and slip can differ. This is a simulation throughput observation, not evidence of improved policy accuracy. A first baseline attempt crashed during Gazebo transport discovery. Two intermediate runs reported startup stale frames. Measurement queues now keep only the latest sample and the test waits for clock discovery before Play. All 60 frames in the final moving run tracked, with four interventions and no unexpected stops. Both moving disks were measured, one traveling +1.197 m and the other −0.958 m. All 13 offline tests and all seven SDF checks passed.

The two new traces are in evidence/demo_hybrid_v5_1797872270524172895.jsonl and evidence/moving_hybrid_v5_1797872340290164144.jsonl. Earlier results below describe the previous version.

## Original implementation

- One ament_cmake package, follow_sim, contains package.xml, CMakeLists.txt, generate.py, launch/demo.launch.py, nodes and tests/test_adapter.py. The generator writes models/{follower,target}/model.sdf, model.config, six worlds/*.sdf, six bridge maps and six layout files under the Linux package. The build derives config/arena.config from the installed Harmonic GUI template.
- nodes/adapter.py and detector.py match 10 Hz scans to a short 50 Hz pose history, reject offsets over 22 ms and censor measurements. common.py handles ROS setup and messages. controller.py owns the autonomous command publisher. teleop.py controls only the target.
- deps.sh and requirements.txt describe the isolated stack. build.sh stages copies and builds them. run.sh and console.py launch the GUI and keyboard together. check.sh and smoke.py exercise the installed nodes. The evidence directory contains the four final JSONL traces. The initial interactive screenshot is first-gui.png.
- The 3,097 entries in research.sha256 passed a second read with sha256sum --check --quiet. No historical source, model, research result, Windows Python or Ubuntu 22.04 installation was edited. No training, reward changes, tuning or new filter was performed.

## Compatibility

The archive records Windows Python 3.12.6. The isolated Linux Python 3.12 runtime loaded CPU PyTorch 2.15.0, SB3 2.9.2, Gymnasium 1.4.0, NumPy 2.5.5, cloudpickle 3.1.3 and IR-SIM 2.12.1. The general project requirements file has older pins. A preliminary separate .venv under the Linux workspace contains an unused Torch 2.8 installation. All runs used py312, which passed pip check. The initial installation exposed a system Matplotlib conflict when Ubuntu dist-packages was added. The final build leaves it off the virtual environment path.

The original Windows manifest paths use backslashes. Only the staged copy converts separators. The historical verifier checks the model file digest before SB3 loading and validates the seed, steps, training counters, actor and spaces. The archived load_model uses CPU inference mode. A deterministic synthetic probe produced these raw residuals before scaling.

| Seed | SHA-256 prefix | Linear | Angular |
|---|---|---:|---:|
| 42 | 92673db5b305 | 0.965821 | −0.810342 |
| 51000101 | cd44bd4c90e8 | 0.925647 | −0.888325 |
| 51000102 | 2404d728e887 | 0.650447 | −0.947237 |
| 51000103 | 078d5d9970aa | 0.921679 | −0.852641 |

All 13 offline tests passed. For each of four modes, five successive frames from the original interactive IR-SIM implementation were compared with the adapter on identical ranges and poses. The 48 pre-policy features and physical commands matched within 1e−6 absolute tolerance with NumPy's default relative tolerance. Hybrid tests also compared predictions on the 50-element input. Other checks cover geometric occlusion, hidden-target invariance, malformed inputs, reverse slip, inactive guard telemetry and analytic mass properties. The original V4 and V5 classes run directly. This comparison does not establish identical raw LiDAR or physics between simulators.

## Live smoke checks

All six worlds passed gz sdf -k. Harmonic warns that gz_frame_id is an extension. The live ROS laser frame was follower/laser. The empty-world initial front pair measured 1.81219 m each. The headless suite and a separate WSLg default-world run exercised the ROS bridge, simulated detector, real controller, target terminal keys and watchdog. Each row covers the first 60 consecutive control frames from 0.1 to 6.0 s with no unexpected stops. Times are wall milliseconds within the archived controller. They exclude rendering, sensor transport and detector latency.

| World and mode | Median control | Max control | Median inference | Intervention ticks | Body contact reports |
|---|---:|---:|---:|---:|---:|
| Empty, Classical V4 | 1.86 | 10.56 | — | 1 | 0 |
| Occlusion, Hybrid V5 | 3.37 | 7.79 | 1.05 | 22 | 0 |
| Moving, Hybrid V4 | 3.59 | 10.66 | 1.14 | 4 | 0 |
| Multiple, Hybrid V5 GUI | 5.32 | 15.51 | 1.38 | 6 | 0 |

The moving disk advanced from y=3.70 to 4.895 m. The occlusion run recorded one TARGET_LOST, 14 PREDICTION, seven SEARCHING, one REACQUIRED and 37 TRACKING frames, with 38 SAC calls. During recovery the original search path runs. Empty and multiple traces include additional pause and reset frames after the table interval. The paused watchdog sent zero and control resumed by 0.2 s after reset. Both robot transforms appeared, and only one ROS publisher owned follower cmd_vel. The GUI screenshot shows an instantaneous 62.29% real-time factor. No sustained GPU, memory or real-time benchmark was run.

## Limits and diagnostics

The single and narrow scenes were validated as SDF only. Classical V5 and the three alternate archives were checked offline. The simulated detector relies on exact simulator poses and known geometry. The controller has no raw ground-truth subscription. Scan messages with invalid metadata or values are rejected. Data older than 150 ms on receipt, discontinuous timestamps and missing measurements trigger stops. A 200 ms simulation-time watchdog and 750 ms wall fallback cover sensor silence and pauses. The keyboard also has an independent wall-time deadman. Process crashes and forced termination are outside those software safeguards.

Early live tests exposed NaN in the archived inactive restart guard and negative velocity from wheel slip. The adapter now serializes the unused diagnostic as null and applies the archived forward-speed lower bound. Tests guard both cases. Some teardown logs showed duplicate SIGINT delivery to the static transform publisher and Gazebo after the checks finished. The wrappers now signal the launcher alone, as in earlier trials. Shutdown may take several seconds while ROS terminates children. The final four traces precede this teardown-only change. No deliberate impacts, prolonged runs or physical deployment were tested.

## Previous target keyboard follow-up

The original launcher only read keys in its terminal. The updated GUI loads Gazebo KeyPublisher and bridges /keyboard/keypress to /target/keypress. The same driver handles both input sources, clears motion when simulation time stalls and prints command changes. Direct GUI launch starts a GUI-only driver. The wrapper selects external_keyboard to prevent duplicate command publishers.

A separate WSLg test sent W, A, D and S directly to a new Gazebo window via X11 events. The target advanced 0.369 m on odometry during the GUI sequence. ROS commands included 0.40 m/s forward, both ±1.15 rad/s turns and stop. The terminal sequence, command expiry, pause and reset checks also passed. This follow-up used the default multiple world and Hybrid V5.
