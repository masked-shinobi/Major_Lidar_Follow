# Lesson 19D · ROS 2 Jazzy and Gazebo Harmonic

Simulation only. Use Ubuntu-24.04 WSL with ROS Jazzy, colcon, ros_gz, tf2_ros, Gazebo Harmonic, Python 3.12, curl, the Gazebo GUI/transport development packages, Qt5 Quick and Qt5 Quick Controls 2 development files installed. No Windows interpreter or Windows virtual environment is used. The repository includes the four checkpoints, model manifest and world files required by the build. Run the commands from the checkout root.

## Build and run

From an Ubuntu-24.04 terminal, run the first two scripts once. Rebuild after editing the source. Use a fresh shell if another overlay is active.

```bash
bash lesson19d/deps.sh
bash lesson19d/build.sh
bash lesson19d/run.sh
```

![One-window Gazebo dashboard](dashboard.png)

The seven buttons in **Arena** switch the running simulation between Mixed, Empty, Single, Multiple, Narrow, Moving and Occlusion. Changing scenes stops the target, resets the robots, clears the counters and loads the selected layout in the same Gazebo session. Wait until **Loading** clears, then click **Play**. Selecting the current layout restarts it. The launch argument world selects the initial layout. Model, filter and training seed stay fixed for the run.

**Front** looks ahead from the amber target and **Rear** looks back towards the cyan robot. Click a camera to enlarge it and click again for the split view. Scroll the panel if needed. Each Gazebo RGB sensor is mounted 0.42 m above ground, pitches down 0.21 rad and streams 320 × 180 pixels at 8 Hz of simulation time. The views freeze on pause. The follower never receives these images.

The **Follower** section shows the last valid sample. Gap and mean absolute error use metres. In-band percentage and mean absolute error count visible observations only, using the 0.8–1.2 m interval. Filter and recovery counters count control ticks, not distinct incidents. Contact reports may repeat for a single impact. Command is requested follower linear speed, not measured speed. Control time includes inference when SAC runs. The header gives elapsed simulation time and Gazebo real-time factor. The stats reset on layout changes and Reset.

The default scene opens paused. Use the dark **Arena** panel on the right. Press **Play**, then press and hold **Forward**. Release to stop. **Left** and **Right** rotate in place. **Arc left** and **Arc right** steer while driving. **Stop** cancels motion. **Pause** freezes simulation time. **Reset** returns both robots and the obstacles to their starting positions. Press **Play** to resume. Close Gazebo to end the demo.

Amber is the manual target. Cyan is the autonomous follower. Red cylinders travel in opposite directions and reverse at the ends of their lanes. The three dark cylinders in the default scene stay fixed. The panel reports the last visible target distance, controller execution time and filter intervention. A dash replaces the distance during occlusion. The percentage at bottom right is Gazebo simulation speed relative to real time.

The Gazebo window also accepts W to drive, A/D to turn, and S or Space to stop. The normal graphical launch uses no terminal input. Hold controls to renew motion. Key release, mouse release, leaving the pressed button or deactivating the app sends stop. The ROS driver expires unrenewed input after 350 ms of wall time. Forward speed is 0.40 m/s and turn rate is ±1.15 rad/s. For headless testing only, run.sh keeps the terminal keyboard fallback with Q to quit.

```bash
bash lesson19d/run.sh world:=occlusion mode:=hybrid_v5 seed:=51000101
bash lesson19d/run.sh world:=single mode:=classical_v4 gui:=false
```

Choose demo (default mixed arena), empty, single, multiple (static), narrow, moving (two moving cylinders only) or occlusion. Modes are classical_v4, classical_v5, hybrid_v4 and hybrid_v5 (default). Hybrid seeds are 42, 51000101 (default), 51000102 and 51000103. The headless option starts unpaused unless paused:=true is passed. The test harness starts paused until the sensor and controller publishers appear. The overlay defaults to ROS domain 78 and a user-specific Gazebo partition when unset. Direct `ros2 launch follow_sim demo.launch.py` accepts keys inside Gazebo. For separate terminals source ~/major_robot_ws/env.sh in each, then use `ros2 launch follow_sim demo.launch.py external_keyboard:=true` and `ros2 run follow_sim teleop.py --ros-args -p use_sim_time:=true`. Use only one target keyboard node so an idle driver cannot override another driver’s commands. Run only one demo on the same ROS domain and Gazebo partition.

## Reproducibility and tests

```bash
sha256sum --check --quiet lesson19d/research.sha256
bash lesson19d/check.sh all
```

The SHA-256 inventory covers the pre-existing non-hidden top-level project entries recursively, including archived code, notebooks, models, results and logs. It excludes root dotfiles, tools, caches in hidden root directories and lesson19d. Compare on the original checkout before changing line endings or generating new results. This is a local before/after baseline. The original Lesson 18 model manifest provides an independent check for the four archives.

The build copies historical Python modules, interactive app modules, model configuration, the selected four archives, their manifest and world YAMLs to ~/major_robot_ws/archive. Generated SDF, bridge YAMLs and layout JSON live under ~/major_robot_ws/src/follow_sim and are installed by ament_cmake. Change the generator in this directory to regenerate them. Set WS to another absolute Linux directory consistently across scripts to isolate another build. Only the tests instantiate an IR-SIM environment.

Run check.sh without arguments for the offline suite and SDF checks. A world and mode as arguments run a single scripted smoke case. The live test creates a separate Gazebo partition, uses ROS domain 79, and drives the actual keyboard process via a pseudo-terminal. It writes logs under ~/major_robot_ws/smoke. Keep domain 79 free. This is a functional smoke check, with no training or scientific comparison.

## Data flow

Gazebo runs the physics, two DiffDrive systems, world-frame OdometryPublisher systems, contact sensors and a GPU LiDAR. The simulated_detector process uses the scan, privileged robot odometry, static layout and moving cylinder odometry. It applies Lesson 16 geometric blocking and a 3–5 s blackout in occlusion. It publishes a time-stamped JSON measurement containing visibility and 46 floats. The autonomous_follower receives only this packet and the ROS simulation clock. The keyboard and evaluator never publish follower commands.

| Topic | ROS type | Gazebo type | Direction |
|---|---|---|---|
| /target/front and /target/rear | — | Image | GZ → GUI |
| /arena/selection | std_msgs/String | StringMsg | GZ → detector |
| /evaluation/contacts → /dashboard/contact | std_msgs/String | StringMsg | ROS → GZ |
| /target/input → /target/keypress | std_msgs/Int32 | Int32 | GZ → ROS |
| /clock | rosgraph_msgs/Clock | Clock | GZ → ROS |
| /follower/scan | sensor_msgs/LaserScan | LaserScan | GZ → ROS |
| /{robot}/odom | nav_msgs/Odometry | Odometry | GZ → ROS |
| /{robot}/tf to /tf | tf2_msgs/TFMessage | Pose_V | GZ → ROS |
| /{robot}/contacts | ros_gz_interfaces/Contacts | Contacts | GZ → ROS |
| /{robot}/cmd_vel | geometry_msgs/Twist | Twist | ROS → GZ |
| /target/measurement | std_msgs/String | | detector → controller |
| /follower/telemetry → /dashboard/follower | std_msgs/String | StringMsg | ROS → GZ |
| /follower/intervention | std_msgs/Bool | | controller → observer |
| /evaluation/contacts | std_msgs/String | | contact events → evaluator |

Robot names are follower and target. Moving disks also have odom and cmd_vel. Frames are world, follower/base_link, target/base_link and follower/laser. Inspect `ros2 topic echo /follower/telemetry`, `ros2 topic hz /follower/scan` and `ros2 topic info /follower/cmd_vel -v` after sourcing env.sh. Check for one command publisher, finite velocities and active inference in tracking. During occlusion expect recovery, no SAC call and eventual reacquisition. Physical collision reports are separate from filter interventions. Only body contact reports are counted, with possible repeated samples per collision. Missing events cannot certify collision freedom.

## Observation contract

| Zero-based slots | Meaning |
|---|---|
| 0–35 | 36 counterclockwise laser beams from −π to +π inclusive, duplicate rear endpoints, spacing 2π/35, 0.05–6 m divided by 6. Positive infinity means no return. |
| 36–37 | Target relative x forward and y left, rotated by negative current yaw and divided by √200. Distance and bearing are implicit. |
| 38–39 | Difference of world displacements per 0.1 s rotated into current follower axes, divided by 0.85. This historical scale uses 0.25 m/s for the nominal target speed. |
| 40–41 | Follower displacement projected onto previous heading per step divided by 0.6, wrapped yaw rate divided by 1.5. Initial velocities zero. Negative forward slip clips to zero as required by V2. |
| 42–45 | Forward, left, rear and right footprint-adjusted wall distances divided by 10. |
| 46–47 | Previous executed command encoded as 2v/0.6 − 1 and ω/1.5. Initial stop is [−1,0]. |
| 48–49 | Current encoded classical action appended by the archived controller when calling SAC. |

The detector and controller each keep only the most recent measurement. The detector clips to the historical normalized bounds and produces float32 features. On loss, the archived detect function drops target features and rebuilds obstacle-only returns from visible-world geometry, including obstacles behind the target. The original Observer predicts from prior detections and ego motion. During recovery the archived search and confirmation path bypasses SAC. The detector uses original finite differences at reacquisition. Hidden target coordinates never appear in the packet. The original tracker, V4 Guarded or V5 Reserve, residual limits ±0.10 m/s and ±0.30 rad/s, 0–0.6 m/s and ±1.5 rad/s physical bounds, and 1.0 ± 0.20 m goal are retained. Measured following performance is outside this smoke test.

## Physics assumptions

The circular radii (0.20 m cyan, 0.25 m amber), start poses (2,5,0) and (4,5,0), and obstacle presets come from Lesson 18A. Each new 4 kg cylindrical chassis starts 90 mm above ground with height 140 or 260 mm. Each of two wheels weighs 0.25 kg, with 60 mm radius, 35 mm width and 300 mm axle track. Local solid cylinder moments are m(3r²+h²)/12 about transverse axes and mr²/2 about the symmetry axis. Wheel friction coefficients are 1.2, ground and chassis 1, sliding caster contacts 0. The two fixed caster spheres approximate passive supports. These are simulation assumptions. Wheel dynamics, slip, contact, 5 ms physics integration, rendering and asynchronous ROS delivery differ from Euler integration. Low physical walls leave wall sensing to the four dedicated rays. The 280 mm scan plane clears the follower and intersects the taller target. The moving world uses velocity-controlled physical cylinders, which can be displaced by contacts. A GUI reset may require a fresh launch if plugins do not restore their state.
