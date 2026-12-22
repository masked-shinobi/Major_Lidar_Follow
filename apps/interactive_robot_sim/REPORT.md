# Lesson 18A implementation and verification report

**Autonomous Moving-Target Following Using Deep Reinforcement Learning**  
**21 December 2026 · Windows · CPU · Qualitative desktop simulation**

The application is in `D:\MAJOR PROJECT\apps\interactive_robot_sim`. It defaults to Hybrid V5 with seed 51000101, selected in advance for demonstration. The default arena uses multiple static obstacles. No packages were installed. The app uses the existing pygame 2.6.1 installation for rendering and input and Tk for the recording picker.

## Launch and controls

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "D:\MAJOR PROJECT\apps\interactive_robot_sim\launch.ps1"
```

Select **Start** or press **P**. Hold **W / ↑** for 0.40 m/s forward motion and **A / ←** or **D / →** to turn at ±1.15 rad/s. Simultaneous input drives an arc. **S / ↓ / Space** stop both target axes. **P** toggles pause, **R** resets, and **Esc** closes the simulator. Losing focus clears the keys and pauses. The target uses World 05's differential drive and forward-only limits. At a wall, the app suppresses a translation that would put its footprint outside the box and preserves turning. IR-SIM handles physical contacts. A collision, boundary violation or separation over 6 m freezes the final frame until a manual reset or new session.

Select empty, single static, multiple static, narrow passage, moving obstacles, target occlusion or custom layout. In Ready, **Edit layout** enables click to add, drag to move and right-click to remove a disk. **Finish layout** creates a validated world. Custom disks have a fixed 0.36 m radius and 0.10 m minimum initial surface gap from other disks, walls and both robots. The moving preset uses two vertical shuttles that reverse before reaching a wall. The occlusion preset adds a two-second detector blackout starting at tick 30. All presets use the original geometric detector.

## Implementation

- [Live simulation](simulation.py) adapts the Lesson 18 scheduled input boundary to accept one manual or replayed target command per IR-SIM step. It preserves the follower action, object IDs, original 0.20 m and 0.25 m robot radii, measured motion, 36 LiDAR rays, collision flags and contact partners. The underlying V3 environment and `_V4Task` use the archived common reward. Only the live instance extends the episode limit beyond 150 ticks.
- [Controller and detector](../../src/environments/target_occlusion.py) receive the same 48-component V4 frame through the historical detector and observer. The classical function reads 42 components. Its encoded command appends two entries for the deterministic 50-input SB3 SAC actor. Scaled residual limits are ±0.10 m/s and ±0.30 rad/s. The candidate is clipped to 0–0.6 m/s and ±1.5 rad/s. Classical modes pass no policy and produce exact zero residuals.
- Hybrid V3 uses the original `VisibilityEnv` and V3 tracker. The V4 and V5 modes use the existing `CandidateEnv` adapters with `Guarded` and `Reserve`. During loss and pending confirmation the original causal observer and search routine take over, bypassing SAC. Hidden target truth is available to simulation, scoring and optional debug rendering. The hidden detector frame removes target returns. The default measured trail preserves gaps through reacquisition.
- [Dashboard](dashboard.py) displays measured and estimated positions, headings, the 0.8–1.2 m following band, trajectories, LiDAR, visibility, recovery and filter decisions. Motion rows show target command, classical base, scaled SAC residual, clipped proposal and final command. Tracking error is the absolute difference from 1 m. Following and MAE average over executed ticks after reset. The minimum follower gap includes swept disk distances and footprint-adjusted wall clearance.
- [Session lifecycle](session.py) schedules a 0.1 s integration and reports start-to-start time, SAC inference, simulation step cost and missed wall deadlines. Overruns skip wall-clock slots while preserving the integration interval. Model or controller changes create a fresh simulator, observer, tracker, command state and counters. A bounded display history retains up to 1,500 samples, with a full streaming export when armed.

## Model compatibility

All four 80,000-step checkpoint files matched the full SHA-256 entries in the [production evaluation manifest](../../results/metrics/target_occlusion_multiseed_49e900b49b3d/model_manifest.json). Each loaded on CPU, passed the original Lesson 18 model and training-counter checks and generated a nonzero residual on a real observation. Checks include 19,750 updates, 50 inputs, two actions and the 64 × 64 ReLU architecture. The app uses one PyTorch CPU thread. Hash prefixes below identify the verified files.

| Actor | Seed | SHA-256 prefix |
|---|---:|---|
| Historical Hybrid_080000 | 42 | 92673db5b30572de |
| Production 1 | 51000101 | cd44bd4c90e8587b |
| Production 2 | 51000102 | 2404d728e887e133 |
| Production 3 | 51000103 | 078d5d9970aa77b2 |

## Verification findings

| Check | Result |
|---|---|
| Existing regression suite | 238 passed |
| New app checks | 34 passed |
| Final combined run | 272 passed in 131.97 s. Two Gymnasium wrapper warnings and one pygame dependency deprecation warning |
| Historical integrity | 2,604 files hashed before and after, zero additions, removals or content changes in the checked inventory |
| Live vs original Lesson 18 loop | 60 consecutive Hybrid V5 steps matched both poses, executed commands, recovery states, interventions and filter modes on the scripted occlusion path |
| Extended horizon | 160 uninterrupted Classical V5 ticks in the empty world. Research horizon still 150 |
| Collision | Driving straight into the single static disk ended the session at tick 36. The target contact and termination persisted in the final frame and export |
| Replay | Same-model replay reproduced both trajectories exactly for the 60 recorded ticks. Classical V4 reproduced all 60 target poses with zero SAC residual |

The standalone desktop smoke test used scripted pygame key events and an offscreen SDL display. It drove straight, steered left while moving, then stopped before the blackout. The real Hybrid V5 controller recorded **38 active inference ticks**, **29 safety interventions**, zero unresolved decisions, zero collisions and zero boundary violations. The observer logged loss at tick 30, prediction at 31, search at 45, reacquisition at 52 and tracking again at 53.

The mean tick interval was **99.95 ms** with **zero missed deadlines**. The mean simulation step cost was **9.67 ms** and mean inference during active ticks was **1.54 ms**. The six-second path yielded 0% in-band following and 0.5465 m MAE. A separate 86-tick multiple-obstacle drive yielded 22.09% in-band following with zero missed deadlines. These short paths exercise controls and recovery. Lesson 18 scientific scores remain in the [research report](../../docs/lesson18_consolidated_results.md).

The [targeted tests](test_interactive.py) cover input, limits, editing, all worlds, all controller choices, checkpoint validation, 50-feature inference, exact classical bypass, hidden frames, live commands, pause, focus, reset, timing, collision handling, metrics, export failures, replay and integrity. The full inventory covered source, tests, notebooks, models, logs, checkpoints, simulations, results, docs, scripts, configs and experiments, excluding Python caches and Jupyter checkpoint directories. The PowerShell launcher's argument forwarding was checked with `--help`.

## Record and compare

While **Ready**, click **Record**, then start. Reset, close, change configuration or reach a terminal state to finalize. The console prints the unique export directory beneath `D:\MAJOR PROJECT\interactive_sessions\`. Each export includes controller and model metadata, world YAML, timestamped target requests and commands, all follower command stages, actual trajectories, tracking metrics, recovery and safety flags, contact IDs, timing and a summary.

Choose **Replay…** and open the completed `session.json`. Select the intended controller and seed before starting. Changing just the controller or seed rewinds the same command stream. Record each comparison to a separate folder. **Exit replay** restores manual control. The [usage guide](README.md) covers launch options and the export schema.

## Screenshots and limits

[Live tracking](screenshots/tracking.png) · [Occlusion and prediction](screenshots/prediction.png) · [Obstacle editor](screenshots/editor.png) · [Collision termination](screenshots/collision.png)

These screenshots came from the pygame drawing surface with real simulator states. Physical keyboard handling, desktop focus changes and the native file picker still need an on-device user trial. Automated checks used injected key and focus events. Timing depends on host load. Replay uses the same fixed timestep and commands, and comparisons may end at different ticks after a collision or loss. Exact reproduction across software or hardware changes is unverified. The app uses locally available research artifacts. ROS 2, Gazebo and physical deployment are outside Lesson 18A.
