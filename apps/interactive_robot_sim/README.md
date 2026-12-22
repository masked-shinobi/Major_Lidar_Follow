# Lesson 18A · Interactive target following

Drive the amber target in a 10 × 10 m IR-SIM world. The cyan follower runs the project's existing obstacle-aware controller, optional frozen residual SAC, target observer and predictive safety filter. This desktop demo uses the local research artifacts and a separate session store.

![Tracking in a multiple-obstacle world](screenshots/tracking.png)

## Start on Windows

Run this from PowerShell in any directory.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "D:\MAJOR PROJECT\apps\interactive_robot_sim\launch.ps1"
```

The script uses the existing project virtual environment. An alternative from the project root is

```powershell
& .\.venv\Scripts\python.exe -B -m apps.interactive_robot_sim
```

Choose **Start** or press **P**, then hold **W** to drive. Release W to stop translating. Combine **W** with **A** or **D** to steer. For a quick recovery demo select **Target occlusion** and let the detector blackout run from 3 to 5 seconds. The first launch loads the local Python libraries and model before the window opens.

| Control | Effect |
|---|---|
| W or ↑ | Forward at 0.40 m/s |
| A or ← | Rotate left at 1.15 rad/s |
| D or → | Rotate right at 1.15 rad/s |
| S, ↓ or Space | Stop both target axes while held |
| P | Start, pause or resume |
| R | Reset to Ready at the start poses |
| Escape or close | Finalize an active export and exit |

Opposite turns cancel. A stop key takes priority. World 05 has a zero minimum forward velocity. Translation stops before crossing the target footprint boundary, and turning remains available. Physical collisions end the session and leave the final frame visible. A boundary violation or separation over 6 m also ends the session. Losing focus pauses and clears all keys. Resume with P and press the movement keys again.

## Set up a session

Click the left or right half of a selector to cycle choices. A change resets the simulation, observer, filter memory, controls, trails and counters. **Hybrid V5 with seed 51000101** is the predetermined startup configuration. The initial world has multiple static obstacles.

- Classical V4 and V5 bypass SAC. Hybrid V3, V4 and V5 use the selected 80,000-step model. The historical seed is 42. New seeds are 51000101, 51000102 and 51000103.
- Choose empty, single static, multiple static, narrow passage, moving obstacles, target occlusion or custom layout. Moving disks travel vertically and reverse before reaching the wall. All worlds use geometric line-of-sight detection. The target occlusion world also blocks the detector at ticks 30–49.
- While Ready, **Edit layout** opens the custom workspace. Click to add a static disk, drag to move it, or right-click to remove it. Each disk has radius 0.36 m. The editor requires a 0.10 m surface gap from walls, other disks and both fixed robot starts. Invalid drops preserve the last valid layout. **Finish layout** applies it. R cancels pending edits. A recording saves the layout with the session.

[Editor screenshot](screenshots/editor.png) · [Prediction screenshot](screenshots/prediction.png) · [Collision screenshot](screenshots/collision.png)

## Read the dashboard

The 36 LiDAR rays show the controller's sensor frame. The distance band spans 0.8–1.2 m around the follower. A dashed violet circle marks the causal estimate during occlusion when a prior detection exists. An amber ring around the follower indicates a safety intervention. Safety and recovery states are displayed independently. Each visualization layer can be switched on or off. **Hidden target truth** enables an evaluator-only amber marker and the complete target trail during gaps. Display switches have no connection to robot commands.

Distance, error, running following percentage, running mean absolute error and clearance use simulator truth for scoring. The counters start after reset and include all executed ticks, including occluded ticks. Minimum clearance is the smallest follower gap to walls, obstacles or the target so far, including swept disk gaps. A target–obstacle collision can occur while the follower still has clearance. Motion values are linear m/s and angular rad/s. The SAC row shows the scaled residual before command clipping. In recovery, the proposal comes from the original search routine.

A tick integrates 0.1 s. The display shows the observed wall interval between successive tick starts, prediction time, total simulation step time and missed 100 ms deadlines. The clock skips overdue wall slots without advancing the simulation through unexecuted ticks. Rendering and disk writes are outside the step timer. The visible trails retain at most 1,500 samples per robot. Recordings keep every tick.

## Record, export and compare

1. While **Ready**, click **Record**. Start the session. **REC** shows recording is armed. It stays armed for later runs until toggled off while Ready.
2. Stop with R, change a selector, exit or allow the session to terminate. Each export gets its own folder under `D:\MAJOR PROJECT\interactive_sessions\`. The console prints the path. Pause preserves the current recording.
3. Click **Replay…** and open a completed recording's `session.json`. Select the same controller and seed for a reproduction, then choose **Start replay**. Replay uses the recorded layout and target requests. The current controller computes every follower action again.
4. Change the controller or seed to rewind the loaded replay. Start again and compare the two summaries. Enable Record before replay to export the comparison. **Exit replay** returns to manual operation. Changing worlds also leaves replay mode.

Each folder contains `session.json` with configuration, selected seed and active model hash, `world.yaml` with the IR-SIM setup, `ticks.jsonl` with an initial frame and timestamped commands, poses, sensors, recovery, safety decisions, contacts and timing, and `summary.json` with the end reason and totals. Only completed, nonempty exports can replay. Timing and wall timestamps vary. Different controllers may cause earlier physical termination.

The launcher accepts `--record`, `--controller "Classical V5"`, `--seed 51000102`, `--scenario "Moving obstacles"` and `--replay "path to session.json"`. The project environment must contain pygame, Tk for the file picker, IR-SIM, Stable-Baselines3, PyTorch and the existing project dependencies. The repository includes the hybrid configuration, Lesson 18 evaluation manifest and four checkpoints used by the interactive simulator.

## Verification

From the project root run the original suite and app tests together.

```powershell
& .\.venv\Scripts\python.exe -B -m pytest tests apps/interactive_robot_sim/test_interactive.py -q -p no:cacheprovider
```

[Implementation and verification report](REPORT.md) · [Research architecture](../../docs/final_hybrid_architecture.md)
