# Lesson 19F implementation

From the project root in WSL2, use the installed Linux overlay and the launchers below.

```bash
bash lesson19f/run.sh smoke
bash lesson19f/run.sh full
```

Each action resumes its own directory in `lesson19f/runs`. A lock serializes evaluation launches. Completed episodes are skipped, and interrupted or errored attempts are renamed and retained on resume. The plan is checked against the registration and installed policy digest. ROS discovery requires local interface access. Each Gazebo episode opens one headless server and bridge. BLAS and PyTorch OpenMP workers are limited to one. Allow roughly 60–90 minutes for the full run. Performance depends on WSL load.

## Data flow

- `register.py` derives five cases per category with registration seed 1906001. It varies command magnitude and obstacle placement within the historical categories. It integrates target commands using the IR-SIM 100 ms update and evaluates simultaneous shuttle movement. A 10 cm positive target clearance is required throughout the nominal path. Candidate failures, including shuttles requiring wall reversal, remain in `rejected.json`. The 30 accepted cases are frozen in `registered.json`. Registration runs before observing any policy outcome.
- `contact_routes.py` changes the two generated transport source names inside the evaluation process. The original robot models, physics, message types, ROS destination names and controller remain in place.
- `episode.py` versions the Lesson 19E evaluation loop. It takes the pre-step poses, advances the unmodified backend, then records swept signed gaps from `geometry.py` for every relevant pair. The independent evaluator never supplies a policy observation. Physical contact messages, robot ownership flags and geometric overlaps survive independently in each trace.
- The common stopping rule is the first completed control interval containing native contact, geometric touching/overlap, boundary violation or the existing loss criterion. A native hit takes precedence in the reason field. The raw fields retain simultaneous events. A strictly positive gap under 1 cm is proximity only. `within_1cm` is an inclusive risk category covering both proximity and hits, based on a gap strictly below 0.01 m. The separate positive_gap_under_1cm field records any strictly positive sub-centimetre gap, even when another pair contacts.
- `evaluate.py` reuses the statistical analysis and recovery definitions from Lesson 19E. Following uses the fixed denominator of 150, and distance MAE uses executed ticks. Completion means reaching tick 150 without a terminating event. The summary preserves native robot ownership, all geometric pair classes, minimum all-body clearance and the original follower clearance. Paired differences resample matched scenarios 5,000 times with percentile 95% intervals. Missing or censored endpoints remain explicit. An interval including zero is inconclusive.
- `audit.py` joins all historical records to the frozen plan, checks every trace against registered commands, audits world placement and bridge configuration, and checks the production byte snapshot. `wheel.py` compares timestamp-matched follower wheel and world tracks. The historical layouts all start at zero yaw.
- `replay.py` fixes follower actuation to zero and plays the registered target schedule. Run `bash lesson19f/run.sh replay` for historical routes or prefix it with `CORRECTED_ROUTES=1` for corrected routes. `bash lesson19f/run.sh contact_probe` checks both body sensors with deliberate follower–target contact. New replay attempts use distinct directories. `replay_analysis.py` reproduces the comparison of the two recorded runs identified in the report.

Individual corrected-route replay cases can be selected by historical ID. For example, `CORRECTED_ROUTES=1 bash lesson19f/run.sh replay multiple-0 occlusion-1 occlusion-2` reproduces the contact, control and grazing comparison. The audit's per-episode `failure_evidence` includes the censored recovery records and all unresolved decision ticks.

Run the integrity checks from the project root.

```bash
(cd lesson19e/runs/full-1797915576310216453 && sha256sum -c --quiet ../../../lesson19f/production.sha256)
sha256sum -c --quiet lesson19d/research.sha256
```
