# Lesson 20A Gazebo resumption

The production evaluation stopped during startup of `51000101_dev-dynamic-4_hybrid_v4_Gazebo`. The [episode record](runs/gazebo/51000101_dev-dynamic-4_hybrid_v4_Gazebo/episode.json) shows zero steps, a zero clock, and empty scan and odometry buffers. The [server log](runs/gazebo/51000101_dev-dynamic-4_hybrid_v4_Gazebo/server.log) shows the bridge creating its ROS routes and receiving a shutdown signal about six seconds later. That interval is consistent with the fixed one-second wait followed by the five-second world-control timeout. The historical exception collapsed a request failure and a negative response into the same message, and the logs contain no service-discovery state for the original attempt.

The historical startup path treated the ROS command subscribers as its readiness signal. An isolated probe delayed only the Gazebo server by eight seconds. Both child processes were still alive when the first request took 5.001 seconds and raised the same exception. Gazebo advertised `/world/arena/control` afterward, with the simulation clock still at zero. In 14 additional sequential historical startups, two reached the first request before the service appeared and succeeded within its five-second window. One server needed forced cleanup. The host journal recorded backward wall-clock adjustments around the original failure. The logs cannot establish what delayed that original response, and contain no process crash or out-of-memory report for the failed attempt.

The [Lesson 20A backend](gazebo_backend.py) gives each attempt its own Gazebo transport partition and waits up to 30 seconds for the world-control service to acknowledge a pause-only request before sending the first multi-step request. The regular 20-iteration step still runs once per interval. The backend records process IDs, readiness, step failures, and cleanup in each attempt's server log. Cleanup signals only the process groups launched by that attempt, including groups whose launcher has already exited.

To inspect the queue, run this command from the project root.

```bash
bash lesson20a/run.sh gazebo-plan
```

To resume, run this command from the project root.

```bash
bash lesson20a/run.sh gazebo
```

The queue contains the failed episode followed by 13 unstarted episodes. The runner archives the failed attempt's entire directory under an `interrupted-*` name when it retries. It skips all 11 valid records, including the Safety V6 contact at step 145 in `dev-dynamic-0`.

## Verification

In a scratch copy, the failed Hybrid V4 episode and the following Hybrid V5 episode both reached the 150-step horizon. With the eight-second server delay, the readiness check waited 7.015 seconds after bridge settling and received its acknowledgement at simulation time zero. The following episode used a different partition and waited 0.102 seconds. Both server and bridge exited with status zero and both process groups were gone after cleanup for each episode.

The scratch run checked all 14 dispatches in order, with the first two executed in Gazebo and the remaining dispatches stubbed. It verified that the archived failure matched the original files byte for byte and that the completed Safety V6 contact was skipped and preserved. A SHA-256 comparison covered all 345 existing files in the production IR, multi-seed and Gazebo run directories. The production runs still have 90, 36 and 11 valid episodes, respectively.
