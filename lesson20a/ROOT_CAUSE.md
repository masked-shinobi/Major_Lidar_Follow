# Lesson 19F evidence audit

The corrected production population is [runs/full](../lesson19f/runs/full/REPORT.md) under Lesson 19F. Its 240 episodes yielded 238 safe completions, zero execution errors, zero target contacts and zero boundary violations. The earlier production.sha256 in Lesson 19F belongs to the 19E archive. It was checked there. The new history.sha256 covers the corrected run itself.

## Dynamic crossing

Both Hybrid V4 and Hybrid V5 hit disk0 on dynamic-4-F, tick 114. Offline sensor replay reconstructed the same commands and decisions. Fresh corrected-bridge Gazebo runs reproduced both collisions, with first native follower body contact at simulation 11.465 s, including the 0.1 s warmup. Maximum follower pose-vector difference across ticks was zero for V4 and 9.1e−15 for V5. The independent geometric evaluator found −0.624 mm follower/object0 signed clearance. See [checks](checks.log), [V4](hybrid_v4.csv), [V5](hybrid_v5.csv) and [fresh native evidence](runs/replay/failures.json).

* On ticks 92–100 the robot repeatedly selected arcs and turn-then-drive actions. At tick 96 it requested zero forward speed and +1.50 rad/s. World displacement indicated 0.130 m/s and −1.189 rad/s. Similar opposing rotation persisted through tick 100. Command echo checks passed. The 20 physics substeps per interval, planar wheel model and command echo do not establish wheel traction or actuator tracking. The sampled motion contradicts the assumed instantaneous response. The traces cannot distinguish all substep causes such as slip, loss of wheel support or plugin dynamics.
* At tick 96 the selected plan had +0.185 m minimum obstacle slack. At 103 this reached −0.043 m with 0.227 m actual disk gap. The estimator repeatedly changed track quality. At 104 and 105 it found positive slack again, issuing 0.6 m/s. At 106 the robot still moved at 0.346 m/s against zero requested translation. Decisions were unresolved at 103 and 106–114. From 108 the follower commanded a stop with the disk still moving toward it at 0.19 m/s along world +y. At 108 the estimated one-step disk gap was 0.094 m versus 0.095 m swept, but stopped-plan obstacle slack was −0.519 m. At 113 the actual gap was 9.4 mm. A short-range estimate could be accurate while the remaining route was unsafe.
* At 114 the follower was at (5.948, 5.521), disk center at (6.220, 5.032). Nearest raw ray was 0.211 m at −97.7° against a front-sector minimum of 1.777 m. The visible target had zero observer inflation. Classical (0, 1.281) plus scaled residual (0.090, −0.065) proposed (0.090, 1.216). Forecast and LiDAR rejected it. The executed command was (0, 0). The obstacle overtook a nearly stationary follower. No loss or recovery occurred. V5's target-specific reserve did not change the outcome.
* The offline witness samples 15 constant arcs over two seconds from each post-step pose using disk0 motion only. Its best future sampled gap fell from 0.298 m at 96 to 0.120 m at 103 and 0.002 m at 113. These optimistic samples omit other bodies, braking, command delays and shield margins. They cannot prove a feasible escape or global inevitability. The actual V6 regression provides evidence that changing earlier decisions can avoid this instance. It first yielded at 68.
* The reconstructed one-step estimate uses the minimum tracked disk endpoint gap after Euler translation. It can switch track identity. The comparison column is the swept gap for actual object0. Slack is the original scorer's minimum inflated obstacle margin along its chosen plan. It is a different quantity. No claim of calibrated error or isolated causal attribution to the actor follows.

## Flag membership and missed tracking

[All 65 flags](flags.csv) retain exact unresolved ticks and event-level censor reasons. Membership was asserted against failures.json for every record. The disjoint counts are 29 unresolved only, 21 unstable only, 6 unresolved and unstable, 4 unconfirmed only, 3 unconfirmed and unstable across distinct losses, and 2 collision plus unresolved. Unconfirmed means no confirmed reacquisition. Unstable denotes confirmed reacquisition without five stable ticks before censoring. Censoring need not mean permanent loss. These are observed failure mechanisms. A unique deeper physical cause cannot be inferred for every flag.

[All 240 condition records](conditions.csv) give executed ticks and missed-only counts. Multiply by 0.1 s. Conditions overlap. Avoidance is a LiDAR or obstacle rejection reason, ineffective motion is commanded speed below 0.05 m/s while far, oscillation is successive angular command product below −0.04, and open/aligned means visible, nearest beam above 0.85 m and absolute bearing below 0.35 rad. Recovery covers observer recovery including confirmation. Event fields retain the time to subsequent stable following. Distance is post-step, visibility and action are pre-step. Missed time after early termination is excluded here and counted against the horizon score.

| Hybrid V4 missed seconds | IR | Gazebo | Gazebo below 20% following |
|---|---:|---:|---:|
| Total executed outside band |223.0|222.5|99.6|
| Too far |219.2|220.6|99.6|
| Too close |3.8|1.9|0|
| Hidden |15.2|20.1|10.5|
| Avoidance proxy |34.9|31.3|11.5|
| Intervention |41.6|37.3|12.1|
| Unresolved |3.8|4.3|1.0|
| Recovery |16.6|21.5|10.9|
| Angular reversals |4.5|3.9|1.2|
| Ineffective motion proxy |7.2|11.9|8.3|
| Open and aligned |159.1|157.3|71.6|

Zero Gazebo V4 following occurred on dynamic-4, empty-4, occlusion-3, occlusion-4 and single-4 (all -F). Multiple-3 and single-3 scored 2.67% and 9.33%. On empty-4 ticks 41–150 mean commanded follower speed was 0.332 m/s versus target 0.338 m/s despite mean normalized linear residual +0.947. Final distance was 1.246 m. Both simulators show prolonged excess distance even without loss. Catch-up speed under the existing proposal and shield is the main tracking issue. Speed saturation above 0.59 m/s accounts for 50.9 missed seconds in each simulator. Blind translation would address a much smaller subset with additional collision exposure.

## Odometry

The matched estimator subtracts the initial world position and compares local wheel translation only at matching stamps with zero initial yaw. Gazebo V4 episode-average error was 0.223 m, with descriptive Pearson correlation −0.141 against following across 30 cases. Collision-run disagreement changed from 0.308 m at tick 96 to 0.063 m at contact. Wheel data are logged after sampling. The inherited detector uses pose differences and LiDAR and never feeds wheel position to the policy. Direct wheel integration error cannot drive this loop. Shared motion disturbances may affect both measurements and tracking. No verified integration defect justified a correction.
