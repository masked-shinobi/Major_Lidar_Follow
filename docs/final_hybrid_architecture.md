# Final moving-target-following architecture | Lesson 17

## Research question and status

A differential-drive robot must keep its center 1.0 m from a moving target,
within 0.2 m tolerance, while avoiding obstacles, walls and the target itself.
The controller uses instantaneous observations and causal memory. Safety,
tracking and post-loss stability are separate outcomes. V5 with the frozen
residual and original search is the primary **simulation research candidate**.
V4 is the main safety comparator. Neither has physical deployment approval.

In target_occlusion_robust_20261220_191558_157cc877 both V4 and V5 completed
120/120 independently sampled episodes safely. V5 resolved both archived
collision cases and raised mean minimum clearance from 0.3648 to 0.3933 m.
Following was 60.0833% vs 61.0556%. The paired difference was -0.9722
percentage points with 95% interval [-2.1892, 0.3444]. The adverse bound
crossed -2.0, so formal acceptance remained inconclusive. That experiment
did not isolate the residual. Lesson 17 registers new comparisons.

## Execution order

```mermaid
flowchart TD
    S[IR-SIM and scheduled world] --> D[Ideal detector and scan masking]
    D --> O[Observer and confirmation state]
    O -->|Confirmed| C[Classical feedback]
    C --> X[48 inputs plus two classical commands]
    X --> P[Frozen deterministic SAC or zero residual]
    P --> M[Scale residual, add and clip]
    C --> M
    O -->|Loss or pending confirmation| R[Original search or stop request]
    R --> G[V3 prediction and command selection]
    M --> G
    G --> H[V4 restart protection when enabled]
    H --> J[V5 turn reserve when enabled]
    J --> A[Execute one bounded command]
    A --> S
    S --> E[Reward and offline metrics]
```

Disabled overlays pass through. V4 and V5 submit their own proposals to V3
for validation and retain the prior command if rejected. The observer,
V3 track history and optional V4/V5 memory are recreated per episode.
Only the simulator and scorer receive schedules, contacts and target truth.
Controller code receives the filtered frame and visibility bit.

## Simulator and observations

World 05 supplies the 10 by 10 m box, circular radii 0.20 m (follower) and
0.25 m (target), and a noiseless 36-beam full-circle scan. Each 0.1 s
Euler step translates by 0.1 v [cos(yaw), sin(yaw)] then adds 0.1 w to yaw.
The run ends at contact, boundary violation, separation over 6 m or 150 steps.
The 6 m task-loss termination is distinct from a missing detection.
World commands are replayed through ScheduledV3 and the original _V4Task.

Zero-based SAC input layout, float32, with normalized ranges clipped as in
the V2 and V4 implementations:

| Indices | Meaning | Normalization |
|---|---|---|
| 0-35 | LiDAR, -pi to pi inclusive, duplicated endpoint | 0.05 to 6 m divided by 6 |
| 36-37 | target minus follower position in current body axes | divide by sqrt(200) m |
| 38-39 | displacement-derived relative velocity in current axes | divide by 0.85 m/s, clip to [-1,1] |
| 40-41 | measured forward and angular velocity | divide by 0.6 and 1.5 |
| 42-45 | footprint-adjusted wall rays forward, left, back, right | divide by 10 m and clip to [0,1] |
| 46-47 | previous executed command | (2v/0.6 - 1, w/1.5) |
| 48-49 | current classical recommendation | same encoding |

The classical function sees the first 42 entries. The detector provides
relative kinematics in simulation, with zero initial displacement history.
A timed blackout removes the detector for [start,end). Geometric occlusion
uses intersection of a center-to-center segment with an obstacle disk,
including tangency. Hidden frames simulate obstacle-only rays. This removes
target echoes and shadows, can reveal obstacles behind the target and is
an idealization. Physical sensing, recognition and data association with a
particular human or robot are outside the experiment.

## Classical feedback, actor and actuation

For bearing b and distance d, evaluate b, then alternating clockwise and
counterclockwise offsets in 10 degree increments through 180 degrees.
Wrap each heading to [-pi,pi). For each LiDAR hit below maximum range,
project onto the candidate direction and its normal. Clearance C is the
minimum positive longitudinal projection with absolute lateral projection
below 0.34 m, default 6 m. Use the first heading h with C(h) >= 0.76.
Otherwise use the longest corridor for steering and set speed to zero.
C(0) is forward clearance. With measured speed u and yaw rate r,

    scale = clip((C(0) - 0.30 - 0.20 u) / 0.55, 0, 1)
    v_c = clip(d - 1, 0, 0.6) scale max(0,cos(h))
    w_c = clip(2.8 h - 0.12 r, -1.5, 1.5)

The 50-input SB3 SAC MLP flattens the input, applies two 64-unit ReLU
layers and has separate 2-output mean and log-standard-deviation heads.
Deterministic inference uses the squashed mean. Two training critics each
receive 52 values (state and action), use two 64-unit ReLU layers and
output a scalar. They do not select evaluation commands.

    a = deterministic residual in [-1,1]^2, or exactly (0,0)
    v_p = clip(v_c + 0.10 a_0, 0, 0.60) m/s
    w_p = clip(w_c + 0.30 a_1, -1.50, 1.50) rad/s

Safety may replace this proposal. The proposed residual, the post-clipping
change and the executed action are logged separately. No actor is invoked
in Classical V5 or while confirmation is pending.

## Estimation and original recovery

With body displacement velocity y, ego speed u and heading increment q,
target velocity is y + u [cos(q), -sin(q)]. At visibility loss the
observer stores the last measurement and recursively updates

    p' = R(-q) (p + dt (v_target - [u,0]))
    v_target' = R(-q) v_target
    sigma = 0.12 * hidden_seconds

After 15 hidden ticks target velocity is set to zero, while ego compensation
continues. Without an initial detection the observer uses zero range and
velocity. The first hidden frame enters TARGET_LOST, followed by PREDICTION
through tick 15 if a prior exists, then SEARCHING. Detections refresh the
estimate, but recovery remains active until three consecutive detections.
The third produces REACQUIRED and enables normal control. The next visible
frame is TRACKING. A hidden frame interrupts confirmation.

Recovery uses zero classical fallback and no residual. Stop requests (0,0).
Search takes the estimated bearing, adding alternating +/-0.8 rad offsets
in SEARCHING with sign (-1)^floor((age-1)/14). It clips 1.3 times that
angle to +/-0.65 rad/s. Speed is min(0.18 exp(-3 sigma), max(0, ||p||-1-sigma)).
It requests zero translation on TARGET_LOST, at absolute aim over 0.6 rad
or when the minimum range among beams with forward cosine above 0.75
is below 0.8 m. Both proposals pass through every enabled protection.

## Safety filters

**V3.** Associate ego-compensated LiDAR clusters, using circle fits and
larger allowances for sparse or missed tracks. The motion estimator masks
likely target returns while the stationary guard retains raw hits.
Estimate turn from successive measured target velocities after ego
rotation, clipping to +/-0.65 rad/s. Sum dt R(k dt turn) v for k=1..15
to project the target. At time t, subtract radii, 0.05 m margin, 0.025 m
sampling allowance and 0.5 (0.09) t (t+dt) plus observer sigma from
predicted center distance. The first velocity allowance is 0.4 t instead.
Wall checks use a diamond inside footprint-adjusted rays. Stationary scan
buffers include angular sampling and half-step travel. Obstacle forecasts
can extend the 15-tick plan by 15 stopped ticks. Tentative tracks use
shorter checks. Try proposed then nominal command, then sample stops,
arcs and turn-then-drive sequences. Select a feasible ranked plan or
mark unresolved and use the guarded best-slack fallback or stop. Execute
only its first command. A stopped follower can still be struck.

**V4.** For a hidden, last-measured stationary target (speed <= 1e-5)
test distance minus 0.45, 0.075 and 0.6 times (hidden seconds + 1.5).
If nonpositive, consider turning away at 1.5 rad/s, then driving at
0.6 m/s when p_x <= -||p||/2. A last moving velocity projected outward
above 0.04 m/s at loss keeps V3 in charge. The V3 scorer and short guard
must accept the replacement. V4 retains this measured direction in
ego-compensated axes.

**V5.** Keep the last detection anchor transformed by measured ego motion
only. Let L be anchor distance, theta its bearing, a hidden seconds and
u_r measured follower speed projected toward the anchor. Define

    B = 0.25 + (0.30 + 0.6 dt/2)/(1 - sin(pi/35))
    T = dt ceil(max(0,2 pi/3 - |theta|)/(1.5 dt)) + 0.075/0.30
    budget = L - B - 0.6 a - max(0,u_r) dt - c T

For visible pauses c = min(0.6, max(0, radial target closing) + 0.09)
using the remembered moving velocity. Hidden c is 0.6 regardless of prior
direction. Nonpositive budget latches preparation during a visible pause
with prior movement until visible motion exceeds 0.04 m/s. Hidden frames
also check the budget directly. Preserve V4 priority for non-outward
restart alerts, V3 interventions and unresolved decisions. Otherwise
propose a stationary turn away until |theta| >= 2 pi/3, then hold,
subject to the original checks. This is a heuristic reserve, not a proof
of recursive feasibility.

## Training, reward and evaluation

The training record is notebook 12_hybrid_residual_sac_training and
models/hybrid_residual_20261219_201427_d44b5d48/config.json. The original
training wrapper combined HybridResidualEnv with the V4 task, mixing
worlds 05-07 equally. Its short 3-tick shield checks the candidate, then
the classical fallback, then stops. The later predictive filters were
added for inference. Training used seed 42, CPU, learning rate 0.0003,
replay capacity 100000, batch 128, gamma 0.99, tau 0.005, automatic
entropy tuning, 1000 warm-up steps and one gradient update per four steps.
The run budget was 100000. The fixed Hybrid/step_080000.zip snapshot has
80000 transitions and 19750 updates. Lesson 17 only loads this snapshot.

The common reward uses e = |d-1|, actual target bearing b, executed
command changes and obstacle and boundary clearances O and W in metres.
Let P(x) = clip(1-x/0.5,0,1), with P absent for no obstacles.

    2 exp(-2e) + I(e<=0.2) - 0.2 |b| - 0.2 |dv| - 0.3 |dw|
    - 3 P(O) - 2 P(W) - 250 I(physical event) - 250 I(distance loss)

The archived Hybrid training physical penalty was 100. Evaluation uses
250 for every arm. Neither reward nor privileged metrics feed the actor.

## Registered world generator

All five arms share each YAML and schedule. Full base seed is 41700000.
Smoke uses 42700000 on separate worlds. Reuse dynamic_environment_evaluation
Design with 60 per A motion group, 5 per B obstacle group and B base +1000.
The exact vectors and digests are in scenario_manifest.json.

- Constant motion (0.25 m/s, 0.2 rad/s), indices 0..59, gives 20 worlds
  each with 0, 1 and 3 static disks by index modulo three.
- Dynamic uses five each of single, crossing, multiple (three movers)
  and mixed (two movers, one static). Full detector access is maintained.
- Varied uses indices 0..4 from gradual, stop_resume, sudden and direction.
  Change index k is uniform integer 30..40. Gradual speed interpolates
  0.25,0.25,0.38,0.12,0.25 at 0,k,k+30,k+75,149. Stop lasts 30 ticks.
  Sudden uses 35 ticks at 0.38 then 35 at 0.12. Direction uses 35 ticks
  each at -0.45 then +0.45 rad/s. Other commands use constant motion.
- Occlusion uses ten stop_resume indices 5..14, with detector loss from
  four ticks before the recorded resume command for cyclic durations
  5,15,25 ticks. Ten geometric worlds use target_occlusion_eval.geometric
  indices 0..4 and 30..34 with base +2000. Five have a static blocker and
  five a moving blocker. Initial range 2.5..2.95 m, transverse target
  speed 0.18..0.25, turn -0.1..0.1, disk radius 0.27..0.38 m, mover speed
  0.11..0.19 m/s. Exposure depends on actual paths.

The standard generator draws headings and bearing uniformly on [-pi,pi],
target coordinates in [1,9], initial separation 1.5..3 m, disk radius
0.25..0.4 m and mover speed 0.1..0.2 m/s. Disk starts are within +/-2.8 m
per axis of the initial midpoint except crossings aimed transversely at
35..65% of the initial segment after 5..9 s. Geometry requires 0.55 m
center wall margin, 0.7 m target-path clearance from the follower start,
disk wall margin r+0.45, target-path separation r+0.48, initial follower
separation r+0.60, initial sight-line clearance r+0.23 and pairwise
disk separation r1+r2+0.5. Only geometry is used for rejection. See the
generator code and config for attempt limits and exact sampling order.

## Interpretation and requirements

Use the existing Major Project - AI ML kernel on CPU. One PyTorch thread,
sequential simulator ownership and streaming trajectory writes bound memory
on the 16 GB host. No GPU or new training is required. Timing varies with
host load and simulator geometry. A control tick is 100 ms in simulation,
not a real-time deadline certification.

The classical backbone is common to all five configurations. Its standalone
value against a no-feedback policy cannot be identified here. The filter
contrasts isolate successive protections, not all shielding versus none.
Stop can be overridden by safety. A safety override can mask an ablated
component. Conditional recovery results depend on exposure and available
follow-up. Neither idealized sensing, sampled forecasts, bootstrap intervals
nor zero observed contacts justify a physical safety guarantee.

Source checks: obstacle_aware_controller.py, moving_target_following_env_v2.py,
moving_target_following_env_v4.py, hybrid_residual.py, target_occlusion.py,
dynamic_predictive_safety_filter.py, occlusion_safety_v4.py,
occlusion_safety_v5.py, occlusion_safety_replay.py and architecture_ablation.py.
