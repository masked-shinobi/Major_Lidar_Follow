# Sensor-only candidate formulations

The controller samples at Δ = 0.10 s. The detector packet, observer, action decoder, 50-dimensional SAC inputs, classical input features, frozen actor and residual scales are inherited. All new output passes the original V3 predictive admission and separate short-horizon V2 wall and LiDAR rejection. The corrected native contact bridge and independent swept geometry remain in the evaluator.

## Adaptive tracking

With target position p in the follower frame, range d = ‖p‖, direction n = p/d and alignment c = nₓ, the first-order range model is

```text
ḋ ≈ nᵀuₜ − v c
uₜ = measured planar relative displacement velocity + estimated ego translation
v_classical,new = [median₃(nᵀuₜ) + 0.65 s⁻¹ (d − 1.0 m)] / c
v_request = clip(v_classical,new + 0.10 m/s · a_linear, 0, 0.60 m/s)
```

The relative velocity already expresses the latest displacement in current body axes. The estimator uses the inherited ego translation compensation. The actor observes the original classical command. Its linear output is added once. The candidate preserves the admitted angular command, including the original angular residual. This gives a bounded speed request grounded in radial target motion and a nominal exponential convergence law. The SAC term, saturation and physical tracking error perturb the nominal convergence.

The controller needs three consecutive valid radial samples spanning at most 0.16 m/s, a confirmed visible target, d > 1.10 m, |bearing| ≤ 0.35 rad, minimum LiDAR range > 0.85 m and an unmodified admitted V4 decision. A request must differ by at least 0.01 m/s to be screened. A rejected request leaves the inherited command. The 1.10 m activation threshold is separate from the 1.0 ± 0.20 m scoring band. Target acceleration, delayed motion and clipping limit the value of these samples. No world-state measurements enter the controller.

## Selective predictive safety

Start with V5, which inherits V4 nominal tracking and provides the target restart reserve. During restart or recovery, V5 keeps priority. In ordinary operation wake the continuation check for V6's crossing prediction, a nearby moving track, or a nearby track with material ego command disagreement. The proximity thresholds are 1.60 m for a moving track and 0.85 m for a track with disagreement, measured to the obstacle surface. The ego disagreement thresholds are 0.12 m/s and 0.60 rad/s. The predictive model evaluates zero, straight commands, arcs and turn-only commands alongside the inherited choice.

For each first command, evaluate two Euler trajectories. The nominal trajectory repeats the command for 1.5 s, then holds the endpoint for 1.5 s. The delayed trajectory uses the last measured body twist for the first two ticks and otherwise follows the same schedule. For each translated disk center q + t u, the sampled margin is

```text
g(t) = ‖x(t) − (q + t u)‖ − r_f − r_o − padding
       − track_uncertainty(t) − 0.5 Δ (V + U)
       − [0.02 m + s (|v_meas−v_prev| + 0.5 V |w_meas−w_prev| s)]
s = min(t, 0.30 s), V = 0.60 m/s, U = 0.24 m/s
```

The position term integrates capped-duration longitudinal disagreement and a first-order heading deviation. The obstacle allowance uses inherited track-quality, missed-frame and velocity growth. A positive minimum across both trajectories and all tracks is a sampled obstacle-continuation witness. A stopped plan is subject to the same criterion with the obstacle still moving. The original independent filter screens each candidate against the target, wall and beams. Replace the inherited decision only if the margin exceeds 0.025 m and improves on the inherited margin by more than 0.04 m. Rank admissible alternatives by capped margin and deviation from the inherited command. If none qualifies, retain the inherited action and record the blocked search.

The risk state enters below 0.025 m, stays active through the intermediate band and clears after three low-risk ticks above 0.10 m or without a relevant trigger. V5 restart decisions reset this state. The hysteresis helps maintain a consistent decision threshold through short track fluctuations. It does not lock an action when new measurements invalidate its continuation witness.

The bounds are conditional on a short reaction transient, approximately planar motion and the fitted tracks representing actual obstacles. The world displacement telemetry can exceed the clipped sensor bounds or contain unobserved lateral motion. Yaw and wheel response can disagree for longer than two ticks. LiDAR segmentation, target-return masking, false track motion, missing obstacles and unsampled trajectories remain failure modes. The stop tail is a finite prediction and the finite action library cannot establish escape completeness. These are risk heuristics with independent evaluation, without a collision-avoidance guarantee.
