# Controller and diagnostic rationale

## Baseline

The Linux archive supplies the same controller modules as the 19F launcher. The detector returns 36 rays, target position and relative velocity, ego speed and yaw rate, and four wall features. Two previous action coordinates and the encoded classical action complete the frozen 50-input SAC policy. The observer censors hidden target features, predicts for up to 15 ticks with growing uncertainty and waits for three visible samples. Search uses directional rotation and bounded confidence-weighted translation. During recovery the actor is suppressed. Five confirmed in-band samples establish stable recovery.

For a classical command b and actor output a in the unit box, V4 forms

    u = clip(b + diag(0.10, 0.30) a, [0, -1.5], [0.6, 1.5]).

V3 scores target forecasts, tracked circles, LiDAR and walls, with fallback, arcs, turn-then-drive and a stopped tail. V4 adds the hidden restart envelope. V5 adds an earlier turn reserve for stationary or hidden targets. The 0.20 and 0.25 m robot radii, 60 mm wheels, 300 mm separation, limits and sensors are unchanged. A positive forecast margin is conditional on track quality and realized motion.

## Isolated challengers

**Tracking** inherits V4. For visible confirmed target position p, distance d, bearing θ, estimated target velocity uₜ corrected for ego translation, the instantaneous range derivative is approximately

    d' = pᵀuₜ/d − v cos θ.

Set d' to −0.8(d−1) per second. Use the resulting speed only when it increases the selected command, limited to +0.10 m/s and the absolute speed bound. Keep yaw, base and SAC inputs unchanged. This is a separately checked speed proposal after residual fusion. Require d > 1.10 m, |θ| ≤ 0.35 rad, nearest ray > 0.85 m, zero observer uncertainty, no recovery or existing intervention, V3 candidate acceptance and the short-horizon rejection check. The original sent command survives a veto. The rate is a development hypothesis. The small-error Euler multiplier 0.92 assumes exact actuation and no saturation.

**Safety Filter V6** inherits V5 so V6 minus V5 isolates the new yield rule. V6 minus V4 includes the V5 reserve. Leave restart alerts, reserve alerts, unresolved actions and recovery unchanged. For each approaching track of speed at least 0.04 m/s, propagate its body-frame center c + t u and the selected constant-command Euler arc q for 30 ticks. Flag continuation when any sampled gap

    ||q(t) − c − t u|| − 0.20 − r
       ≤ padding + uncertainty(t) + Δt [v_measured + (0.6 + max(||u||,0.24))/2].

Padding is 0.10 m. The inherited uncertainty is 0.01 m plus 0.024 m per missed tick and growth at 0.035 m/s for reliable fits or 0.24 m/s otherwise. The last terms include one interval of measured travel and half a relative sampling interval. Only substitute zero translation and rotation if V3 accepts the stopped plan including its reserve. The test anticipates loss of maneuvering space when a selected command persists. Relative motion enters through both paths. The approach gate uses cᵀu < 0. Receding or untracked disks retain the original guards. Yield can be intermittent. This is a heuristic, without a calibrated braking bound or proof of recursive feasibility. A long actuator transient can exceed its buffer.

Telemetry retains the original proposed command and separately records boost, tracking_v or yielded and the final v,w. Use controller_ms for the whole path. Inherited internal filter timers exclude added checks. No wheel pose, simulator object state, future schedule or evaluator measurement enters either change.

## Decisions deferred

The 16A refinement phase B summary reports 12 stable censors and 43.06% following for refined versus 8 and 43.82% for search. The Lesson 16C stress test resolved the earlier restart failures with V5 but left its tracking noninferiority inconclusive. Lesson 17's 120-case ablation had no physical collisions in Hybrid V4 or full V5. Lesson 18's historical checkpoint had a contact in both variants. These are different populations. The original directional search, stability rules, V5 reference and all four checkpoints remain available.

The low incidence of negative forward residuals during misses and sustained positive saturation on empty-4-F argue against blanket attenuation. A risk-dependent attenuator cannot increase a saturated positive residual within its original bound. No adaptive scaling, blind search expansion, steering changes, odometry correction or combined controller was introduced. The alignment and visibility masks are diagnostics of opportunity, not proof that a faster command would pass safety. No independent evidence isolates the actor as the primary limitation.
