# Lesson 20A.1 preregistration

Evaluate one adaptive tracking arm and one selective predictive arm. A combined arm requires both constituent arms to pass all gates independently. Freeze the implementation and scenario manifest in each batch before dispatch. Retain failed attempts. Stop controller development after this iteration.

Use the Lesson 19F evaluator, 150 ticks at 0.1 s, 1.0 ± 0.20 m, and the frozen policy and limits. Compare against V4 within each matched backend and checkpoint. Include V5, Lesson 20A Tracking and V6. Historical and Lesson 20A scenarios are diagnostic. Use fresh cases for metric gates and no-new-contact checks. No run-level exclusion for a scenario accepted before follower trials.

## Mandatory checks

- Clear both Lesson 16 restart runs and the physical historical moving-disk replay.
- Clear the V6 regression replay and introduce no new follower contact on matched diagnostics or fresh comparisons. Any follower native contact or independent swept overlap fails the fresh safety gate. Zero boundary violations and execution errors. An independently verified shared target-only failure in archived diagnostics remains in the records.
- Preserve the original 50-dimensional SAC observations and ±0.10 m/s and ±0.30 rad/s residuals. Final limits 0–0.60 m/s and ±1.50 rad/s.
- Every measured controller invocation must be under 100 ms, including the controller's first measured call. Wall-clock overruns fail the batch gate even if caused by scheduling.
- On each fresh backend and each checkpoint group, paired mean horizon following must be within 2 pp of V4, executed distance MAE within +0.02 m, interventions within +5 per episode and unresolved decisions within +2. For tracking promotion require at least +3 pp following or −0.025 m MAE on primary Gazebo and the same direction on primary IR-SIM. For safety promotion, resolving both known collision classes while meeting the other gates is a practical improvement.
- Run each of 51000101, 51000102 and 51000103. Include checkpoint 42 as a historical reference. Report each checkpoint separately. Pair by scenario and report descriptive paired effects and bootstrap intervals, without interpreting marginal intervals as an equivalence test.

## Scenario admission

Use a fixed generator seed and one case per category. Require valid initial geometry, nominal target-only swept clearance strictly above 0.15 m, and target-only Gazebo completion with strictly above 0.10 m swept target clearance, zero native contact and synchronized finite samples throughout. Use an isolated stationary follower outside the target route to service the read-only scan sampling path. Confirm its clearance from the target and active obstacles throughout. Require two Gazebo repeats before admitting cases to the full comparison. Archive the commands, all rejected candidates and diagnostic reasons. Failed checks leave a case ineligible. Keep the historically rejected occlusion case separate from the fresh manifest.
