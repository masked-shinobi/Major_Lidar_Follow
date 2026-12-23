# Scenario independence and admission

The 30-entry [nominal shortlist](nominal-shortlist.json) has five scenarios per category. Its entries are the first five nominally eligible candidates in each frozen queue. [Full registration](registration.json) preserves the order, actual parameters, seed, parameter SHA-256, initial clearance, target-route clearance and reason for every nominal rejection. Of 216 registered core candidates, 128 cleared the nominal gate and 88 were rejected.

| Category | Queue size | Nominal passes |
|---|---:|---:|
| Empty | 24 | 24 |
| Single static | 24 | 23 |
| Multiple static | 24 | 20 |
| Dynamic | 96 | 18 |
| Varied target motion | 24 | 24 |
| Occlusion | 24 | 19 |

The larger dynamic reserve was fixed during preflight because the initial 24-candidate queue yielded only four nominally feasible moving-obstacle routes. The extension preceded all Lesson 20B policy inference and changed neither the generator nor the clearance thresholds. [Preserved preflight registration](implementation-attempts/preflight/registration.json)

The [independence inventory](independence.json) compared registered seeds against 1,163 archived seed values and fixed or materialized world geometry against 1,132 distinct historical geometries. The [supplemental parameter audit](independence-supplement.json) extended the full-fingerprint check from 234 nested records to 1,352 unique profiles covering older flat formats. All 218 registered core, smoke and probe cases had zero archived full-parameter matches. It includes source files from training, smoke, randomized evaluation, development and regression work. Layout labels and dictionary serialization do not enter the parameter fingerprint. Common body sizes, starts and empty-arena geometry are part of the shared experiment contract. Legacy resets without stored episode parameters limit a retrospective proof of independence.

## Two physical repeats

For each nominal pass considered in queue order, the runner starts two independent headless Gazebo servers with isolated transport partitions. Both execute the target route with a stationary follower at (1, 1). Each positive control uses a separate forced follower–target contact to verify native reports from both scoped bumper channels. Both repeats require horizon completion, valid initial geometry, finite synchronized samples, matching command echoes, positive realized target translation for routes with forward requests, and strict target and observer gaps above 0.10 m over the sampled route. Native contact or swept overlap rejects the route. The nominal target clearance threshold remains strictly above 0.15 m.

The runner preserves all attempted physical evidence and writes progress after each candidate. Two physical passes admit a scenario and a physical failure advances the frozen queue. The signed gaps and native contact messages are recorded independently. If fewer than five candidates qualify in a stratum, the launcher blocks policy evaluation. A failed startup or transport interruption is retained as an execution error and can be resumed. A completed contact outcome is never retried to change its disposition.

[Smoke admission manifest](artifacts/smoke/admission/admitted.json) contains both repeats and hashes, and its sibling directories contain traces and the independent occupied-bumper positive control. The manual admission stage writes its equivalent under **artifacts/core/admission/**. It must finish before either core simulator stage starts. Once admitted, a contact in follower evaluation stays in the paired sample, with ownership attributed wherever the evidence permits. Screening estimates performance over feasible sampled routes and likely underrepresents target paths with uncertain turns or tight clearance.

Original Hybrid V4 retains its historical visible-restart and moving-obstacle collision limitations. The admission gate qualifies target routes before follower inference and does not qualify the follower controller. [Frozen architecture](ARCHITECTURE.md)

## Reproducibility checks

The scenario generator uses the outer case seed. The inherited scene template also stores the constant 180001 in layout metadata. IR-SIM explicitly resets with the outer seed in benchmark.IR.start. Gazebo receives materialized poses, paths and commands. Its generated configuration retains that template field, which does not select a random route. The independent units are the distinct registered scenarios. Repeating the same target in two Gazebo processes checks reproducibility and supplies no extra scenario-level sample size.

Run `bash lesson20b/check.sh core` to regenerate the candidate parameters, check the archived seed and parameter inventories, recompute eligible nominal gaps and validate the physical receipts. The audit reads the initial state and all 150 transitions for each accepted repeat. It recomputes swept distances from recorded poses, checks the target and parked follower echoes, scan spacing, odometry alignment, native contacts and transport partitions, and reconciles travel and minimum gaps against the receipts. It uses the archived geometry routine, so it cannot rule out a common error in that routine. It never starts a policy or replaces a scenario.

The unfinished trace for core-varied-206204003 repeat 2 ended after tick 148. A subsequent sandbox startup stopped during interface discovery. Both attempts remain under the case directory with interrupted prefixes. Only the completed repeat enters admission. [Local discovery log](resume-admission.log) · [Resumption log](resume-host.log) · [Smoke audit](artifacts/smoke/admission/verified.json)

## Final core admission

All six categories reached five accepted routes. Of the first 62 entries considered across the queues, 32 failed nominal admission and all 30 remaining cases passed both physical repeats. The 154 unused entries retain their original nominal dispositions. The [accepted manifest](artifacts/core/admission/admitted.json) matches the nominal shortlist. Its SHA-256 is `0833751a0f5ab7fb29e9a76e918f2ca2f473c7d035defe6eb41fb5f322902e56`.

| Check across accepted routes | Observed |
|---|---:|
| Minimum nominal target gap | 0.161218 m |
| Minimum realized target gap | 0.178701 m |
| Minimum parked follower gap | 0.800000 m |
| Completed target-only repeats | 60/60 |
| Synchronized command pairs checked | 9,000/9,000 |
| Scoped positive control | Both owners at tick 35 |

The [verified summary](artifacts/core/admission/verified.json) links the manifest digest to the [repeat table](artifacts/core/admission/verified_routes.csv). These results qualify the target routes only. Original Hybrid V4 retains its visible-restart and moving-obstacle collision limitations.
