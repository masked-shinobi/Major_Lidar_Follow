# Lesson 18 | Fixed protocol for residual SAC replication

## Historical audit before implementation

Notebook 12 (Lesson 14G7, mixed and train_arm), hybrid_residual_20261219_201427_d44b5d48/config.json,
Hybrid/training.json and the serialized step_080000.zip agree on the following design.
SHA-256 92673db5b30572de4ed0625e527155dac0257d28c8e22352a50b96a67c7b76dc
identifies the selected historical model. The original 100000-step run used seed 42
for SAC and mixed reset, saved after every 10000 transitions and took 1010 s.
At 80000 transitions it had (80000 - 1000)/4 = 19750 updates.
Lesson 17 run 2829c235 reported classical and historical hybrid V5 horizon
following of 45.51% and 71.71%, MAE 0.3496 and 0.2916 m and 119 and 120
safe completions in 120 worlds respectively. Component acceptance remained
inconclusive. Historical selection makes that actor a descriptive reference.

Monitor wraps HybridResidualEnv around MixedWorldFollowingEnvV4, no rendering,
150 ticks at 0.1 s. Sample worlds 05, 06 and 07 uniformly each reset then draw
the child seed from the same generator. Float32 inputs 0-35 are normalized
scan ranges, 36-39 body-relative position and velocity, 40-41 measured motion,
42-45 wall clearances, 46-47 last executed action and 48-49 classical proposal.
See final_hybrid_architecture.md for scaling. Add tanh actor outputs times
0.10 m/s and 0.30 rad/s to the classical command, clip to [0,0.6] and
[-1.5,1.5]. Original ResidualConfig uses three ticks, 0.025 m margin,
0.20 m radius, classical fallback then emergency stop. Training uses no V4
or V5 predictive filter. V4RewardConfig is the environment reward class.
Use archived Hybrid reward weights for tracking 2 (decay 2), following 1
(tolerance 0.2), heading 0.2, linear/angular changes 0.2/0.3, obstacle/wall
3/2 (both margins 0.5 m), physical penalty 100, loss 250. Evaluation alone
uses common physical penalty 250.

SB3 2.9.2 SAC MlpPolicy, two CPU threads, one environment, 64 by 64 ReLU
actor and twin critics, Adam at constant 0.0003, gamma 0.99, tau 0.005,
automatic entropy coefficient and target (-2), uniform ReplayBuffer 100000,
one-step returns, batch 128, warmup 1000, one gradient step per four steps,
target update interval one, no action noise or gSDE. Replicate only through
80000, retaining all eight scheduled checkpoints. Never screen seeds.

## Registered design

New initializations 51000101, 51000102 and 51000103 run sequentially.
Evaluation uses dynamic_environment_evaluation.Design with 30 per motion
family from 61000000 and three per dynamic family from 61001000.
Assign constant indices modulo three to empty, one and three disks.
Take 3 single, 3 crossing, 2 multiple and 2 mixed dynamic, 3 gradual,
3 stop_resume, 2 sudden and 2 direction changes. Occlusion uses stop_resume
indices 3 through 8 with blackout starting four ticks before restart lasting
5, 15 or 25 ticks cyclically and geometric indices 0,1,30,31 from 61002000.
Validate geometry and historical seed separation before inference. Freeze
all commands and obstacle paths. No performance screening. Use original
search for each classical, historical and new actor crossed with V4 and V5.
Classical bypasses inference. Smoke uses disjoint seeds and abbreviated runs.

## Decision rules

One primary contrast is mean new V5 minus classical V5 horizon following
in percentage points. Count missing ticks as failures. For each world average
the three paired differences first. Resample worlds within category with
replacement 5000 times, retaining category counts and all model pairings.
Report percentile 95% intervals conditional on the three training seeds.
Lower bound above zero supports improvement, above 2 points supports
practical improvement (three ticks per world, inherited Lesson 17 margin).
Upper bound below zero demonstrates degradation. Otherwise inconclusive.
Require all three individual mean gains positive for consistent direction.
Report safety separately, requiring zero observed physical contacts and
boundary violations and no lower completion for each seed versus matched
classical. Flag any failure. No deployment approval or universal safety claim.

Other intervals including V5 minus V4 are exploratory. Compare following with
the same 2 point threshold, clearance with 0.02 m and MAE with 0.05 m.
Report mean, sample SD, minimum and maximum across three new seed summaries.
Historical position inside that observed range is descriptive only. Three
seeds cannot characterize population tails. Recovery after first loss uses
paired exposed worlds, times conditional on joint successes, unavailable
without exposure. Report censoring and exposure alongside success. Compare
added inference and step time against gain and the 100 ms simulation tick.
Treat cost justification as conditional on user compute budget. CPU timing
includes host contention. Memory is process RSS sampled at milestones.

## Continuation

Use only trusted local snapshots. A checkpoint commits by directory rename
after writing the SB3 zip including optimizers, replay, counters, learning
history, RNG and active episode reconstruction data with hashes. Resume from
the last committed update. Uncommitted work is lost. Restore mixed reset state
and replay the current episode's actions, checking the final observation.
Opaque simulator internals, timing, native libraries and thread scheduling
preclude guaranteed bitwise continuity. Keep the original software environment.
Use the same production directory after interruption. Never replace a damaged
snapshot with a different seed. Smoke is isolated and has no scientific role.
