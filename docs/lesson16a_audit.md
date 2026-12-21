# Lesson 16A | Pre-implementation audit

Source: target_occlusion_20261220_154057_fd6bf4a8. Read the archived episodes,
trajectories, reacquisition and summary CSVs, plus the observer and V3 code.
All comparisons below are hybrid stop versus hybrid search. No replay was used.

## Hidden following and exposure

Phase B had 34 exposed worlds per arm (12 static, 22 moving). Rechecking
post-step target center distances on detector-hidden rows gives 0/1515 stop
and 0/1523 search in [0.8, 1.2] m. The minimum was 1.631 m in each arm.
This zero is real. The blocking disk and initial separation placed the robot
outside the following band during these events. The old summary averaged
episode percentages. Report pooled hidden ticks too and mark empty exposure
undefined. Do not use the preceding command's recovery state as visibility.

## Confirmation time and censoring

The 3.7698 and 4.2010 s figures average within-episode successful event
means, then average across successful episodes. They mix different successes
and repeated losses. For 32 joint first successes stop averaged 4.103125 s
and search 4.143750 s. Four delays (moving 030 and static 001, 011, 025)
sum to 1.3 s. On static 022 search also confirmed a 13.2 s loss at tick
149 while stop was censored. Static 025 gave stop an extra 0.3 s recovery
which lowered that episode's average. Static 026 had three events per arm.
Confirmation adds 0.2 s after detection in successful events under both
policies. The 0.43 s gap thus largely reflects composition and averaging.

Both arms had 35 confirmations, out of 37 stop and 36 search losses.
Static 013 never confirmed in either arm. Four episodes per arm ended with
unfinished recovery or stabilization. Each arm had five censored stable runs
(including interruptions by another loss). A tick-149 confirmation leaves
too little time for five stable frames. Keep all failures, separate these
clocks and use a fixed time penalty for missing milestones in paired tests.

## Safety and motion

The 15 vs 22 counts are unresolved decisions, a subset of 1818 vs 1834
interventions. Fourteen tracking decisions were common. Stop had one further
unresolved tick on static 022. Search had one obstacle forecast rejection
during prediction on static 001 and seven moving-target rejections during
SEARCHING on static 013, 022 and 026. The latter occurred with post-step
ages 106-130 and allowances from uncertainty alone of 1.27-1.56 m. Position
extrapolation ends at tick 15 while this envelope continues growing. Different
poses and headings affect sampled escape plans. The traces identify the
binding guards but do not prove which alternative commands would be safe.

Search proposed zero translation on 457/479 PREDICTION and 1066/1075
SEARCHING commands, with mean absolute executed yaw rate 0.586 rad/s in
SEARCHING. The 0.8 rad sweep competes with a 0.6 rad forward gate and
a 0.8 m clearance test. Rotation alone cannot uncover a center ray for
an omnidirectional detector. Combined with 26 unexposed worlds and short
remaining follow-up, this helps explain the net gain of just 15 in-zone
ticks out of 9000 (+0.167 percentage points). Motion also caused losses
on some pairs. Phase A returned on schedule in every episode. Search
raised horizon following from 60.46 to 63.38 percent and reduced mean
confirmation-to-stable time from 1.77 to 1.47 s.

## Design implications registered before implementation

Keep V3, its uncertainty allowance and three-hit confirmation intact. Replace
blind sweeps with motion-oriented, clearance-aware proposals and fall back
to a shielded stop when confidence expires. Judge scheduled recovery by
tracking and time after the blackout. Judge geometric recovery by first
loss including failures, with a separate report on subsequent events.
