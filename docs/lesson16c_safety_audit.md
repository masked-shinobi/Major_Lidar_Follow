# Lesson 16C | Diagnosis before candidate design

Source run target_occlusion_safety_20261220_183704_14cad7b4. The three
deterministic CPU replays of stop_resume_017 (seed 20600057) matched the
archived centers, commands, distances and forecast minima within 1e-6.
All three contacted at 8.10 s with center separation 0.444167 m. Command
k uses sensor frame k-1. Positive clearance subtracts the 0.45 m sum of radii.

## A visible restart and loss of escape space

This phase D world has no scheduled dropout and no geometric masking.
All 82 frames including reset were visible. Recovery never activated.
The restart guard in V4 requires a hidden frame and a stationary last
measurement. Its outward-motion exception never ran. The last moving
world velocity on tick 39 was (-0.2256, 0.1077) m/s. It was approaching
at 0.1804 m/s along the sight line. The target stopped on tick 40 at
(8.3167, 1.9315), heading 2.7164 rad. Its measured velocity stayed zero
through tick 69. Tick 70 resumed at (-0.2277, 0.1031) m/s.

The pause was observable at frame 40. This was the first opportunity
to reserve space for a possible restart during that pause. Positive
residual translation with zero classical translation on ticks 49-69
helped reduce center distance from 0.8437 to 0.7486 m. The actual restart
was first observable on frame 70. The next command rejected the hybrid,
classical and stop proposals for moving-target risk. All arms then
executed three successive 0.6 m/s, -1.5 rad/s arc commands. The first
forecast minimum was +0.1188 m and one-step error was below 0.3 mm.
By frame 73 center distance was 0.5968 m.

Rechecking the same arc with the live V3 tracker and scan shows that it
passed for commands 71-73 but failed the LiDAR guard on 74. V3 selected
a three-tick turn-then-go plan with 0.00325 m target slack. On command
75 the nearest measured range was 0.32542 m. Subtracting the stationary
beam buffer gives 0.32542 (1 - sin(pi/35)) - 0.30 = -0.00375 m.
The stop and candidate then failed both target and LiDAR tests. Seven
unresolved emergency stops followed. The follower was stationary at
(7.8352, 2.4224) while the target continued closing. The moving target
also appears in the raw static beam guard. Forecasting its motion does
not ensure that a sampled plan remains admissible under the next scan.

## Offline physical witnesses

On the archived target path, a stationary follower from frame 70 would
retain 0.0808 m of target clearance, but the online uncertainty guard
rejected stopping. From frame 72 a stationary continuation would overlap
by 0.0281 m. An offline sweep at frame 70 found 47 of 80 physically
clear turn/drive plans. Seven clockwise turn ticks then 15 forward ticks
at 0.6 m/s gave 0.1426 m minimum clearance, including obstacles and
walls. One witness remained at 77, none at 78. This finite set cannot
prove impossibility. These branches do not imply V3 authorization.
Offline checks use the exogenous paths only for diagnosis.

## Contrast with A_stop_resume_004

In the earlier failure, observation disappeared on frame 58, the target
resumed at 61 and visibility returned at 73. V3 predicted a 0.4513 m
gap just before observing 0.1481 m. V4 anticipated the hidden restart
and retained 0.2006 m swept clearance. Here there was no hidden velocity
error. The shared problem is loss of room to respond, but the immediate
mechanism is a visible pause followed by an arc that cannot be continued
under refreshed protection. A correction should prepare before close
restarts while keeping all current beam and forecast constraints.

## V5 candidate and assumptions

The frozen policy, recovery proposal, observation masking, confirmation,
V3 tracker and V4 decision run first. V5 preserves V3 interventions and
unresolved fallbacks and gives the existing V4 escape branch priority.
For an ordinary command V5 can request a zero-translation turn or hold.
V3 must independently accept this request as its first choice with no
unresolved risk, and the extra short-horizon check must pass. No guard
is disabled. A body-axis velocity memory follows the last clearly moving
measurement and rotates with the follower.

Let p be the last measured center updated by measured follower motion
only, d its norm, theta its bearing, h the hidden time, and dt = 0.1 s.
Use V = 0.6 m/s, W = 1.5 rad/s, and the V3 static threshold 0.04 m/s.
The aim angle 2 pi / 3 permits V/2 outward projection of forward speed.
The reserve-time heuristic in seconds is

    T = dt ceil(max(0, 2 pi / 3 - |theta|) / (W dt)) + 0.075 / (V/2).

The last term budgets translation by the 0.075 m combined V3 buffer.
Approximate the center distance at which future LiDAR escape options
may disappear by B = 0.25 + (0.30 + V dt/2)/(1 - sin(pi/35)).
This is a warning scale for a central beam. It does not predict all hits.
Compute radial target closing q = -p dot v / d using the last moving
velocity during a pause. Let u be measured follower forward velocity
projected toward p. On visible pauses use c = min(V, max(q,0)+V W dt).
The extra term allows a one-tick heading change at maximum speed.
With no visible measurement use c = V, regardless of prior direction,
and a position disk of radius V h about p. Any bounded translation,
including an unobserved reversal, fits that disk under exact ego motion.
The action threshold is

    d - B - V h - dt max(u,0) - c T <= 0.

Latch preparation during a measured pause with prior motion until
movement is observed. Hidden frames also test this threshold directly.
At risk, turn by the shorter route toward the outward sector, then hold
position until the higher-priority filters or a new measurement take over.
The V4 receding test cannot by itself suppress this additional check.

Available room is checked against the existing scan, walls, target and
moving tracks for each proposal. V5 does not force future translation.
The time budget omits arbitrary future obstruction and the visible
velocity model is a heuristic. The hidden disk alone gives no escape
guarantee. Holding or turning may delay tracking, and late changes,
limited fields of free space or a long loss can still defeat the guard.
Historical cases are development evidence only. No learned component
or recovery controller was changed.

