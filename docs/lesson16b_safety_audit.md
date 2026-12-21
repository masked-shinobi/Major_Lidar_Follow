# Lesson 16B | Shared follower-target contact

## Evidence collected before correction

Source run target_occlusion_refinement_20261220_180121_0e918e50, A_stop_resume_004,
seed 1760028. Replayed Hybrid_stop, Hybrid_search and Hybrid_refined with the
archived world, deterministic CPU checkpoint and their original environments.
The harness checks every archived center, command, residual, visibility flag,
state, selected mode and unresolved flag. Numeric tolerance is 1e-6. The
refined arm is diagnostic only. A shadow call to V3 on the already updated
tracker records the nominal, candidate and stop rejection reasons without
advancing the tracker again. Commands on row k use sensor frame k-1.
Estimates are in that input body frame. World velocities are differenced
from consecutive poses. Recovery suppresses classical and residual proposals,
so their logged values are zero then. Scheduled commands are evaluator-only.

## Timeline and earliest detectable risk

- Tick 12 was the first rejection of a closing hybrid candidate, before the
  stop. This is a separate visible approach. The target stopped on tick 31.
- Frame 58 (5.8 s) removed the measurement. The last visible velocity was
  effectively zero. All followers were at (5.320969, 6.260468) and remained
  there through contact. Center distance was 0.901257 m. At this first
  hidden frame, even a 0.25 m/s restart could consume the 0.451257 m gap in
  1.81 s if directed at the follower. The physical 0.6 m/s bound permits
  a still earlier encounter. This is detectable risk, not knowledge of motion.
- The simulator resumed motion on tick 61 at 0.25 m/s and 0.2 rad/s.
  Detection was unavailable on frames 58 through 72. The hidden scan excludes
  target echoes. The true restart was unobservable. Position error exceeded
  the observer allowance on frame 63 and reached 0.2993 m vs 0.1800 m on
  frame 72. V3's constant-zero velocity projection still predicted a minimum
  0.4513 m gap for command 73, with 0.2880 m total end allowance and
  0.075 m buffer, leaving positive slack of 0.0883 m.
- Visibility returned at frame 73 with just 0.1481 m clearance. Command 74
  immediately saw the closing target. All nine remaining decisions per arm
  were unresolved. The original search forecast was already negative
  (-0.1035 m minimum gap). Stop recovery selected a turn-then-go plan,
  original search a small turn and refined recovery a stop. Subsequent
  target-like LiDAR returns also blocked escape plans. All three confirmed
  on frame 75 and resumed residual proposals on command 76. None translated.
  Confirmation delay did not delay V3. Contact occurred at 8.20 s with
  headings about 0.34, 1.17 and 1.13 rad respectively. V3 recorded 29, 28
  and 27 interventions and 18, 18 and 17 emergency-stop modes respectively.
  A zero-speed accepted proposal is distinct from an emergency-stop mode.

## Integration and physical feasibility

The 0.1 s differential Euler step translates along the old heading, then
rotates. Measured x displacements for both robots agree with integration
to below 1e-12 m on the search replay. IR-SIM checks geometry intersections
after motion (ObjectBase.check_collision). Analytic circle clearance uses
radii 0.20 + 0.25 m. Tick 81 had positive clearance, tick 82 had center
distance 0.443925 m (gap -0.006075 m). The relative segment minimum agrees
with endpoint contact here. This is physical overlap, not a labeling,
integration or missed inter-sample event.

For each branch frame 58 through 81 the offline witness check integrated
80 bounded plans through tick 150. Each turns at +/-1.5 rad/s for 0-19
ticks, drives at 0.3 or 0.6 m/s for 15 ticks, then stops. The evaluator
checks synchronized segment minima against the archived target and obstacle
paths and wall limits. At 58, 40 plans were physically clear. Eleven right
turn ticks followed by 0.6 m/s gave 0.21691 m minimum clearance. The last
positive witnesses started at 71 (stop) and 72 (both searches). No sampled
witness remained at 73. This finite test does not prove impossibility or
authorize bypassing the shield. Future paths are used only in this diagnosis.

## Conclusion

The shared defect is optimistic prediction of a hidden stationary target
that can restart abruptly, combined with no proactive escape preparation.
A longer constant-zero forecast alone still predicts the same center.
The turn needed to escape consumes much of the remaining time. The late
V3 response and subsequent lack of feasible sampled plans are consequences.
Changing confirmation or training the policy would not supply missing
observations. A separate candidate should reserve escape room at loss of a
stationary target and still enforce every existing V3 guard. A reachable
set can flag exposure but cannot certify safety if it already covers all
available maneuvers.

## Candidate V4 added after diagnosis

Let p be the last observed stationary center transformed to the current
body axes by measured ego motion. If a is the elapsed hidden time and
H = 1.5 s, a speed bound V = 0.6 m/s puts a possible restart within
a disk of radius V(a+H) about p by the end of the V3 horizon. While the
last measured speed was effectively zero (at most 1e-5 m/s), V4 flags
a stopped follower when

    ||p|| - 0.20 - 0.25 - 0.05 - 0.025 - V(a+H) <= 0.

This is a conservative alarm, not a claim that every point is reachable.
Use the original V3-filtered command unless the alarm fires and a new
proposal passes V3, including its original uncertainty, wall, LiDAR and
obstacle rules, plus the short-horizon rejection check. Steering uses
the shorter turn away from p at 1.5 rad/s. Once p_x <= -||p||/2, a
forward proposal at 0.6 m/s increases separation from the nominal
stationary center at an initial rate -V p_x / ||p|| >= 0.30 m/s. No
reverse command, schedule, hidden center or target identity is used.

This overlay cannot guarantee separation from every possible moving
target. It may intervene unnecessarily during a prolonged true stop.
Restart alerts are recorded separately from V3 unresolved decisions.
The forecast minimum is V3's nominal prediction, not a robust lower bound.
Only the original search arm receives the candidate in validation.


## Historical guard check before independent execution

On the historical 16A stop/resume 002 case, the initial disk-only draft
made 35 overrides even though the last measured motion was receding.
Following fell from 42.67 to 26 percent. The failed replay, in contrast,
had a closing approach before the pause. The final candidate retains
the last clearly moving measured velocity, rotating it with measured
ego yaw. At loss it computes p dot v / ||p||. If this exceeds the
existing V3 static threshold of 0.04 m/s, the disk alert is still
logged but V3 retains authority unchanged. Unknown direction defaults
to the conservative proposal. This is a directional heuristic. A target
could reverse during a hidden pause. The original V3 safeguards apply
in every case. No recovery gain, scenario, or acceptance margin changed.

