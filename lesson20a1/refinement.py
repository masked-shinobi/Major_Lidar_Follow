"""Final bounded sensor-only ablations using the original actor inputs."""
from collections import deque
from time import perf_counter_ns

import numpy as np

from candidate import StudyPolicy, crossing
from checkpoint21 import install as install_checkpoint
from src.environments.occlusion_safety_v4 import Guarded
from src.environments.occlusion_safety_v5 import Reserve, v3


def admissible(control, proposal, baseline):
    _, check = v3.decide(control.obs, proposal, baseline, control.tracker, control.shield)
    return (check['mode'] == 'candidate' and not check['unresolved']
            and not v3.rejection(control.obs, proposal, control.shield))


def timed(data, start):
    extra = (perf_counter_ns() - start) / 1000
    data['control_us'] += extra
    data['filter_us'] += extra


class AdaptiveTracking(Guarded):
    def __init__(self, policy):
        super().__init__(policy, 'search')
        self.radial = deque(maxlen=3)

    def observe(self, frame, visible):
        super().observe(frame, visible)
        if not visible or self.observer.recovering or np.any(np.abs(frame[36:40]) >= .999):
            self.radial.clear()
            return
        p, velocity = v3.target_state(self.obs)
        if np.linalg.norm(p) > 1e-6:
            self.radial.append(float(p @ velocity / np.linalg.norm(p)))
        else:
            self.radial.clear()

    def command(self):
        sent, data = super().command()
        start = perf_counter_ns()
        selected = v3.decode_action(sent).ravel()
        p = self.observer.p
        distance = np.linalg.norm(p)
        c = p[0] / max(distance, 1e-6)
        data['adaptive'] = False
        if (len(self.radial) == 3 and np.ptp(self.radial) <= .16
                and distance > 1.10 and c >= np.cos(.35)
                and not (data['intervention'] or data['unresolved'] or data['restart_alert'])
                and min(self.obs[:36]) * v3.LIDAR_MAX > .85):
            # Replace the nominal linear term while retaining original SAC inputs and residual.
            desired = (np.median(self.radial) + .65 * (distance - 1.)) / c
            velocity = np.clip(desired + data['residual_v'] * self.shield.linear, 0., v3.V)
            proposal = np.array([velocity, selected[1]])
            data['adaptive_request_v'] = float(velocity)
            if abs(velocity - selected[0]) >= .01 and admissible(self, proposal, selected):
                sent = v3.encode(proposal)
                data.update(adaptive=True, adaptive_delta_v=float(velocity-selected[0]))
        timed(data, start)
        return sent, data


def reachable_slack(commands, measured, previous, tracks, cfg, radius):
    """Sample nominal arcs plus a bounded reaction transient and a stop tail."""
    ticks = cfg.ticks + cfg.reserve
    t = v3.DT * np.arange(1, ticks + 1)
    plans = np.repeat(np.asarray(commands)[:, None, :], ticks, axis=1)
    plans[:, cfg.ticks:] = 0.
    delayed = plans.copy()
    delayed[:, :2] = measured
    plans = np.stack([plans, delayed], axis=1)
    xy = v3.paths(plans.reshape(-1, ticks, 2)).reshape(len(commands), 2, ticks, 2)
    dv, dw = np.abs(np.subtract(measured, previous))
    # A bounded position inflation for the early transient and residual disagreement.
    settle = np.minimum(t, .30)
    ego_error = .02 + settle * (dv + .5 * v3.V * dw * settle)
    minimum = np.full(len(commands), 10.)
    for obstacle in tracks:
        moving = np.linalg.norm(obstacle.velocity) >= cfg.static_threshold
        reliable = obstacle.quality >= 3 and not obstacle.missed
        if reliable and not moving:
            uncertainty = .01 + cfg.drift * t
        else:
            uncertainty = obstacle.uncertainty(t, cfg)
        center = obstacle.center + t[:, None] * obstacle.velocity
        step_pad = .5 * v3.DT * (v3.V + cfg.max_speed)
        gap = (np.linalg.norm(xy - center, axis=-1) - obstacle.radius - radius - cfg.padding
               - uncertainty - step_pad - ego_error)
        minimum = np.minimum(minimum, gap.min(axis=(1, 2)))
    return minimum


class SelectiveSafety(Reserve):
    def __init__(self, policy):
        super().__init__(policy)
        self.active = False
        self.clear_ticks = 0

    def command(self):
        sent, data = super().command()
        start = perf_counter_ns()
        data.update(predictive_active=False, predictive_override=False, predictive_blocked=False)
        if data['restart_alert'] or data.get('reserve_alert') or data['recovery']:
            self.active = False
            self.clear_ticks = 0
        else:
            sent = self.predictive(sent, data)
        timed(data, start)
        return sent, data

    def predictive(self, sent, data):
        tracker, obs = self.tracker, self.obs
        selected = v3.decode_action(sent).ravel()
        measured = np.asarray(obs[40:42], dtype=float) * [v3.V, v3.W]
        previous = v3.decode_action(obs[46:48]).ravel()
        moving = any(np.linalg.norm(o.velocity) >= tracker.cfg.static_threshold
                     and np.linalg.norm(o.center) - o.radius < 1.6 for o in tracker.tracks)
        mismatch = abs(measured[0]-previous[0]) > .12 or abs(measured[1]-previous[1]) > .60
        near = any(np.linalg.norm(o.center) - o.radius < .85 for o in tracker.tracks)
        relevant = (moving or (mismatch and near)
                    or crossing(tracker, selected, measured[0]))
        if not (relevant or self.active):
            return sent
        alternatives = np.array([[0., 0.], [.30, 0.], [.60, 0.],
                                 [.30, -.75], [.30, .75], [.60, -1.5], [.60, 1.5],
                                 [0., -1.5], [0., 1.5]])
        commands = np.vstack([selected, alternatives])
        slack = reachable_slack(commands, measured, previous, tracker.tracks,
                                tracker.cfg, self.shield.radius)
        nominal = slack[0]
        if relevant and nominal < .025:
            self.active, self.clear_ticks = True, 0
        elif nominal > .10 or not relevant:
            self.clear_ticks += 1
            if self.clear_ticks >= 3:
                self.active = False
        else:
            self.clear_ticks = 0
        data.update(predictive_active=self.active, predictive_selected_m=float(nominal),
                    predictive_stop_m=float(slack[1]), predictive_motion_mismatch=bool(mismatch))
        if not self.active or nominal >= .10 or not relevant:
            return sent
        distance = np.linalg.norm((commands-selected)/[v3.V,v3.W], axis=1)
        rank = np.minimum(slack, .25) - .08 * distance
        for index in np.argsort(-rank):
            if index and slack[index] > max(.025, nominal + .04):
                proposal = commands[index]
                if admissible(self, proposal, selected):
                    data.update(predictive_override=True, intervention=True, unresolved=False,
                                mode='selective_predictive', reason='crossing_continuation',
                                predictive_witness_m=float(slack[index]))
                    return v3.encode(proposal)
        data['predictive_blocked'] = True
        return sent


class RefinementPolicy(StudyPolicy):
    def __init__(self, mode, seed):
        install_checkpoint()
        super().__init__(mode, seed)

    def reset(self):
        super().reset()
        if self.mode == 'hybrid_adaptive_21':
            self.control = AdaptiveTracking(self.predict)
        elif self.mode == 'hybrid_selective_21':
            self.control = SelectiveSafety(self.predict)
