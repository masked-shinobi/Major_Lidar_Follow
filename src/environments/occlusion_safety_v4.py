"""Candidate V4. A restart guard above unmodified V3, using censored inputs only."""

from time import perf_counter_ns

import numpy as np

from . import target_occlusion as old

v3 = old.v3


def restart_guard(observer, tracker, shield):
    """Return a bounded escape proposal and the stopped reachable-set slack."""
    if not observer.age or observer.last is None:
        return None, np.nan
    # Check the measurement, not the zero vector after prediction expires.
    speed = np.linalg.norm(observer.last[1])
    if speed > 1e-5:
        return None, np.nan
    p = observer.p
    distance = np.linalg.norm(p)
    slack = (
        distance
        - shield.radius
        - 0.25
        - tracker.cfg.margin
        - 0.025
        - v3.V * v3.DT * (observer.age + tracker.cfg.ticks)
    )
    if slack > 0:
        return None, slack
    # Turn the shorter way to an outward heading. Require at least half
    # maximum speed as radial escape before starting straight translation.
    if p[0] > -0.5 * distance:
        return np.array([0.0, -v3.W if p[1] >= 0 else v3.W]), slack
    return np.array([v3.V, 0.0]), slack


class Guarded(old.Controller):
    def __init__(self, policy, strategy):
        super().__init__(policy, strategy)
        self.moving_velocity = None
        self.outward = False

    def observe(self, frame, visible):
        super().observe(frame, visible)
        o = self.observer
        if self.moving_velocity is not None:
            # Express the last measured translation in today's body axes.
            self.moving_velocity = (
                v3.rotation(-float(frame[41]) * v3.W * v3.DT) @ self.moving_velocity
            )
        if visible and np.linalg.norm(o.velocity) > self.tracker.cfg.static_threshold:
            self.moving_velocity = o.velocity.copy()
        if o.age == 1:
            # Do not initiate a blind escape on evidence of a receding target.
            # Keep the original V3 command and continue recording disk alerts.
            self.outward = bool(
                self.moving_velocity is not None
                and o.p @ self.moving_velocity
                > self.tracker.cfg.static_threshold * np.linalg.norm(o.p)
            )

    def command(self):
        original, d = super().command()
        start = perf_counter_ns()
        proposal, slack = restart_guard(self.observer, self.tracker, self.shield)
        d.update(
            restart_slack=slack,
            restart_alert=proposal is not None,
            override=False,
            outward_history=self.outward,
            original_mode=d["mode"],
            original_reason=d["reason"],
            v3_selected_v=v3.decode_action(original).ravel()[0],
            v3_selected_w=v3.decode_action(original).ravel()[1],
        )
        sent = original
        if proposal is not None and not self.outward:
            # This branch is hidden, so the original fallback is always zero.
            chosen, check = v3.decide(
                self.obs, proposal, np.zeros(2), self.tracker, self.shield
            )
            guard = v3.rejection(self.obs, proposal, self.shield)
            d.update(
                escape_v=proposal[0],
                escape_w=proposal[1],
                escape_rejection=check["intervention_reason"] or guard,
            )
            if check["mode"] == "candidate" and not check["unresolved"] and not guard:
                sent = v3.encode(chosen)
                changed = not np.array_equal(sent, original)
                d.update(
                    override=changed,
                    intervention=changed or d["intervention"],
                    mode="restart_escape",
                    reason="restart_envelope",
                )
        extra = (perf_counter_ns() - start) / 1000
        d["control_us"] += extra
        d["filter_us"] += extra
        return sent, d


class CandidateEnv(old.VisibilityEnv):
    """Same Lesson 16 sensing, observer, original search, and confirmation."""

    def __init__(self, task, scene, policy):
        super().__init__(task, scene, policy, "search")

    def reset(self):
        self.tick = 0
        self.control = Guarded(self.args[0], "search")
        raw, info = self.task.reset(seed=self.scene["seed"])
        return info, self._sense(raw, info)
