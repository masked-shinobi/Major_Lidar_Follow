"""V5 candidate. Prepare a V3-admissible escape before a loss of maneuvering room."""

from time import perf_counter_ns
import numpy as np

from . import occlusion_safety_v4 as v4

v3 = v4.v3
DT, V, W = v3.DT, v3.V, v3.W
OUTWARD = 2 * np.pi / 3


class Reserve(v4.Guarded):
    def __init__(self, policy):
        super().__init__(policy, "search")
        self.anchor = None
        self.preparing = False

    def observe(self, frame, visible):
        super().observe(frame, visible)
        if visible:
            self.anchor = self.observer.p.copy()
        elif self.anchor is not None:
            rot = v3.rotation(-float(frame[41]) * W * DT)
            self.anchor = rot @ (self.anchor - [DT * V * float(frame[40]), 0])
        if (
            visible
            and np.linalg.norm(self.observer.velocity)
            > self.tracker.cfg.static_threshold
        ):
            self.preparing = False

    def risk(self):
        o = self.observer
        if self.anchor is None:
            return {}
        p = self.anchor
        distance = max(np.linalg.norm(p), 1e-9)
        bearing = np.arctan2(p[1], p[0])
        turn_ticks = int(np.ceil(max(0.0, OUTWARD - abs(bearing)) / (DT * W)))
        margin = self.tracker.cfg.margin + 0.025
        escape_time = turn_ticks * DT + margin / (V * 0.5)
        beam_radius = 0.25 + (self.shield.controller.stop_distance + V * DT / 2) / (
            1 - np.sin(np.pi / 35)
        )
        stationary = np.linalg.norm(o.velocity) <= self.tracker.cfg.static_threshold
        velocity = self.moving_velocity if stationary else o.velocity
        radial = 0.0 if velocity is None else -float(p @ velocity) / distance
        own = V * float(self.obs[40]) * np.cos(bearing)
        # Hidden motion may reverse. Bound position from the last detection,
        # irrespective of how the observer extrapolates the nominal center.
        radius = V * o.age * DT
        closing = V if o.age else min(V, max(0.0, radial) + V * W * DT)
        budget = (
            distance - beam_radius - radius - max(0.0, own) * DT - closing * escape_time
        )
        if (
            not o.age
            and stationary
            and self.moving_velocity is not None
            and budget <= 0
        ):
            self.preparing = True
        return dict(
            reserve_m=budget,
            closing_mps=radial + own,
            hidden_radius_m=radius,
            turn_ticks=turn_ticks,
            escape_s=escape_time,
            bearing_rad=bearing,
            reserve_alert=bool(self.preparing or (o.age and budget <= 0)),
        )

    def command(self):
        sent, d = super().command()
        start = perf_counter_ns()
        risk = self.risk()
        d.update(**risk, v5_override=False, v5_blocked=False)
        # V4 escapes and emergency decisions retain priority. Never relax V3.
        v4_priority = d["restart_alert"] and not d["outward_history"]
        if risk.get("reserve_alert") and not v4_priority:
            if not d["intervention"] and not d["unresolved"]:
                angle = risk["bearing_rad"]
                yaw = 0.0 if abs(angle) >= OUTWARD else (-W if angle >= 0 else W)
                proposal = np.array([0.0, yaw])
                chosen, check = v3.decide(
                    self.obs, proposal, np.zeros(2), self.tracker, self.shield
                )
                guard = v3.rejection(self.obs, proposal, self.shield)
                d.update(
                    escape_v=0.0,
                    escape_w=yaw,
                    escape_rejection=check["intervention_reason"] or guard,
                )
                if (
                    check["mode"] == "candidate"
                    and not check["unresolved"]
                    and not guard
                ):
                    safe = v3.encode(chosen)
                    if not np.array_equal(safe, sent):
                        sent = safe
                        d.update(
                            mode="restart_escape",
                            reason="turn_reserve",
                            intervention=True,
                            v5_override=True,
                        )
                else:
                    d["v5_blocked"] = True
        extra = (perf_counter_ns() - start) / 1000
        d["filter_us"] += extra
        d["control_us"] += extra
        return sent, d


class CandidateEnv(v4.CandidateEnv):
    def reset(self):
        self.tick = 0
        self.control = Reserve(self.args[0])
        raw, info = self.task.reset(seed=self.scene["seed"])
        return info, self._sense(raw, info)
