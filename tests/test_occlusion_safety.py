"""Lesson 16B. Synthetic guard checks and frozen diagnostic regressions."""

import numpy as np
import pandas as pd
import pytest

from src.environments import occlusion_safety_eval as e

d, safety = e.diag, e.safety
old = d.old


def obs(x=0.9, y=0.0, speed=0.0):
    raw = np.ones(48, np.float32)
    raw[36:42] = [
        x / old.DISTANCE_SCALE,
        y / old.DISTANCE_SCALE,
        speed / old.RELATIVE_VELOCITY_SCALE,
        0,
        0,
        0,
    ]
    return raw


def controller():
    return safety.Guarded(None, "search")


def test_swept_and_euler():
    assert d.swept(np.array([[1.0, 0.0], [-1.0, 0.0]]))[-1] == 0.0
    path = d.v3.paths(np.array([[[0.6, 1.5], [0.6, 0]]]))[0]
    np.testing.assert_allclose(path[0], [0.06, 0])
    assert path[1, 1] == pytest.approx(0.06 * np.sin(0.15))


@pytest.mark.parametrize(
    "x,y,w", [(0.8, 0.4, -1.5), (0.8, -0.4, 1.5), (-0.9, 0.0, 0.0)]
)
def test_guard_turns_away_and_respects_limits(x, y, w):
    c = controller()
    c.observe(obs(x, y), True)
    c.command()  # Seed the V3 velocity history before the first loss.
    c.observe(obs(), False)
    sent, info = c.command()
    v, yaw = d.v3.decode_action(sent).ravel()
    assert info["restart_alert"] and info["override"]
    assert yaw == pytest.approx(w)
    assert v == pytest.approx(0.6 if x < 0 else 0.0)
    assert info["restart_slack"] == pytest.approx(np.hypot(x, y) - 0.525 - 0.6 * 1.6)


def test_no_trigger_after_velocity_extrapolation_expires():
    c = controller()
    c.observe(obs(speed=0.2), True)
    for _ in range(20):
        c.observe(obs(), False)
    assert not c.observer.velocity.any()
    assert not c.command()[1]["restart_alert"]


def test_no_hidden_ground_truth_and_frozen_residual():
    def run(x):
        def unexpected(features):
            raise AssertionError("Policy called while hidden")

        c = safety.Guarded(unexpected, "search")
        c.observe(obs(), True)
        raw = obs(x, speed=0.25)
        raw[:36] = 1 / x
        masked, seen = old.detect(
            raw, dict(follower_state=[0, 0, 0], target_state=[x, 0, 0]), [], True
        )
        c.observe(masked, seen)
        sent, info = c.command()
        assert info["recovery"] and info["residual_v"] == info["residual_w"] == 0
        return sent

    np.testing.assert_array_equal(run(2), run(4))


@pytest.mark.parametrize("danger", ["lidar", "boundary"])
def test_guard_cannot_override_v3_constraint(danger):
    raw = obs(-1.0)
    if danger == "lidar":
        raw[:36] = 0.03
    else:
        raw[42] = 0.01
    controls = [controller(), old.Controller(None, "search")]
    for c in controls:
        c.observe(raw, True)
        c.observe(raw, False)
    sent, info = controls[0].command()
    assert info["restart_alert"] and not info["override"]
    assert danger in info["escape_rejection"]
    np.testing.assert_array_equal(sent, controls[1].command()[0])


def test_visible_fallback_and_return():
    c = controller()
    base = old.Controller(None, "search")
    for seen in [True, True, False, True, True, True]:
        for control in (base, c):
            control.observe(obs(), seen)
        sent, data = c.command()
        original, _ = base.command()
        if seen:
            assert not data["restart_alert"]
            np.testing.assert_array_equal(sent, original)
    assert data["state"] == "REACQUIRED"


def test_archived_contact_and_correction():
    model = e.prev.prior.ev.frozen()
    scene = d.failed_scene()
    before, t, _ = d.rollout(d.ARCHIVE, scene, e.SEARCH, model)
    after, new, _ = d.rollout(
        d.ARCHIVE, scene, e.NEW, model, candidate_env=safety.CandidateEnv
    )
    assert before["target_contact"] and before["steps"] == 82
    assert before["unresolved"] == 9 and t.loc[73, "target_slack"] > 0
    assert t.loc[73, "forecast_min"] == pytest.approx(0.451257, abs=1e-5)
    assert t.loc[74, "unresolved"] and t.loc[82, "gap"] < 0
    np.testing.assert_allclose(
        t.x_velocity.iloc[1:], (t.v * np.cos(t.yaw.shift())).iloc[1:], atol=1e-10
    )
    branches = d.alternatives(t, scene).set_index("branch_tick")
    assert branches.loc[58, "best_clearance"] > 0.2 and not branches.loc[73, "feasible"]
    assert after["safe_completion"] and after["min_clearance"] > 0.19
    assert new.loc[59, "override"] and new.loc[68, "v"] == pytest.approx(0.6)
    np.testing.assert_allclose(new.loc[:58, ["x", "y"]], t.loc[:58, ["x", "y"]])


def test_fresh_design_without_policy(tmp_path):
    scenes = e.design()
    assert e.Counter(s["category"] for s in scenes) == {k: 20 for k in e.GROUPS}
    assert len({s["seed"] for s in scenes}) == 120
    assert not {s["seed"] for s in scenes} & {s["seed"] for s in e.design(True)}
    assert len(e.prev.manifest(tmp_path, scenes)) == 120
    for scene in scenes:
        assert (scene["phase"] == "A") == bool(scene["windows"])
        if scene["category"] == "blackout":
            start, end = scene["windows"][0]
            assert (
                start
                < int(next(k for k, v in scene["events"].items() if v == "resume"))
                < end
            )
    with pytest.raises(ValueError):
        e.validate(dict(scenes[0], follower=[-1.0, 0.0, 0.0]))


def synthetic():
    rows = []
    for k in e.GROUPS:
        for i in range(20):
            for label in e.POLICIES:
                row = dict.fromkeys(e.METRICS, 0.0)
                row.update(
                    scenario=f"{k}_{i}",
                    category=k,
                    policy=label,
                    seed=i,
                    first_loss=58.0,
                    safe_completion=1,
                    termination="time_limit",
                    losses=1,
                    recovered=1,
                    never_reacquired=0,
                    censored=0,
                    stable_censored=0,
                    restart_alerts=0,
                    restart_overrides=0,
                    confirmation_to_stable_s=0.0,
                    first_visibility_s=0.0,
                    step_us=1.0,
                )
                rows.append(row)
    return pd.DataFrame(rows)


def test_pairing_safety_and_noninferiority():
    data = synthetic()
    replay = pd.DataFrame([dict(policy=e.NEW, safe_completion=1)])
    reg = pd.DataFrame(
        [
            dict(scenario=s["scenario"], policy=k, safe_completion=1)
            for _, s in e.historical()
            for k in [e.SEARCH, e.NEW]
        ]
    )
    p = e.compare(data)

    def decision():
        return e.decision(replay, reg, data, p, False)

    assert decision()["accepted"]
    assert e.decision(replay, reg, data, p, True)["accepted"] is None
    data.loc[2, "physical_collision"] = 1
    assert decision()["status"] == "safety failed"
    data.loc[2, "physical_collision"] = 0
    reg.loc[1, "safe_completion"] = 0
    assert decision()["historical_regressions"]
    reg.loc[1, "safe_completion"] = 1
    mask = (p.metric == "min_clearance") & (p.policy == e.NEW)
    p.loc[mask, "low"] = -0.03
    assert decision()["status"] == "inconclusive"
    p.loc[mask, "high"] = -0.025
    assert decision()["status"] == "degradation"
    with pytest.raises(ValueError):
        e.compare(data.iloc[1:])


@pytest.mark.parametrize("speed,outward", [(0.2, True), (-0.2, False)])
def test_restart_direction_uses_only_previous_visible_velocity(speed, outward):
    c = controller()
    c.observe(obs(speed=speed), True)
    c.command()
    c.observe(obs(), True)
    c.command()
    c.observe(obs(), False)
    _, info = c.command()
    assert info["outward_history"] == outward
    assert info["restart_alert"]
    assert info["override"] != outward


def test_no_loss_smoke_keeps_identity_and_undefined_recovery():
    root, scene = e.historical()[0]
    row, trace, events = d.rollout(root, scene, e.SEARCH, lambda x: np.zeros(2), 2)
    assert row["scenario"] == scene["scenario"] and len(trace) == 3
    assert not events and not row["exposed"]
    assert np.isnan(row["safe_completion"]) and np.isnan(row["confirmation_cost_s"])
