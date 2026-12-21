"""Lesson 16C tests. No independent evaluation rollouts."""

import numpy as np
import pandas as pd
import pytest

from src.environments import robust_occlusion_eval as c

v = c.v5
old = c.d.old


def frame(x=1.0, vx=0.0):
    z = np.ones(48, np.float32)
    z[36:42] = [x / old.DISTANCE_SCALE, 0, vx / old.RELATIVE_VELOCITY_SCALE, 0, 0, 0]
    return z


def test_stationary_closing_and_resume():
    guard = v.Reserve(None)
    guard.observe(frame(vx=-0.25), True)
    guard.command()
    guard.observe(frame(), True)
    risk = guard.risk()
    assert risk["closing_mps"] == pytest.approx(0.25)
    assert risk["turn_ticks"] == 14 and risk["reserve_alert"]
    assert risk["escape_s"] == pytest.approx(1.65)
    guard.observe(frame(vx=0.25), True)
    assert not guard.risk()["reserve_alert"]


def test_receding_does_not_disable_hidden_guard():
    guard = v.Reserve(None)
    for obs in (frame(vx=0.2), frame()):
        guard.observe(obs, True)
        guard.command()
    guard.observe(frame(), False)
    sent, info = guard.command()
    assert info["outward_history"] and info["restart_alert"]
    assert info["reserve_alert"] and info["v5_override"]
    np.testing.assert_array_equal(sent, [-1, -1])


def test_hidden_disk_center_uses_ego_only():
    guard = v.Reserve(None)
    guard.observe(frame(2, 0.25), True)
    obs = frame()
    obs[40:42] = [0.3 / v.V, 0.5 / v.W]
    guard.observe(obs, False)
    np.testing.assert_allclose(
        guard.anchor, v.v3.rotation(-0.05) @ [1.97, 0], atol=1e-6
    )
    assert guard.risk()["hidden_radius_m"] == pytest.approx(0.06)
    guard.observe(obs, False)
    assert guard.risk()["hidden_radius_m"] == pytest.approx(0.12)
    assert not np.array_equal(guard.anchor, guard.observer.p)


def test_cold_start_and_hidden_leakage():
    def run(x):
        guard = v.Reserve(lambda obs: pytest.fail("SAC during loss"))
        raw = frame(x, 0.2)
        raw[:36] = x / 5
        masked, visible = old.detect(
            raw, dict(follower_state=[0, 0, 0], target_state=[x, 0, 0]), [], True
        )
        guard.observe(masked, visible)
        assert guard.risk() == {}
        guard.observe(frame(vx=0.25), True)
        guard.observe(masked, visible)
        return guard.command()[0]

    np.testing.assert_array_equal(run(2.0), run(4.0))


@pytest.mark.parametrize("crowded", [True, False])
def test_inherit_v3_and_v4(crowded):
    first = frame()
    if crowded:
        first[:36] = 0.03
    before = v.v4.Guarded(None, "search")
    after = v.Reserve(None)
    for g in [before, after]:
        g.observe(first, True)
        g.command()
        g.observe(first, False)
    raw, ref = before.command()
    sent, result = after.command()
    np.testing.assert_array_equal(sent, raw)
    assert not result["v5_override"]
    assert result["unresolved"] == ref["unresolved"]
    assert ref["unresolved"] if crowded else ref["override"]


def test_previous_contact_and_visibility():
    scene = c.previous(c.FAIL)
    assert scene["phase"] == "D" and not scene["windows"]
    p = c.prev.prior.ev.frozen()
    before, t, _ = c.run(c.ARCHIVE, scene, c.V4, p)
    assert before["target_contact"] and before["steps"] == 81
    assert t.visible.all() and before["restart_alerts"] == 0
    assert t.loc[71, "mode"] == "arc" and t.loc[75, "unresolved"]
    assert before["unresolved"] == 7
    for root, s in [(c.ARCHIVE, scene), (c.d.ARCHIVE, c.d.failed_scene())]:
        row, trace, _ = c.run(root, s, c.V5, p)
        assert row["safe_completion"] and row["min_clearance"] > 0.2
        assert row["reserve_actions"] > 0 and not row["unresolved"]
        assert (trace.loc[trace.v5_override == True, "v"] == 0).all()


def test_new_design_geometry_and_reversals(tmp_path):
    scenes = c.design()
    assert c.b.Counter(s["category"] for s in scenes) == {k: 20 for k in c.GROUPS}
    assert len({s["seed"] for s in scenes}) == 120
    assert not {s["seed"] for s in scenes} & {s["seed"] for s in c.design(True)}
    assert scenes == c.design()
    for s in scenes:
        if s["category"] == "reversal":
            f = np.asarray(s["follower"][:2])
            path = c.sim.robot_path(s["target"], np.array(s["commands"]))
            dist = np.linalg.norm(path - f, axis=1)
            a, b = s["windows"][0]
            k = int(next(k for k, v in s["events"].items() if v == "reverse"))
            assert a < k < b and dist[1] > dist[0] and dist[k] < dist[k - 1]
        if s["category"] == "approach":
            f = np.asarray(s["follower"][:2])
            path = c.sim.robot_path(s["target"], np.array(s["commands"]))
            a, b = s["windows"][0]
            assert np.linalg.norm(path[b] - f) < np.linalg.norm(path[a] - f)
    c.prev.manifest(tmp_path, scenes)


def synthetic():
    rows = []
    for j, k in enumerate(c.GROUPS):
        for i in range(20):
            for label in c.ARMS:
                row = dict.fromkeys(c.b.METRICS + c.EXTRA, 0.0)
                row.update(
                    scenario=k + str(i),
                    category=k,
                    seed=j * 20 + i,
                    policy=label,
                    first_loss=40.0,
                    safe_completion=1,
                    termination="time_limit",
                    restart_alerts=0,
                    restart_overrides=0,
                    losses=1,
                    recovered=1,
                    never_reacquired=0,
                    censored=0,
                    stable_censored=0,
                    first_visibility_s=0.0,
                    confirmation_to_stable_s=0.0,
                )
                rows.append(row)
    replay = pd.DataFrame(
        [
            dict(scenario=k, policy=label, safe_completion=1)
            for k in (c.FAIL, c.d.FAILURE)
            for label in c.ARMS
        ]
    )
    reg = pd.DataFrame(
        [
            dict(scenario=s["scenario"], policy=k, safe_completion=1)
            for _, s in c.history_cases()
            for k in (c.V4, c.V5)
        ]
    )
    return rows, replay, reg


def test_paired_gate_and_no_promotion():
    rows, replay, reg = synthetic()
    e = pd.DataFrame(rows)
    p = c.compare(e)

    def verdict():
        return c.decision(replay, reg, e, p, False)

    assert c.MARGINS == c.b.MARGINS and c.DRAWS == 5000
    assert verdict()["accepted"] and not verdict()["promoted"]
    assert c.decision(replay, reg, e, p, True)["accepted"] is None
    mask = (p.metric == "min_clearance") & (p.policy == c.V5) & (p.reference == c.V4)
    p.loc[mask, "low"] = -0.03
    assert verdict()["status"] == "inconclusive"
    p.loc[mask, "high"] = -0.025
    assert verdict()["status"] == "rejected"
    p.loc[mask, ["high", "low"]] = 0.0
    p.loc[mask, "exposure_mismatch"] = 1
    assert verdict()["status"] == "inconclusive"
    p.loc[mask, "exposure_mismatch"] = 0
    reg.loc[1, "safe_completion"] = 0
    assert verdict()["status"] == "rejected"
    reg.loc[1, "safe_completion"] = 1
    e.loc[2, "physical_collision"] = 1
    assert not verdict()["safety_pass"]
    with pytest.raises(ValueError):
        c.compare(e.iloc[1:])
