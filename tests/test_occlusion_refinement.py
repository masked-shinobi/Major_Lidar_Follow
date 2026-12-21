"""Lesson 16A causal control, paired denominators and registration checks."""

import json

import numpy as np
import pandas as pd
import pytest

from src.environments import occlusion_refinement_eval as ev

r, old = ev.refined, ev.old


def frame(lateral=0.2):
    x = np.ones(48, np.float32)
    x[36:42] = [
        2 / old.DISTANCE_SCALE,
        0,
        0,
        lateral / old.RELATIVE_VELOCITY_SCALE,
        0,
        0,
    ]
    return x


def test_audit_and_frozen_archive():
    assert ev.history()["frozen"]["checkpoint"].endswith("step_080000.zip")
    text = ev.audit()
    assert "1515" in text and "1523" in text and "4.14375" in text


def test_independent_manifest_only(tmp_path):
    scenes = ev.design(False)
    assert scenes == ev.design(False)
    assert not {s["seed"] for s in scenes} & {s["seed"] for s in ev.design(True)}
    assert pd.DataFrame(scenes).category.value_counts().to_dict() == dict(
        short=20, medium=20, long=20, static=30, moving=30
    )
    assert len(ev.prev.manifest(tmp_path, scenes)) == 120


def test_adaptive_orientation_and_uncertainty():
    yaw = []
    for side in (-0.25, 0.25):
        c = r.Refined(None)
        obs = frame(side)
        c.observe(obs, True)
        speeds = []
        for i in range(40):
            c.observe(obs, False)
            (v, w), mode = r.proposal(c.obs, c.observer)
            assert 0 <= v <= 0.18 and abs(w) <= 0.65
            speeds.append(v)
            if i == 3:
                yaw.append(w)
        assert max(speeds) > 0 and mode == "low_confidence" and v == w == 0
    assert yaw[0] < 0 < yaw[1]


def test_blocked_and_fallback_still_shielded(monkeypatch):
    c = r.Refined(None)
    obs = frame()
    obs[:36] = 0.03
    c.observe(obs, True)
    for _ in range(40):
        c.observe(obs, False)
        assert r.proposal(c.obs, c.observer)[0][0] == 0
    sent, d = c.command()
    assert d["intent"] == "low_confidence" and d["unresolved"]
    assert d["intervention"] and d["stop_rejection"]
    np.testing.assert_array_equal(sent, [-1, 0])
    assert c.tracker.allowance.min() >= c.observer.sigma


def test_hidden_invariance_and_confirmation():
    calls = []

    def policy(features):
        assert features.shape == (50,)
        calls.append(features)
        return np.zeros(2)

    def run(x):
        c = r.Refined(policy)
        obs = frame()
        c.observe(obs, True)
        raw = obs.copy()
        raw[:40] = x / 5
        masked, visible = old.detect(
            raw, dict(follower_state=[0, 0, 0], target_state=[x, 0, 0]), [], True
        )
        commands = []
        for hit in (False, False, True, False, True, True):
            c.observe(obs if hit else masked, hit)
            sent, d = c.command()
            commands.append(sent)
            assert d["recovery"] and d["residual_v"] == d["residual_w"] == 0.0
        c.observe(obs, True)
        assert c.command()[1]["state"] == "REACQUIRED"
        return commands

    np.testing.assert_array_equal(run(2), run(4))
    assert len(calls) == 2


def trace(visible, confirmed, following):
    return pd.DataFrame(
        dict(
            step=range(len(visible)),
            visible=visible,
            confirmed=confirmed,
            following=following,
            distance=1.0,
            prediction_error_m=np.nan,
            intervention=False,
            unresolved=False,
            **{k: False for k in ev.prev.FLAGS},
            **{k: 1.0 for k in ("sensor_us", "control_us", "filter_us", "step_us")}
        )
    )


def test_clock_origins_and_actual_hidden_ticks():
    t = trace(
        [True] * 2 + [False] * 2 + [True] * 7,
        [True] * 2 + [False] * 4 + [True] * 5,
        [True] * 3 + [False] + [True] * 7,
    )
    a, _ = ev.metrics(t, dict(phase="A", windows=[[2, 4]]), "smoke_limit")
    assert a["hidden_pct"] == 50 and a["hidden_ticks"] == 2
    assert a["first_visibility_s"] == 0.2 and a["first_confirmation_s"] == 0.4
    assert a["confirmation_to_stable_s"] == 0.4
    assert a["post_blackout_cost_s"] == pytest.approx(0.6)
    assert a["horizon_following_pct"] == 6


def test_censored_versus_unexposed():
    b = dict(phase="B", windows=[])
    t = trace([True, False, False], [True, False, False], [False] * 3)
    lost, _ = ev.metrics(t, b, "time_limit")
    assert lost["never_reacquired"] == lost["censored"] == 1
    assert lost["confirmation_cost_s"] == 15 and not lost["first_reacquired"]
    t["visible"] = t["confirmed"] = True
    clear, _ = ev.metrics(t, b, "time_limit")
    assert np.isnan(clear["hidden_pct"]) and np.isnan(clear["confirmation_cost_s"])
    data = pd.DataFrame([lost, clear]).assign(policy=ev.NEW)
    assert ev.summary(data).iloc[0].actual_hidden_pct == 0


def synthetic(phase):
    t = trace(
        [True, False, True, True, True], [True, False, False, False, True], [True] * 5
    )
    row, _ = ev.metrics(t, dict(phase=phase, windows=[[1, 2]]), "time_limit")
    rows = []
    for i in range(60):
        for label in ev.POLICIES:
            d = dict(
                row,
                scenario=str(i),
                phase=phase,
                policy=label,
                seed=i,
                category=str(i % 2),
                steps=150,
                safe_completion=1,
                horizon_following_pct=50.0,
            )
            if label == ev.NEW:
                d["horizon_following_pct"] += 1
            rows.append(d)
    return pd.DataFrame(rows)


def test_phase_specific_endpoints_and_unresolved_veto():
    for phase in "AB":
        e = synthetic(phase)
        p = ev.paired(e, phase)
        pd.testing.assert_frame_equal(
            p, ev.paired(e.sample(frac=1, random_state=7), phase)
        )
        assert ev.decision(e, p, phase, True)["accepted"] is None
        assert ev.decision(e, p, phase, False)["accepted"] == (phase == "A")
        e.loc[e.policy == ev.NEW, "unresolved"] = 1
        assert (
            ev.decision(e, ev.paired(e, phase), phase, False)["status"]
            == "safety failed"
        )


def test_exposure_mismatch_and_noninferiority():
    e = synthetic("B")
    e.loc[e.policy != ev.NEW, "confirmation_cost_s"] = 2.0

    def verdict():
        return ev.decision(e, ev.paired(e, "B"), "B", False)["status"]

    assert verdict() == "supported"
    e.loc[2, "first_loss"] = np.nan
    assert verdict() == "inconclusive"
    e.loc[2, "first_loss"] = 1
    e.loc[e.policy == ev.NEW, "horizon_following_pct"] = 45.0
    assert verdict() == "degradation"
    with pytest.raises(ValueError):
        ev.paired(e.iloc[1:], "B")


def test_registration_detects_edits(tmp_path):
    config = tmp_path / "config.json"
    config.write_text("{}")
    initial = {"registration": {"config.json": ev.h.digest(config)}}
    (tmp_path / "registered.json").write_text(json.dumps(initial))
    config.write_text('{"smoke":false}')
    with pytest.raises(ValueError, match="config"):
        ev.registered(tmp_path, initial)
