"""Lesson 17 contract, isolation, reproducibility and inference checks."""

import json
from collections import Counter

import numpy as np
import pandas as pd
import pytest

from src.environments import architecture_ablation as a


def frame(x=1.6, y=0.3, v=0.1):
    obs = np.ones(48, np.float32)
    obs[36:42] = [
        x / a.old.DISTANCE_SCALE,
        y / a.old.DISTANCE_SCALE,
        v / a.old.RELATIVE_VELOCITY_SCALE,
        0,
        0,
        0,
    ]
    return obs


def policy(features):
    assert features.shape == (50,)
    return np.array([0.4, -0.5], np.float32)


def test_checkpoint_contract():
    fn, arch = a.compatibility()
    assert arch["steps"] == 80000 and arch["updates"] == 19750
    assert arch["training_reward"]["physical_penalty"] == 100
    assert arch["evaluation_reward"]["physical_penalty"] == 250
    x = np.zeros(50, np.float32)
    np.testing.assert_array_equal(fn(x), fn(x))
    with pytest.raises(ValueError):
        fn(x[:48])


def test_classical_has_no_actor_and_exact_zero():
    c = a.controller(a.CLASSICAL, lambda _: pytest.fail("Actor invoked"))
    c.observe(frame(), True)
    _, d = c.command()
    assert c.policy is None and d["residual_v"] == d["residual_w"] == 0.0
    base = a.old.obstacle_aware_controller(frame()[:42])
    np.testing.assert_allclose(
        [d["proposed_v"], d["proposed_w"]], a.v3.decode_action(base).ravel()
    )


@pytest.mark.parametrize("label", a.ARMS)
def test_instances_reset_and_masking(label):
    left = a.controller(label, policy)
    right = a.controller(label, policy)
    assert left.tracker is not right.tracker and left.observer is not right.observer
    left.observe(frame(), True)
    left.command()
    left.observe(frame(), False)
    _, info = left.command()
    assert info["recovery"] and info["residual_v"] == info["residual_w"] == 0
    assert right.observer.last is None and right.tracker.previous is None
    assert (info["proposed_w"] == 0) == (label == a.STOP)
    for _ in range(3):
        left.observe(frame(), True)
    assert left.observer.state == "REACQUIRED"


def test_stop_is_a_request_not_actuator_lock():
    c = a.controller(a.STOP, policy)
    c.observe(frame(-0.9, 0, 0), True)
    c.command()
    c.observe(frame(), False)
    action, d = c.command()
    assert d["proposed_v"] == d["proposed_w"] == 0.0
    assert d["intervention"] and d["restart_alert"]
    assert a.v3.decode_action(action).ravel()[0] > 0


def test_unchanged_hybrid_reference_packets():
    for name, ref in [
        (a.V3, a.old.Controller(policy, "search")),
        (a.V4, a.v4.Guarded(policy, "search")),
        (a.FULL, a.v5.Reserve(policy)),
    ]:
        c = a.controller(name, policy)
        for visible in (True, False, False, True, True, True):
            for item in (c, ref):
                item.observe(frame(), visible)
            np.testing.assert_array_equal(c.command()[0], ref.command()[0])
    with pytest.raises(ValueError):
        a.controller(a.FULL, None)


def test_design_is_paired_geometry_only(tmp_path):
    scenes = a.design()
    assert scenes == a.design() and len(scenes) == 120
    assert Counter(s["category"] for s in scenes) == dict.fromkeys(a.CATEGORIES, 20)
    assert len({s["seed"] for s in scenes}) == 120
    assert not {s["seed"] for s in scenes} & {s["seed"] for s in a.design(True)}
    assert sum(s["phase"] == "A" for s in scenes) == 10
    assert sum(s["phase"] == "B" for s in scenes) == 10
    for s in scenes:
        a.prev.b.validate(s)
        if s["category"] in a.CATEGORIES[:3]:
            assert len(s["objects"]) == (0, 1, 3)[a.CATEGORIES.index(s["category"])]
        if s["category"] == "Dynamic":
            assert any(o["moving"] for o in s["objects"])
    a.prev.prev.manifest(tmp_path, scenes)


def test_short_episode_parity_and_missing_recovery(tmp_path):
    s = a.prev.prev.manifest(tmp_path, a.design(True)[:1])[0]
    for label in a.ARMS:
        row, t, r = a.rollout(tmp_path, s, label, policy, 4)
        assert row["steps"] == 4 and not r and np.isnan(row["first_reacquired"])
        assert row["horizon_following_pct"] == pytest.approx(
            row["executed_pct"] * 4 / 150
        )
        assert np.isnan(row["safe_completion"])
        assert row["smooth_v"] == pytest.approx(
            np.abs(np.diff(np.r_[0.0, t.v.iloc[1:]])).mean()
        )
        if label == a.CLASSICAL:
            assert row["mean_abs_residual_v"] == 0 and row["inference_us"] == 0


def test_bootstrap_strata_sd_effect_and_missing():
    def paired(x):
        return a.paired_stats(x, ["a", "a", "b", "b"], np.random.default_rng(1))

    r = paired([1.0, 1.0, 3.0, 3.0])
    assert r["low"] == r["high"] == r["delta"] == 2
    assert r["sd_difference"] == pytest.approx(np.sqrt(4 / 3))
    assert r["dz"] == pytest.approx(np.sqrt(3))
    assert np.isnan(paired([0.0] * 4)["dz"])
    assert np.isnan(paired([np.nan] * 4)["low"])
    assert paired([1, np.nan, 2, np.nan])["n"] == 2


def test_binary_discordance_and_family_correction():
    assert a.FAMILY == 7 and a.DRAWS == 5000
    r = a.paired_stats([1] * 8 + [0] * 12, ["x"] * 20, np.random.default_rng(17), True)
    assert r["exact_p"] == pytest.approx(2 / 256)
    assert r["adjusted_p"] == pytest.approx(14 / 256)
    assert (
        a.endpoint("first_stable", pd.Series(dict(**r, exposure_mismatch=0)))
        == "inconclusive"
    )


def test_decisions_and_pairing():
    rows = []
    for i in range(20):
        for label in a.ARMS:
            item = dict.fromkeys(a.METRICS, 0.0)
            item.update(
                policy=label,
                category="Occlusion",
                scenario=str(i),
                seed=i,
                safe_completion=1,
                first_loss=3.0,
                horizon_following_pct=10 if label == a.FULL else 5.0,
            )
            rows.append(item)
    e = pd.DataFrame(rows)
    p = a.comparisons(e)
    assert p.primary.sum() == 7
    primary, result = a.conclusions(e, p, False)
    assert result["comparisons"]["A"]["status"] == "supported contribution"
    assert result["comparisons"]["C"]["status"] == "inconclusive"
    assert result["promoted"] is False
    assert a.conclusions(e, p, True)[0].conclusion.eq("not evaluated").all()
    e.loc[e.policy == a.FULL, "physical_collision"] = 1
    assert (
        a.conclusions(e, a.comparisons(e), False)[1]["comparisons"]["A"]["status"]
        == "inconclusive"
    )
    with pytest.raises(ValueError):
        a.comparisons(e.iloc[1:])


def test_registration_integrity(tmp_path):
    path = tmp_path / "config.json"
    path.write_text("{}")
    initial = {str(path): a.h.digest(path)}
    (tmp_path / "registered.json").write_text(json.dumps(initial))
    path.write_text('{"smoke":true}')
    with pytest.raises(ValueError):
        a.verify(tmp_path, initial)
