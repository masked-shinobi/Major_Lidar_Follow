"""Lesson 18 validation without production training or evaluation."""

from collections import Counter
import numpy as np
import pandas as pd
import pytest
import torch
from src.environments import multiseed_evaluation as ev
from src.environments import multiseed_training as tr


def test_reference():
    c = tr.config(False)
    assert c["schedule"] == list(range(10000, 80001, 10000))
    assert (
        c["rewards"]["Hybrid"]["physical_penalty"] == 100
        and tr.h.COMMON.physical_penalty == 250
    )
    assert c["shield"]["ticks"] == 3
    tr.check(tr.h.SAC.load(tr.h.FILES[tr.h.HYBRID], device="cpu"), 42, 80000)


def test_independent_initialization():
    hashes = []
    for seed in (*tr.TEST, tr.TEST[0]):
        with tr.environment() as env:
            model = tr.fresh(seed, env)
            tr.check(model, seed, 0)
            hashes.append(tr.fingerprint(model))
    assert len(set(hashes)) == 3 and hashes[0] == hashes[-1]


def test_resume(tmp_path):
    torch.set_num_threads(2)
    seed = 53000101
    with pytest.raises(InterruptedError):
        tr.run_seed(tmp_path, seed, [8, 16], True)
    tr.run_seed(tmp_path, seed, [8, 16])
    with tr.environment() as env:
        model, state = tr.restore(tmp_path / "step_000016", env, seed, 16)
        assert state["step"] == model.replay_buffer.pos == 16
        sampled = model.replay_buffer.actions[:16].copy()
    with tr.environment() as env:
        reference = tr.fresh(seed, env)
        reference.learn(16)
        np.testing.assert_array_equal(sampled, reference.replay_buffer.actions[:16])
        np.testing.assert_array_equal(model._last_obs, reference._last_obs)
    (tmp_path / "step_000016" / "episodes.csv").write_text("corrupt")
    with pytest.raises(ValueError, match="Changed file"):
        tr.run_seed(tmp_path, seed, [8, 16])


def test_missing_checkpoint(tmp_path):
    (tmp_path / "step_000008").mkdir()
    with pytest.raises(ValueError, match="gap"):
        tr.run_seed(tmp_path, 42, [8, 16])


def test_manifest():
    s = ev.design()[1]
    assert s == ev.design()[1]
    assert Counter(x["category"] for x in s) == dict.fromkeys(ev.CATS, 10)
    assert len({x["seed"] for x in s} | set(tr.SEEDS + tr.TEST)) == 66
    assert Counter(x["phase"] for x in s) == {"D": 50, "A": 6, "B": 4}
    assert not {x["seed"] for x in s}.intersection(
        x["seed"] for x in ev.design(True)[1]
    )


@pytest.mark.parametrize("version", ev.FILTERS)
def test_zero_residual(version, tmp_path):
    _, s = ev.design(True)
    ev.a.prev.prev.manifest(tmp_path, s)
    row, _, _ = ev.episode(tmp_path, s[0], "Classical", version, None, 3)
    assert (
        row["inference_us"]
        == row["mean_abs_residual_v"]
        == row["mean_abs_residual_w"]
        == 0
    )


@pytest.mark.parametrize(
    "actor,fn", [("Seed 1", None), ("Historical", None), ("Classical", lambda _: 0)]
)
def test_routing(actor, fn):
    with pytest.raises(ValueError, match="routing"):
        ev.episode(None, None, actor, "V5", fn, 1)


def synthetic():
    rows = []
    for i in range(60):
        for j, x in enumerate(ev.ACTORS):
            for version in ev.FILTERS:
                r = dict.fromkeys(ev.a.METRICS, 0.0)
                r.update(
                    actor=x,
                    filter=version,
                    policy=x + " " + version,
                    category=ev.CATS[i // 10],
                    scenario=i,
                    horizon_following_pct=[20, 87, 21, 25, 29][j] + i // 10,
                    safe_completion=1,
                    physical_collision=False,
                    boundary_violation=False,
                    first_reacquired=np.nan,
                )
                rows.append(r)
    return pd.DataFrame(rows)


def test_aggregation_and_pairing():
    e = synthetic()
    p = ev.statistics(e)
    one = p[p.scope == "primary"].iloc[0]
    assert one.n == 60 and one.delta == one.low == one.high == 5
    assert p.loc[p.metric == "first_reacquired", "n"].sum() == 0
    s = ev.seed_table(ev.a.summarize(e))
    x = s[(s.metric == ev.PRIMARY) & (s.version == "V5")].iloc[0]
    assert x.seeds == 3 and x.sd == 4 and x["mean"] == 27.5 and not x.historical_inside
    assert ev.decision(e, p, False)["consistent_direction"]
    e.loc[9, "physical_collision"] = True
    assert not ev.decision(e, p, False)["observed_safety_V5"]
    assert "Smoke" in ev.decision(e, p, True)["status"]


def test_incomplete_pairs():
    with pytest.raises(ValueError, match="Unmatched"):
        ev.statistics(synthetic().iloc[:-1])


def test_inference_thresholds():
    assert ev.classify("mae", -0.1, -0.051) == "practical improvement"
    assert ev.classify(ev.PRIMARY, -2, -1) == "demonstrated degradation"
    assert ev.classify(ev.PRIMARY, -1, 2) == "inconclusive"
    assert ev.classify(ev.PRIMARY, 2, 3) == "supported improvement"
