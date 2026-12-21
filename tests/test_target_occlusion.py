"""Lesson 16 regression and small, deterministic integration checks."""

import json
import numpy as np
import pandas as pd
import pytest

from src.environments import target_occlusion as oc
from src.environments import target_occlusion_eval as ev


def frame():
    obs = np.ones(48, np.float32)
    obs[36:42] = [2 / oc.DISTANCE_SCALE, 0, 0.2 / oc.RELATIVE_VELOCITY_SCALE, 0, 0, 0]
    return obs


@pytest.mark.parametrize(
    "x,y,hidden", [(1, 0.3, True), (1, 0.31, False), (-1, 0, False), (3, 0, False)]
)
def test_sight_line(x, y, hidden):
    info = dict(follower_state=[0, 0, 0], target_state=[2, 0, 0], obs0_x=x, obs0_y=y)
    _, visible = oc.detect(frame(), info, [dict(radius=0.3)], geometric=True)
    assert visible != hidden


@pytest.mark.parametrize("strategy", ["stop", "search"])
@pytest.mark.parametrize("geometric", [False, True])
def test_hidden_truth_cannot_change_any_controller_input(
    monkeypatch, strategy, geometric
):
    calls = []

    def spy(*args):
        calls.append(args)
        raise AssertionError("Tracking during loss")

    monkeypatch.setattr(oc, "obstacle_aware_controller", spy)

    def run(x):
        ctrl = oc.Controller(spy, strategy)
        ctrl.observe(frame(), True)
        raw = frame()
        raw[:40] = x / 5
        info = dict(
            follower_state=[0, 0, 0],
            target_state=[x, 0, 1],
            obs0_x=1,
            obs0_y=0,
            target_id=x,
            relative_velocity=[x, x],
            distance=x,
        )
        masked, visible = oc.detect(
            raw, info, [dict(radius=0.3)], not geometric, geometric
        )
        assert not visible and masked[:36].min() < 1
        for _ in range(3):
            ctrl.observe(masked, False)
            action, d = ctrl.command()
        assert d["recovery"] and not calls and d["residual_v"] == d["residual_w"] == 0
        return masked, ctrl.obs, ctrl.tracker.future, action

    for a, b in zip(run(2), run(4)):
        np.testing.assert_array_equal(a, b)


def test_last_observation_and_confidence():
    ev.validate()
    o = oc.Observer(oc.Recovery(predict_ticks=2))
    obs = frame()
    o.update(obs, True)
    for i, state in enumerate(["TARGET_LOST", "PREDICTION", "SEARCHING"], 1):
        before = o.sigma
        o.update(obs, False)
        assert o.state == state and o.sigma > before
    np.testing.assert_allclose(o.p, [2.04, 0], atol=1e-6)
    np.testing.assert_allclose(o.last[0], [2, 0])
    np.testing.assert_allclose(o.last[1], [0.2, 0])
    assert not o.velocity.any()


def test_confirmation_interrupt_and_resume():
    calls = []
    c = oc.Controller(lambda x: calls.append(x) or np.zeros(2), "search")
    for visible in [True, False, True, True, False, True, True, True, True]:
        c.observe(frame(), visible)
        _, d = c.command()
        if len(calls) == 2:
            assert d["state"] == "REACQUIRED"
    assert len(calls) == 3 and c.observer.state == "TRACKING"


def test_blackout_and_reset():
    class Task:
        def reset(self, seed):
            return frame(), dict(
                follower_state=[0, 0, 0], relative_position=np.array([2, 0])
            )

        def step(self, action):
            raw, info = self.reset(1)
            return raw, 0, False, False, dict(info, reward_terms={"r": 0})

    env = oc.VisibilityEnv(
        Task(), dict(phase="A", seed=1, objects=[], windows=[[1, 3]]), None, "stop"
    )
    env.reset()
    assert [env.step()[1]["visible"] for _ in range(3)] == [False, False, True]
    env.scene["windows"] = [[0, 1]]
    env.reset()
    assert env.control.observer.last is None and env.control.tracker.previous is None
    assert env.control.observer.age == 1


@pytest.mark.parametrize("strategy", ["stop", "search"])
def test_recovery_unresolved_and_stop_checked(strategy):
    c = oc.Controller(None, strategy)
    obs = frame()
    obs[:36] = 0.03
    c.observe(obs, True)
    c.observe(obs, False)
    sent, d = c.command()
    assert d["unresolved"] and d["stop_rejection"]
    np.testing.assert_array_equal(sent, [-1, 0])


def test_flicker_and_censoring():
    trace = pd.DataFrame(
        dict(
            step=range(9),
            visible=[1, 0, 1, 0, 1, 1, 1, 1, 0],
            confirmed=[1, 0, 0, 0, 0, 0, 1, 1, 0],
            following=True,
        )
    )
    a, b = ev.events(trace, "time_limit")
    assert a["reacquire_s"] == 0.5 and a["stable_censored"] and a["hidden_ticks"] == 2
    assert b["censored"] and b["censor_reason"] == "time_limit"
    assert ev.events(trace, "time_limit", hold=2)[0]["stable_s"] == 0.1


def test_generation_without_evaluation(tmp_path):
    scenes = list(ev.scenarios())
    assert len({s["seed"] for s in scenes}) == 120
    assert [
        sum(s["category"] == k for s in scenes)
        for k in ("short", "medium", "long", "static", "moving")
    ] == [20, 20, 20, 30, 30]
    assert list(ev.scenarios()) == scenes
    ev.manifest(tmp_path, scenes)


def test_frozen_smoke_report(tmp_path, monkeypatch):
    monkeypatch.setattr(ev, "ROOT", tmp_path)
    start = ev.perf_counter()
    folder, policy, initial = ev.setup(True)
    assert np.asarray(policy(np.zeros(50, np.float32))).shape == (2,)
    scenes = list(ev.scenarios(1700000))
    scenes[0]["windows"] = [[1, 3]]
    scenes = ev.manifest(folder, [scenes[0], scenes[60]])
    parts = {k: ev.evaluate(folder, scenes, policy, k, 6) for k in "AB"}
    assert parts["A"][0].recovered.sum() == 4
    decision = ev.report(folder, parts, initial, start)
    assert decision["B"]["Hybrid"]["accepted"] is None
    assert (folder / "experimental_report.txt").exists()
    assert json.loads((folder / "integrity.json").read_text())["unchanged"]
    assert (folder / "B/reacquisition.csv").exists()


def test_paired_safety_gate():
    rows = []
    for i in range(60):
        for label in ev.POLICIES:
            search = int(label.endswith("search"))
            rows.append(
                dict(
                    policy=label,
                    phase="B",
                    seed=i,
                    scenario=str(i),
                    category="moving",
                    encountered=1,
                    first_reacquired=search,
                    first_stable=search,
                    reacquisition_rate=search,
                    horizon_following_pct=search,
                    mae=1.0,
                    safe_completion=1,
                    hidden_s=1.0,
                    unresolved=0,
                    termination="time_limit",
                    physical_collision=False,
                    boundary_violation=False,
                )
            )
    e = pd.DataFrame(rows)
    p = ev.comparisons(e, 100)
    assert ev.acceptance(e, p, False)["Hybrid"]["accepted"]
    e.loc[e.policy == "Hybrid_search", "boundary_violation"] = True
    assert not ev.acceptance(e, p, False)["Hybrid"]["accepted"]
    with pytest.raises(ValueError):
        ev.comparisons(e.iloc[1:])
