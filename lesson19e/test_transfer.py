from collections import Counter
import json
from pathlib import Path
import numpy as np
import pandas as pd
import pytest
from main import scenarios, MODES, SEED, IR, Policy, sim, measure
from apps.interactive_robot_sim.worlds import validate
from report import contrasts


def test_design():
    cases = list(scenarios())
    assert set(Counter(s["id"].split("-")[0] for s in cases).values()) == {5}
    assert len({s["id"] for s in cases}) == 30
    assert 2 * len(MODES) * len(cases) == 240
    for s in cases:
        validate(s["layout"])
        assert len(s["commands"]) == 150
        for command in s["commands"]:
            sim.command_pair(command)


@pytest.mark.parametrize("mode", MODES)
def test_dynamic_parity(mode, tmp_path):
    s = next(s for s in scenarios() if s["id"] == "dynamic-1")
    ir = IR(tmp_path, s)
    p = Policy(mode, SEED)
    reference = sim.Simulation(s["layout"], mode.replace("_", " ").title())
    reference.paused = False
    previous = None
    try:
        f, t, x, _ = ir.start()
        for cmd in s["commands"][:6]:
            frame, visible = measure(x[:36] * 6, f, t, previous, ir.objects, False)
            np.testing.assert_allclose(frame, x, atol=1e-6)
            v, w, data = p.step(frame, bool(visible))
            ref = reference.step(cmd)
            np.testing.assert_allclose([v, w], ref["executed"], atol=1e-6)
            previous = f, t
            f, t, x, _ = ir.advance(p, v, w, cmd)
            np.testing.assert_allclose(t, ref["target"], atol=1e-6)
            np.testing.assert_allclose(ir.objects[0]["xy"], ref["objects"][0]["xy"])
    finally:
        ir.close()
        reference.close()


def test_hidden_truth():
    f = np.array([2, 5, 0.5])
    frames = [
        measure(np.full(36, r), f, np.array([x, 5, 0]), None, [], True)
        for r, x in [(1, 3), (5, 7)]
    ]
    assert not any(v for _, v in frames)
    np.testing.assert_array_equal(frames[0][0], frames[1][0])
    assert not frames[0][0][36:40].any()


def test_interaction_and_pairing():
    df = pd.DataFrame(
        dict(sim=s, mode=m, scenario=str(i), value=i + g * (1 + h))
        for g, s in enumerate(["IR", "Gazebo"])
        for h, m in enumerate(["classical_v4", "hybrid_v4"])
        for i in range(5)
    )
    result = list(contrasts(df.iloc[::-1]))
    item = next(x for x in result if x["comparison"].startswith("interaction"))
    assert item["lower"] == item["upper"] == item["delta"] == 1 and item["n"] == 5


def test_decision_replay():
    files = sorted(
        Path(__file__).parent.glob("runs/smoke-*/*_hybrid_v5_Gazebo/trace.jsonl")
    )
    if not files:
        pytest.skip("requires recorded headless smoke")
    p = Policy("hybrid_v5", SEED)
    lines = files[-1].read_text().splitlines()
    assert len(lines) == 150
    for line in lines:
        r = json.loads(line)
        v, w, data = p.step(r["frame"], r["visible"])
        np.testing.assert_allclose([v, w], [r["v"], r["w"]], atol=1e-6)
        assert data["intervention"] == r["intervention"]
        assert data["state"] == r["state"]


@pytest.mark.skipif(
    __import__("os").environ.get("CHECK_GAZEBO") != "1", reason="use run.sh live-test"
)
def test_consecutive_servers(tmp_path):
    from backends import Gazebo

    for index in range(2):
        folder = tmp_path / str(index)
        folder.mkdir()
        s = next(s for s in scenarios() if s["id"] == f"dynamic-{index}")
        env = Gazebo(folder, s)
        try:
            env.start()
            y = env.objects[0]["xy"][1]
            for cmd in s["commands"][:3]:
                f, t, x, a = env.advance(None, 0.1, 0.0, cmd)
                assert abs(a["delay"]) < 0.011 and a["skew"] <= 0.022
                assert len(x) == 36 and "wheel" in a
            assert env.objects[0]["xy"][1] > y
        finally:
            env.close()
