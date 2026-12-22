"""Real IR-SIM integration checks for Lesson 18A. All exports use pytest temp paths."""

from contextlib import closing
import json
from time import perf_counter

import numpy as np
import pytest

from apps.interactive_robot_sim import __main__ as app
from apps.interactive_robot_sim import simulation as sim
from apps.interactive_robot_sim.keyboard import Keyboard, STOP, command_pair
from apps.interactive_robot_sim.recording import Replay
from apps.interactive_robot_sim.session import Session
from apps.interactive_robot_sim.worlds import CUSTOM, Editor, LAYOUTS, disk, scene, validate

pg = app.pg


@pytest.fixture(scope="module", autouse=True)
def historical_files():
    paths = [sim.EVALUATION / "model_manifest.json", sim.EVALUATION / "episodes.csv",
             sim.EVALUATION / "acceptance.json", sim.PRODUCTION / "training_metrics.csv",
             *[sim.checkpoint(seed)[0] for seed in sim.SEEDS],
             *(sim.ROOT / "src").rglob("*.py"),
             *(sim.ROOT / "notebooks").rglob("*.ipynb"),
             *(sim.ROOT / "simulations").rglob("*.yaml")]
    before = {p: sim.training.h.digest(p) for p in paths}
    yield
    assert before == {p: sim.training.h.digest(p) for p in paths}


def test_simultaneous_input_and_stop_priority():
    keys = Keyboard()
    keys.press("w")
    keys.press("left")
    v, w = keys.command()
    assert 0 < v <= 0.6 and 0 < w <= 1.5
    keys.press("d")
    assert keys.command() == (v, 0)
    for key in ("space", "s", "down"):
        keys.press(key)
        assert keys.command() == STOP
        keys.release(key)
    keys.release("left")
    assert keys.command() == (v, -w)
    keys.clear()
    assert keys.command() == STOP


@pytest.mark.parametrize("pair", [(-0.1, 0), (0.61, 0), (0, -1.51), (0, 1.51), (float("nan"), 0)])
def test_target_limits(pair):
    with pytest.raises(ValueError):
        command_pair(pair)


def test_boundary_clips_translation_only():
    assert sim.bounded_target((9.74, 4., 0.), (0.6, -1.5)) == (0., -1.5)


def test_custom_edit_and_invalid_clearance():
    editor = Editor([])
    editor.press((5, 3))
    editor.release((5, 3))
    editor.press((5, 3))
    editor.release((6, 3))
    assert editor.objects == [disk(6, 3)]
    for point in ((2, 5), (4, 5), (6.5, 3), (0.2, 5), (float("nan"), 7)):
        editor.press(point)
        with pytest.raises(ValueError):
            editor.release(point)
        assert editor.objects == [disk(6, 3)]
    editor.press((6, 3), remove=True)
    assert editor.objects == []
    altered = scene(CUSTOM)
    altered["follower"] = [0, 0, 0]
    with pytest.raises(ValueError):
        validate(altered)


@pytest.mark.parametrize("scenario", LAYOUTS)
def test_scenarios(scenario):
    with closing(sim.Simulation(scene(scenario), "Classical V4")) as run:
        assert len(run.row["scan"]) == 36
        run.paused = False
        row = run.step((0.4, 1.0))
        np.testing.assert_allclose(row["target"], [4.04, 5, .1], atol=1e-6)
        assert row["step"] == 1 and row["time_s"] == .1
        if scenario == "Moving obstacles":
            assert row["objects"][0]["xy"][1] == pytest.approx(3.72)


@pytest.mark.parametrize("seed", sim.SEEDS)
def test_verified_model(seed):
    with closing(sim.Simulation(scene("Empty world"), seed=seed)) as run:
        assert run.model_info["sha256"] == sim.checkpoint(seed)[1]
        assert run.model.observation_space.shape == (50,)
        run.paused = False
        row = run.step((.35, .3))
        assert row["inference_ms"] > 0 and any(row["residual"])
        assert np.all(np.abs(row["residual"]) <= [.1, .3])


def test_invalid_model_refused_before_loading(tmp_path):
    invalid = tmp_path / "model.zip"
    invalid.write_bytes(b"invalid")
    with pytest.raises(ValueError, match="changed"):
        sim.load_model(invalid, 42, sim.checkpoint(42)[1])


@pytest.mark.parametrize("controller", sim.CONTROLLERS)
def test_real_controller_calls_and_telemetry(controller, monkeypatch):
    versions = {"V3": sim.target_occlusion.Controller, "V4": sim.occlusion_safety_v4.Guarded,
                "V5": sim.occlusion_safety_v5.Reserve}
    with closing(sim.Simulation(scene("Empty world"), controller)) as run:
        control = run.env.control
        assert type(control) is versions[controller.split()[1]]
        calls = []
        original = sim.target_occlusion.v3.decide

        def observe_decision(obs, candidate, base, tracker, shield):
            calls.append((obs.copy(), candidate.copy(), base.copy()))
            return original(obs, candidate, base, tracker, shield)

        monkeypatch.setattr(sim.target_occlusion.v3, "decide", observe_decision)
        run.paused = False
        row = run.step((.4, 0))
        obs, proposal, base = calls[0]
        assert obs.shape == (48,)
        encoded = sim.target_occlusion.obstacle_aware_controller(obs[:42], control.shield.controller)
        np.testing.assert_allclose(base, sim.decode_action(encoded).ravel())
        np.testing.assert_allclose(base, row["classical"])
        np.testing.assert_allclose(proposal, row["proposed"])
        if controller.startswith("Classical"):
            assert run.model is control.policy is None
            assert row["residual"] == [0., 0.] and row["inference_ms"] == 0
            np.testing.assert_array_equal(base, proposal)
        else:
            action = run.model.predict(np.r_[obs, encoded], deterministic=True)[0]
            np.testing.assert_array_equal(action, row["raw_residual"])
            np.testing.assert_allclose(np.clip(base + action * [.1, .3], [0, -1.5], [.6, 1.5]), proposal)
        np.testing.assert_allclose(row["executed"], run.env.task._command)
        assert row["distance"] == pytest.approx(np.linalg.norm(
            np.subtract(row["follower"][:2], row["target"][:2])))
        assert row["mae"] == row["error"] == abs(row["distance"] - 1)


def test_recovery_censoring_and_reacquisition():
    with closing(sim.Simulation(scene("Target occlusion"))) as run:
        run.paused = False
        rows = [run.step(STOP) for _ in range(54)]
        assert [rows[i - 1]["state"] for i in (30, 31, 46, 52, 53)] == [
            "TARGET_LOST", "PREDICTION", "SEARCHING", "REACQUIRED", "TRACKING"]
        assert all(not r["visible"] and r["estimate"] is not None for r in rows[29:49])
        assert all(r["inference_ms"] == 0 and r["residual"] == [0., 0.] for r in rows[30:52])
        assert rows[52]["inference_ms"] > 0


def test_extends_horizon_and_counts_running_metrics():
    with closing(sim.Simulation(scene("Empty world"), "Classical V5")) as run:
        run.paused = False
        rows = [run.step(STOP) for _ in range(160)]
        assert rows[-1]["step"] == 160 and not run.done and sim.dynamic.N == 150
        assert rows[-1]["mae"] == pytest.approx(np.mean([r["error"] for r in rows]))
        assert rows[-1]["following_pct"] == 100 * sum(r["error"] <= .2 for r in rows) / 160
        assert rows[-1]["interventions"] == sum(r["intervention"] for r in rows)


def advance(session):
    session.due = perf_counter()
    assert session.tick()
    return session.sim.row


def test_pause_reset_focus_and_model_change():
    with closing(Session()) as lab:
        assert lab.sim.seed == 51000101 and lab.sim.controller == "Hybrid V5"
        lab.toggle()
        lab.keys.press("w")
        assert advance(lab)["target_command"][0] > 0
        app.dispatch(pg.event.Event(pg.WINDOWFOCUSLOST), lab, None)
        assert not lab.tick() and lab.keys.command() == STOP
        lab.toggle()
        assert advance(lab)["target_command"] == [0., 0.]
        lab.reset()
        assert lab.sim.env.tick == 0 and lab.status == "Ready"
        assert not lab.sim.env.control.tracker.tracks
        lab.toggle()
        lab.due -= .36
        assert lab.tick() and lab.sim.row["missed"] >= 2
        lab.configure(seed=51000103)
        assert lab.sim.seed == 51000103 and lab.sim.paused and lab.sim.row["step"] == 0


def test_collision_freezes_and_exports(tmp_path):
    with closing(Session("Single static obstacle", folder=tmp_path)) as lab:
        lab.recording = True
        lab.toggle()
        lab.keys.press("up")
        while lab.status == "Running" and lab.sim.env.tick < 65:
            row = advance(lab)
        assert row["events"]["target_collision"] and row["collisions"] == 1
        assert row["target_contacts"] and not row["follower_contacts"]
        assert lab.status == "Ended" and not lab.tick()
        assert lab.sim.step(STOP) is row
        summary = json.loads(next(tmp_path.glob("*/summary.json")).read_text())
        assert summary["reason"] == "collision" and summary["collisions"] == 1


def test_interrupted_export_cannot_be_replayed(tmp_path, monkeypatch):
    def fail_write(row):
        raise OSError("disk full")

    with closing(Session(folder=tmp_path)) as lab:
        lab.recording = True
        lab.toggle()
        folder = lab.writer.folder
        monkeypatch.setattr(lab.writer, "write", fail_write)
        advance(lab)
        assert lab.status == "Paused" and lab.writer is None and not lab.recording
        assert not (folder / "summary.json").exists()
        with pytest.raises(FileNotFoundError):
            Replay(folder)


def test_record_replay_and_comparison(tmp_path):
    with closing(Session("Moving obstacles", folder=tmp_path)) as lab:
        lab.recording = True
        lab.toggle()
        lab.keys.press("w")
        rows = [advance(lab) for _ in range(5)]
        lab.keys.press("a")
        rows.extend(advance(lab) for _ in range(9))
        folder = lab.writer.folder
        lab.reset()
        replay = Replay(folder)
        cfg = json.loads((folder / "session.json").read_text())
        assert cfg["model"]["sha256"] == lab.sim.model_info["sha256"]
        lab.configure(layout=replay.layout, replay=replay)
        for controller in ("Hybrid V5", "Classical V5"):
            lab.configure(controller=controller)
            lab.toggle()
            for expected in rows:
                row = advance(lab)
                np.testing.assert_allclose(row["target"], expected["target"], atol=1e-7)
                if controller == "Hybrid V5":
                    np.testing.assert_allclose(row["follower"], expected["follower"], atol=1e-7)
                else:
                    assert row["raw_residual"] == [0., 0.]
            assert lab.status == "Ended" and lab.sim.row["termination"] == "Replay complete"
    assert len(list(tmp_path.glob("*/summary.json"))) == 3
    (folder / "ticks.jsonl").write_text("{}\n")
    with pytest.raises(ValueError):
        Replay(folder)


def test_dashboard_mouse_mapping_and_keyboard(monkeypatch):
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    pg.display.init()
    pg.font.init()
    try:
        with closing(Session()) as lab:
            surface = pg.display.set_mode((1100, 680))
            dashboard = app.Dashboard()
            dashboard.draw(surface, lab.view())
            assert dashboard.world(dashboard.arena.center) == pytest.approx((5, 5), abs=.02)
            for rect, name, value in dashboard.buttons:
                assert dashboard.hit(rect.center) == (name, value)
            for key in (pg.K_p, pg.K_UP, pg.K_RIGHT):
                app.dispatch(pg.event.Event(pg.KEYDOWN, key=key), lab, dashboard)
            row = advance(lab)
            assert row["target_command"][0] > 0 and row["target_command"][1] < 0
            dashboard.draw(surface, lab.view())
    finally:
        pg.quit()


def test_live_adapter_matches_original_lesson18_loop(tmp_path):
    from src.environments.multiseed_evaluation import Search

    layout = scene("Target occlusion")
    commands = [[.4, 0.]] * 17 + [[.4, 1.15]] * 7 + [[.4, 0.]] * 5 + [[0., 0.]] * 31
    with closing(sim.Simulation(layout)) as live:
        model = live.model
        world_path = tmp_path / "reference.yaml"
        world_path.write_text(live.yaml, encoding="utf-8")
        live.paused = False
        rows = [live.step(cmd) for cmd in commands]

    # A second IR-SIM instance uses the historical scheduled simulator,
    # original Search adapter and a direct frozen actor callback.
    scheduled = dict(layout, commands=commands)
    with closing(sim.dynamic.ScheduledV3(world_path, scheduled)) as child:
        reference = Search(sim._V4Task(child, sim.training.h.COMMON), scheduled,
                           lambda obs: model.predict(obs, deterministic=True)[0], "search")
        reference.version = "V5"
        reference.reset()
        for row in rows:
            info, decision, done = reference.step()
            assert not done
            np.testing.assert_allclose(row["target"], info["target_state"], atol=1e-7)
            np.testing.assert_allclose(row["follower"], info["follower_state"], atol=1e-7)
            np.testing.assert_allclose(row["executed"], reference.task._command, atol=1e-7)
            assert row["mode"] == decision["mode"]
            assert row["state"] == decision["observed_state"]
            assert row["intervention"] == decision["intervention"]


def test_editor_session_and_geometric_occlusion():
    with closing(Session()) as lab:
        lab.edit()
        lab.editor.press((3., 5.))
        lab.editor.release((3., 5.))
        lab.edit()
        assert lab.sim.layout["scenario"] == CUSTOM
        assert not lab.sim.row["visible"] and lab.sim.row["estimate"] is None
        assert lab.measured_trail[0] is None
        assert np.all(lab.sim.env.control.obs[36:40] == 0)
        lab.toggle()
        row = advance(lab)
        assert row["inference_ms"] == 0 and row["recovery"]
        lab.edit()
        assert lab.status == "Running" and lab.editor is None
