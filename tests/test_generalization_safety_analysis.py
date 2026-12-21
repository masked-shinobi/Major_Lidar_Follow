"""Independent geometry fixtures for the diagnostic notebook. No policy execution."""
from pathlib import Path

import nbformat
import numpy as np
import pytest


@pytest.fixture(scope="module")
def diagnostics():
    path = Path(__file__).resolve().parents[1] / "notebooks/05_robot_simulation/14_generalization_safety_analysis.ipynb"
    doc = nbformat.read(path, 4)
    nbformat.validate(doc)
    ns = {}
    for j, cell in enumerate(doc.cells):
        if cell.cell_type == "code":
            code = compile(cell.source, str(j), "exec")
            if j in (1, 4):
                exec(code, ns)
    return ns


def test_approaching_target_stationary_follower(diagnostics):
    obs = np.ones(48, dtype=np.float32)
    obs[17] = .22 / 6
    pre = dict(follower_state=np.array([2.,2.,0.]), target_state=np.array([2.47,2.,np.pi]))
    command = [0.,1.]
    assert diagnostics["rejection"](obs, command, diagnostics["cfg"]) == ""
    p = diagnostics["project"](obs, pre, command, .25)
    assert p["bypassed"] and p["guard_margin"] < 0
    assert p["static_min"] == pytest.approx(.02)
    assert p["moving_next"] == pytest.approx(-.005)
    assert p["moving_min"] < p["moving_next"]


def test_body_axes_footprint_and_clipping(diagnostics):
    obs = np.ones(48)
    obs[42:46] = [.68,.18,.28,.78]
    info = dict(follower_state=np.array([2.,3.,np.pi/2]),
                boundary_clearances=np.array([6.8,1.8,2.8,7.8]))
    assert max(diagnostics["ray_check"](obs,info)) < 1e-10
    assert diagnostics["wall"](np.array([.19,7.]),.2) == pytest.approx(-.01)
    obs[42:46] = 1
    info.update(follower_state=np.array([1.,1.,np.pi/4]),
                boundary_clearances=np.sqrt(2)*np.array([8.8,.8,.8,.8]))
    obs[43:46] = info["boundary_clearances"][1:]/10
    assert max(diagnostics["ray_check"](obs,info)) < 1e-10


def test_translate_before_turn(diagnostics):
    p = diagnostics["path_xy"]([.5,1.])
    np.testing.assert_allclose(p[0], [.05,0])
    np.testing.assert_allclose(p[1]-p[0], .05*np.array([np.cos(.1),np.sin(.1)]))


def test_partner_classification(diagnostics):
    row = dict.fromkeys(diagnostics["h"].FLAGS,False)
    row.update(reason="collision",collision=True,target_collision=True,robot_to_robot_collision=True)
    assert diagnostics["classify"](row)=="target contact"
    row.update(robot_to_robot_collision=False,follower_obstacle_collision=True,boundary_violation=True)
    assert diagnostics["classify"](row)=="follower-static + boundary"


def test_missing_beams_do_not_prove_target_absent(diagnostics):
    pre = dict(relative_position=np.array([.5,0]), distance=.5, lidar_ranges=np.full(36,6.))
    result = diagnostics["beam_check"](pre,.25)
    assert result["target_beams"] > 0 and result["matching_beams"] == 0
