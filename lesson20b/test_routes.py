"""Exercise the independent audit without writing to any recorded trial."""
import pytest
from audit_routes import replay, verify_registration
from metrics import trace
from store import ROOT, load


@pytest.fixture
def smoke():
    folder = ROOT / "artifacts/smoke/admission"
    case, = load(folder / "admitted.json")["accepted"]
    return case, trace(folder / case["id"] / "run-1")


def test_smoke_replay(smoke):
    result = replay(*smoke)
    assert result["target_gap_m"] > .10 and result["target_travel_m"] > 0


@pytest.mark.parametrize("fault,pattern", [
    ("truncated", "incomplete"), ("reordered", "sequence"), ("native", "contact"),
    ("scan", "scan timing"), ("odom", "odometry"), ("target", "command mismatch"),
    ("observer", "command mismatch"), ("gap", "geometry mismatch"), ("nan", "nonfinite"),
])
def test_corruption(smoke, fault, pattern):
    case, rows = smoke
    sample = rows[101]
    if fault == "truncated":
        rows.pop()
    elif fault == "reordered":
        sample["step"] -= 1
    elif fault == "native":
        sample["t_contact"] = True
    elif fault == "scan":
        sample["scan_time"] += .02
    elif fault == "odom":
        sample["skew"] = .03
    elif fault == "target":
        sample["command_echo"]["target"][0] += .01
    elif fault == "observer":
        sample["command_echo"]["follower"][2] = .4
    elif fault == "gap":
        sample["gaps"]["target/boundary"] += .1
    else:
        sample["f"][1] = float("nan")
    with pytest.raises(ValueError, match=pattern):
        replay(case, rows)


@pytest.mark.parametrize("fault", ["seed", "parameters_sha256", "commands"])
def test_registration_collisions_and_drift(fault):
    plan = load(ROOT / "registration.json")
    history = load(ROOT / "independence.json")
    entry = plan["smoke"]["dynamic"][0]
    if fault == "seed":
        entry["case"]["seed"] = history["historical_seed_values"][0]
    elif fault == "parameters_sha256":
        entry[fault] = next(iter(history["historical_parameter_hashes"]))
    else:
        entry["case"]["commands"][4][0] += .1
    with pytest.raises(ValueError, match="duplicate|generator drift"):
        verify_registration({"smoke": plan["smoke"]})
