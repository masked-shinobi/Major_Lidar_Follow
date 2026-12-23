from copy import deepcopy
import json

import numpy as np
import pytest

from benchmark import CONFIGS, checked_registration
from scenario_design import CATEGORIES, case_key
from metrics import motion, safety
from paired_stats import bootstrap, discordance, wilson
from store import completed, finish, prepare


def test_split_and_candidate_identity():
    registered = checked_registration()
    cases = [e["case"] for group in registered.values() for entries in group.values() for e in entries]
    assert len({c["seed"] for c in cases}) == len({case_key(c) for c in cases}) == len(cases)
    assert tuple(registered["core"]) == CATEGORIES
    assert all(sum(e["nominal_pass"] for e in entries) >= 5 for entries in registered["core"].values())
    case = deepcopy(registered["core"]["multiple"][1]["case"])
    original = case_key(case)
    case["layout"]["scenario"] = "irrelevant"
    case["layout"]["objects"].reverse()
    assert case_key(case) == original
    case["commands"][0][0] += .001
    assert case_key(case) != original
    assert 30 * len(CONFIGS) * 2 == 420
    assert [label for label, (_, seed) in CONFIGS.items() if seed is None] == ["C4", "C5"]


def test_bootstrap_keeps_category_weights_and_paired_baseline():
    category = ["a", "a", "b", "b", "b"]
    out = bootstrap([2, 2, 7, 7, 7], category, baseline=[10] * 5)
    assert out["estimate"] == pytest.approx(5)
    assert out["ci95_low"] == out["ci95_high"] == 5
    assert out["relative_pct"] == 50
    assert out["n"] == 5
    varied = bootstrap([1, 2, 3, 4, 5], category)
    assert varied == bootstrap([1, 2, 3, 4, 5], category)
    assert varied["ci97_5_low"] <= varied["ci95_low"]
    assert bootstrap([np.nan, 2], ["a", "b"])["n"] == 1


def test_safety_interval_and_paired_direction():
    lo, hi = wilson(0, 30)
    assert lo == 0 and 0 < hi < .15
    res = discordance(np.array([0, 0, 1, 1]), np.array([1, 1, 0, 1]))
    assert res["gazebo_only"] == 2 and res["ir_only"] == 1


def test_contacts_deduplicate_and_keep_both_channels():
    pair = ["follower::base_link::body", "target::base_link::body"]
    samples = [dict(step=1, contacts=[["follower", 0.1, [pair]], ["target", 0.1, [pair[::-1]]]],
                    gaps={"follower/target": -.001, "target/object0": -.002})]
    summary, native, swept = safety(samples)
    assert summary["native_contact_events"] == 1 and len(native) == 2
    assert summary["geometric_contact_events"] == len(swept) == 2
    assert summary["native_follower_target"] and summary["geometric_target_obstacle"]
    assert not summary["native_target_obstacle"]


def test_retains_terminal_contact_and_refuses_tampered_trace(tmp_path):
    folder = tmp_path / "trial"
    identity = dict(case="xyz", version="v")
    assert prepare(folder, identity) is None
    path = folder / "trace.jsonl"
    path.write_text("{}\n")
    finish(folder, identity, dict(reason="native_contact"))
    assert prepare(folder, identity)["reason"] == "native_contact"
    path.write_text("altered")
    with pytest.raises(ValueError, match="checksum"):
        completed(folder, identity)


def test_error_attempt_is_preserved_and_resumed(tmp_path):
    folder = tmp_path / "trial"
    identity = dict(case="xyz")
    prepare(folder, identity)
    finish(folder, identity, dict(reason="error", reason_detail="transport failed"))
    assert prepare(folder, identity) is None
    prior, = tmp_path.glob("interrupted-*")
    assert json.loads((prior / "result.json").read_text())["reason_detail"] == "transport failed"
    assert (folder / "identity.json").is_file()


def test_motion_uses_prior_heading_and_wraps():
    v, w = motion({"t": [0, 0, np.pi-.01]}, {"t": [-.1, 0, -np.pi+.01]}, "target")
    assert v == pytest.approx(np.cos(.01))
    assert w == pytest.approx(.2)


def test_factorial_uses_scenarios_instead_of_actor_rows():
    import pandas as pd
    from analysis import TRANSFER, factorial

    rows = []
    for simulator in ("ir", "gazebo"):
        for trial in range(6):
            for label in CONFIGS:
                effect = {"H4-101": 4, "H4-102": 6, "H4-103": 8}.get(label, 0)
                score = 20 + effect * (2 if simulator == "gazebo" else 1)
                rows.append(dict({k: 0 for k in TRANSFER}, simulator=simulator, configuration=label,
                                 case=f"s{trial}", category="empty" if trial < 3 else "single",
                                 safe=1, horizon_pct=score))
    effects, paired = factorial(pd.DataFrame(rows))
    primary = effects[effects["confirmatory"]].set_index("simulator")
    assert primary["n"].to_dict() == {"ir": 6, "gazebo": 6}
    assert primary["estimate"].to_dict() == {"ir": 6, "gazebo": 12}
    assert primary.loc["ir", "relative_pct"] == 30
    assert primary["exceeds_adjusted_threshold"].all()
    assert paired["matched"].eq(6).all()


def test_publication_figures_and_evidence(tmp_path, monkeypatch):
    import evidence
    import pandas as pd
    from analysis import TRANSFER, factorial
    from publication import benchmark_figures, historical_figures

    records, traces, times = [], {}, []
    for engine in ("ir", "gazebo"):
        for i, category in enumerate(CATEGORIES):
            case = f"synthetic-{i}"
            for label in CONFIGS:
                row = {key: 0 for key in TRANSFER}
                row.update(simulator=engine, case=case, category=category, configuration=label,
                           horizon_pct=20 + i + int(label.startswith("H4")) * 9, mae_m=.92,
                           safe=int(i != 0), loss_events=1, reacquired_events=int(i != 0),
                           stable_events=int(i > 1), steps=150 if i else 10,
                           reason="horizon" if i else "native_contact", artifact="synthetic")
                records.append(row)
                initial = dict(f=[2, 5, 0], t=[4, 5, 0], objects=[])
                traces[engine, case, label] = initial, [dict(f=[2.1, 5, 0], t=[4.02, 5, 0], distance_m=1.92)]
                times.append(dict(simulator=engine, configuration=label, controller_ms=1 + .1*i))
    data = pd.DataFrame(records)
    effects, pairs = factorial(data)
    benchmark_figures(tmp_path, data, effects, traces, pd.DataFrame(times))
    historical_figures(tmp_path)
    for ext in ("png", "svg", "pdf"):
        files = list(tmp_path.glob(f"*.{ext}"))
        assert len(files) == 14
        assert all(p.stat().st_size > 1000 for p in files)
    selections = json.loads((tmp_path / "trajectory_selection.json").read_text())
    assert sum(key.endswith("First terminal failure") for key in selections) == 2
    assert len(pairs)
    monkeypatch.setattr(evidence, "PROJECT", tmp_path.parent)
    pd.DataFrame([dict(endpoint="safe", configuration="C4", simulator="ir", events=5, n=6,
                       ci95_low=.4, ci95_high=.98)]).to_csv(tmp_path / "safety_intervals.csv", index=False)
    evidence.final_evidence(tmp_path, effects, data)
    matrix = pd.read_csv(tmp_path / "evidence_matrix.csv")
    assert set(matrix.loc[matrix["experiment"].str.startswith("Lesson 20B"), "experiment"]) == {
        "Lesson 20B ir", "Lesson 20B gazebo",
    }
    assert (tmp_path / "RESULTS.md").is_file()
