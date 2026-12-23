"""Replay the dedicated smoke detector streams through the frozen policies."""
import math
from benchmark import Policy, RefinementPolicy, experiment_identity, schedule, setup
from metrics import episode_metrics, trace
from store import ROOT, completed, digest, write


def main():
    version = experiment_identity()
    setup()
    outcomes = []
    for engine in ("ir", "gazebo"):
        for folder, case, identity in schedule("smoke", engine, version):
            receipt = completed(folder, identity)
            if receipt is None:
                raise ValueError(f"Missing smoke receipt {folder}")
            rows = trace(folder)
            metrics, _ = episode_metrics(folder, receipt, rows)
            mode = identity["controller"]
            cls = RefinementPolicy if mode == "hybrid_selective_21" else Policy
            policy = cls(mode, identity["actor_seed"])
            if getattr(policy, "digest", None) != identity["checkpoint_sha256"]:
                raise ValueError(f"Wrong actor {folder}")
            maximum = 0.
            for row in rows:
                _, _, control = policy.step(row["frame"], row["visible"])
                for key in ("v", "w", "residual_v", "residual_w"):
                    difference = abs(control[key] - row[key])
                    if not math.isfinite(difference) or difference > 1e-6:
                        raise ValueError(f"Replay mismatch {folder} step {row['step']} {key}")
                    maximum = max(maximum, float(difference))
                for key in ("mode", "intervention", "unresolved", "recovery"):
                    if control[key] != row[key]:
                        raise ValueError(f"Decision mismatch {folder} step {row['step']} {key}")
            outcomes.append(dict(simulator=engine, case=case["id"], configuration=identity["configuration"],
                                 safe=metrics["safe"], ticks=len(rows), max_abs_difference=maximum,
                                 receipt_sha256=digest(folder / "result.json")))
            print(outcomes[-1], flush=True)
    write(ROOT / "artifacts/smoke/replay.json", dict(version=version, outcomes=outcomes))


if __name__ == "__main__":
    main()
