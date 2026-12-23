"""Consolidate core claims with provenance while preserving suite boundaries."""
import pandas as pd

from store import PROJECT, ROOT


def final_evidence(out, effects, episodes):
    matrix = pd.read_csv(ROOT / "evidence_matrix.csv")
    matrix = matrix[matrix["experiment"] != "Lesson 20B core"]
    records, lines = [], ["# Lesson 20B independent benchmark", "",
                          f"{len(episodes)} matched scenario–configuration–simulator episodes.", "",
                          "## Confirmatory tracking", ""]
    for row in effects[effects["confirmatory"]].itertuples():
        finding = "exceeds" if row.exceeds_adjusted_threshold else "does not establish an effect above"
        lines.append(f"- **{row.simulator}**. {row.estimate:+.2f} pp over matched Classical V4 "
                     f"(95% paired interval {row.ci95_low:+.2f} to {row.ci95_high:+.2f} pp). "
                     f"The adjusted lower bound is {row.ci97_5_low:+.2f} pp and {finding} the +2 pp threshold.")
        records.append(dict(claim="Mean Hybrid V4 tracking effect vs Classical V4", experiment="Lesson 20B " + row.simulator,
                            artifact=(out / "paired_effects.csv").relative_to(PROJECT).as_posix(),
                            numerical_result=f"{row.estimate:+.2f} pp over {row.n} matched scenarios",
                            uncertainty=f"95% [{row.ci95_low:.2f}, {row.ci95_high:.2f}] pp; "
                                        f"97.5% [{row.ci97_5_low:.2f}, {row.ci97_5_high:.2f}] pp",
                            limitation="Conditional on admitted routes, simulator and frozen training seeds"))
    lines += ["", "## Safety, transfer and interpretation", "",
              "Safety is reported in safety_intervals.csv and paired_safety.csv. Raw failure evidence, "
              "including target-owned contacts, remains in failures.json and the linked episode records.",
              "", "Transfer comparisons are descriptive. The benchmark has no equivalence hypothesis. "
              "Target-feasibility screening can select routes with simpler turns or more clearance. "
              "The historical visible-restart and moving-obstacle limitations of Hybrid V4 remain part of the evidence."]
    bounds = pd.read_csv(out / "safety_intervals.csv")
    for row in bounds[bounds["endpoint"] == "safe"].itertuples():
        records.append(dict(claim=f"{row.configuration} safe completions", experiment="Lesson 20B " + row.simulator,
                            artifact=(out / "safety_intervals.csv").relative_to(PROJECT).as_posix(),
                            numerical_result=f"{row.events}/{row.n}",
                            uncertainty=f"95% Wilson [{row.ci95_low:.3f}, {row.ci95_high:.3f}]",
                            limitation="Finite simulation sample; positive collision risk remains compatible"))
    pd.concat([matrix, pd.DataFrame(records)], ignore_index=True).to_csv(out / "evidence_matrix.csv", index=False)
    (out / "RESULTS.md").write_text("\n".join(lines) + "\n")
