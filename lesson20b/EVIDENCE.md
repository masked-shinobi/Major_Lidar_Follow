# Historical evidence index

Use the [editable claim matrix](evidence_matrix.csv) for numerical results, uncertainty, artifact locations and limitations. Result suites have distinct layouts, controller contracts and purposes. The Lesson 20B core report adds its own rows only after a complete matched benchmark.

| Stage | Archived sources |
|---|---|
| Original classical controller | [Controller implementation](../src/agents/obstacle_aware_controller.py) and [fixed-world results](../docs/lesson18_consolidated_results.md) |
| Standalone SAC B and C | [B checkpoint ranking](../results/metrics/sac_v4_ablation_20261219_150558_06664e77/ranked.csv), [B gate](../results/metrics/sac_v4_ablation_20261219_150558_06664e77/selection.json) and [C gate](../results/metrics/sac_v4_combined_20261219_190555_e3ad56ec/acceptance.csv). Both experiments failed their gates. |
| Residual SAC architecture | [Frozen historical architecture](../docs/final_hybrid_architecture.md) and [fixed-world residual experiment](../results/metrics/hybrid_residual_20261219_201427_d44b5d48/experimental_report.txt) |
| Randomized generalization | [Randomized original-policy evaluation](../results/metrics/generalization_20261219_204827_d2ef3d5d/experimental_report.txt) and [materialized scenarios](../results/metrics/generalization_20261219_204827_d2ef3d5d/scenario_manifest.json) |
| Predictive safety | [Static filter study](../results/metrics/predictive_safety_filter_20261219_211456_d2f3e20a), [dynamic gates](../results/metrics/dynamic_predictive_safety_filter_20261219_220357_23e7b917/acceptance.json) and [visible-restart audit](../docs/lesson16c_safety_audit.md) |
| Occlusion recovery | [Lesson 16 results](../results/metrics/target_occlusion_20261220_154057_fd6bf4a8/experimental_report.txt) and [observer implementation](../src/environments/target_occlusion.py) |
| Independent training and Lesson 18 validation | [Training protocol](../docs/multiseed_experimental_protocol.md), [production checkpoints and logs](../models/lesson18/production_79a4f98456), [600-episode evaluation and paired estimates](../results/metrics/target_occlusion_multiseed_49e900b49b3d) and [consolidated results](../docs/lesson18_consolidated_results.md). Seed 42 is historical. |
| Cross-simulator integration | [Lesson 19D workspace source](../lesson19d/follow_sim) and [Lesson 19E archived trials](../lesson19e/runs) |
| Evaluation correction | [Lesson 19F discrepancy audit](../lesson19f/REPORT.md), [scoped contact bridge](../lesson19f/contact_routes.py), [independent swept geometry](../lesson19f/geometry.py) and [240 corrected episode records](../lesson19f/runs/full) |
| Rejected changes | [Lesson 20A development and replay](../lesson20a/REPORT.md), [Lesson 20A.1 description](../lesson20a1/REPORT.md) and [completed binding gates](../lesson20a1/gate-results.json). Historical narrative portions describing pending work are superseded by the completed records and gates. |
| Final independent test | [Lesson 20B preregistration](PROTOCOL.md), [architecture and runtime freeze](freeze.json), [candidate registration](registration.json), [nominal shortlist](nominal-shortlist.json), [independence inventory](independence.json) and [verification status](REPORT.md) |

The earlier visible-restart collision and the moving-disk collision at tick 114 remain known limitations of Original Hybrid V4. Selective Safety cleared the historical replay cases, with unfavorable tracking effects in development. This evidence supports setting-specific claims and provides no basis for a state-of-the-art, novelty or deployment-safety claim.

## Historical failure illustration

[Matched trajectories and signed clearance](publication/historical_contact.pdf) show the earliest Hybrid V4 Gazebo contact by tick in Lesson 19F, with scenario ID as tie-breaker and the matching IR-SIM trace. Gazebo contacted a moving disk at tick 114. The IR-SIM episode completed safely with poor tracking. The figure documents a known failure mode and cannot estimate its frequency. [Selection and trace digests](publication/historical_contact.json) accompany the figure. Regenerate it with `bash lesson20b/check.sh history`. The independent benchmark uses its own preregistered trajectory selection rules.
