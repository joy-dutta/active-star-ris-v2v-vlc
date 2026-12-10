# Check the sizing rule

Given the geometry and target, the panel needs enough tiles and gain for each receiver. We check the sizing rule by trying the counts directly for one link. For two links sharing a small panel, we check the allocator by trying all allowed settings. We also compare exact allocation with fixed gain under the same shared budgets and targets.

## What we learned

The sizing rule gives the same minimum tile count as the direct search in all 504 settings. The allocator matches the independent check in all 120 small-panel cases. When both targets fit the shared budget, we can choose the combination of tile counts and gains with the lowest modeled cost among the allowed settings. To use that result on the road, we first need to know how much of C’s headlamp beam reaches the panel. [Next, check the headlamp beam](../headlamp_checks/README.md)

| File | What it records |
| --- | --- |
| [closed_form_counts.csv](closed_form_counts.csv) | Analytical and directly searched tile counts by distance, divergence, gain and target. |
| [shared_budget.csv](shared_budget.csv) | Counts, gains and modeled cost for exact, fixed-gain and passive settings at the same link targets. |
| [elementwise_check.csv](elementwise_check.csv) | A fixed-link cross-check of uniform and per-tile capacity estimates for feasible active settings. |
| [equation_checks.json](equation_checks.json) | Independent checks of the two hops, the uniform limit and the exact integer allocation. |

Run `python reproduce.py sizing --output runs/sizing_01`. [Equation map](../../docs/equations.md) · [Moving-vehicle check](../signalized_corner/README.md)
