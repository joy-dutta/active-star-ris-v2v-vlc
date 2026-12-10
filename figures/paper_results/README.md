# Plots from the paper

This folder contains the traffic snapshots and the two results plots used in the paper. Use the vector PDFs for typesetting and the 600 dpi PNGs for sharing the results plots.

| Figure | What it shows | Files |
| --- | --- | --- |
| Fig. 4. Traffic cases at the blind corner | Straight travel, B beginning a left turn, and the same turn with a bus blocking the path to B. The two turning snapshots use the same car positions and headings. | [Paper PDF](sumo_optical_paths_paper.pdf) · [SUMO replay inputs](../../data/figure_replays/README.md) |
| Sizing and joint allocation | The sizing rule agrees with direct search. Joint allocation saves modeled cost over fixed maximum gain at the same feasible poses. | [PDF](sizing_and_allocation.pdf) · [PNG](sizing_and_allocation.png) |
| Moving optical feasibility | The larger active panel makes both paths usable during straight travel, a turn, and some bus drives. Panel (b) counts only samples with geometrically supported paths for both apertures. | [PDF](moving_joint_feasibility.pdf) · [PNG](moving_joint_feasibility.png) |

## Regenerate the plots

From the repository root, use the Python environment from [the reproduction guide](../../docs/reproduction.md).

```sh
python -m pip install matplotlib==3.11.2
python figures/paper_results/generate_figures.py --results-dir results --output-dir runs/paper_figures
```

The script reads [the closed-form counts](../../results/analytical_design/closed_form_counts.csv), [the allocation choices](../../results/signalized_corner/allocation_choices.csv), and [the optical summary](../../results/signalized_corner/optical_summary.csv). It recomputes the plotted percentages and writes four files under `runs/paper_figures`.

This step redraws the plots from saved data. To repeat the experiments that produced these tables, follow the `sizing` and `compact-signalized` commands in [the reproduction guide](../../docs/reproduction.md).
