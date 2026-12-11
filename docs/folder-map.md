# Find the study files

Each folder has a README that explains what it contains and where it fits. The short subjects below match the descriptions in the repository history.

| Folder | GitHub commit subject | Where it fits |
| --- | --- | --- |
| [data](../data/README.md) | Widen figure replay junction | Indexes the network, routes and trace inputs. |
| [data/figure_replays](../data/figure_replays/README.md) | Widen figure replay junction | Checks the three snapshots in the technical figure. |
| [data/signalized_corner](../data/signalized_corner/README.md) | Widen figure replay junction | Stores the original study network, seed groups and daylight settings. |
| [docs](README.md) | Show training and control | Maps the workflow to the equations, experiments and outputs. |
| [experiments](../experiments/README.md) | Add signed optical alerts | Documents communication, tested directions and replay code. |
| [experiments/optical_direction_check](../experiments/optical_direction_check/README.md) | Add optical direction replay | Replays the junction with each car sending in turn. |
| [results/signed_optical_alerts](../results/signed_optical_alerts/README.md) | Add signed optical alerts | Records the framed alerts and RF feedback comparisons. |
| [results/optical_direction_check](../results/optical_direction_check/README.md) | Add optical direction replay | Records the feasible directions and matched poses. |
| [results/optical_replies](../results/optical_replies/README.md) | Move optical reply study | Shows whether A can reply after the panel switches and whether moving the panel helps B reach C. |
| [figures](../figures/README.md) | Show training and control | Shows the junction, light paths and panel configuration workflow. |
| [figures/paper_results](../figures/paper_results/README.md) | Add reproducible paper figures | Connects the sizing and moving optical figures to their source tables. |
| [results](../results/README.md) | Guide readers to results | Connects the studies to the paper’s questions and evidence. |
| [results/analytical_design](../results/analytical_design/README.md) | Explain the study findings | Checks the sizing rule and exact allocation. |
| [results/headlamp_checks](../results/headlamp_checks/README.md) | Explain the study findings | Checks the beam model on held-out measurements. |
| [results/signalized_corner](../results/signalized_corner/README.md) | Explain gains across scenarios | Covers the three traffic cases and their link and packet comparisons. |
| [results/daylight_turn](../results/daylight_turn/README.md) | Explain gains across scenarios | Covers paired lighting, the pilot ablation and the independent repeat. |
| [sumo_poc](../sumo_poc/README.md) | Use archived study networks | Implements the model and controller. |
| [sumo_poc/compact_signalized](../sumo_poc/compact_signalized/README.md) | Use archived study networks | Runs the signalized traffic and daylight scenarios. |
| [sumo_poc/reference_data](../sumo_poc/reference_data/README.md) | Replay the current studies | Credits and describes the measured headlamp input. |

Use [reproduce.py](../reproduce.py) to run or check an experiment. [verify_package.py](../verify_package.py) performs the data checks, [CHECKSUMS.sha256](../CHECKSUMS.sha256) records the released inputs and results, and [requirements.txt](../requirements.txt) pins the simulation dependencies. [Reuse terms](../LICENSE)
