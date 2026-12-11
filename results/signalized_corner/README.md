# Replay the signalized corner

C approaches the corner building with a headlight message for A and B. We ask how long both paths work as the cars go straight or B turns, and what happens when a bus crosses the path to B. For the turn and bus runs, we match the car poses so we can attribute a change in the link to the bus. The cars and bus use the same traveled lanes and signal timing in the seeded study and figure replays. The figures include an added, unused northbound lane. [How the road inputs match](../../data/figure_replays/README.md)

## Follow both optical paths

We compare 1,024 and 4,096 tiles in active and passive operation at the same moving poses and the same tile pitch. The reconstructed optical budget uses measured headlamp beam shapes, 0.275 W/sr RMS of modeled modulation per headlamp, and a guarded capacity-proxy target of 2 Mb/s per receiver at 5 MHz. The modeled panel center is 0.45 m above the road. The active gain cap is ten and the reference model uses independent tile noise of 0.1 µW RMS per tile. We count a joint pass only while the building blocks both direct paths.

| Case | Runs with a joint window using 4,096 active tiles | Passing samples on paths supported by both apertures |
| --- | ---: | ---: |
| Straight | 32/32 | 239/265 |
| B turns left | 32/32 | 234/259 |
| B turns with a bus | 10/32 | 24/37 |

The 1,024-tile active panel and both passive panels give zero joint passes in the same comparison. In 195 matched samples, the bus fully blocks B while A’s branch remains viable on its own. Across passing poses, C is 14.4–18.1 m from the panel. A and B are 10.0–14.6 m and 6.4–7.9 m from the panel, respectively. Joint selection of counts and gains cuts the modeled cost by 2.31% compared with fixed maximum gain across 497 feasible poses. The noise, launch, and placement sweeps describe the limits of the simulated window. [Optical counts](optical_summary.csv) · [Bus control](paired_bus.csv) · [Exact allocation](allocation_choices.csv)

## Compare a wider panel

On the same drives, we compared 4,096 and 8,192 tiles at the same mounting height. The wider panel gave both receivers slightly longer windows when both paths were available. It restored no joint pass at the 195 matched moments when the bus blocked the original path to B. [Wider-panel results and replay](wider_panel/README.md)

## Compare how we estimate the links

On the same three traffic cases, a separate normalized packet replay asks whether a fitted correction helps the same exact allocator. The 32 held-out seed groups provide 848 matched eligible messages per method. The table gives the expected share of messages that both cars receive by the deadline at the settings selected before testing.

| Road scene | Age-weighted pilot rule | Pilot-aided ridge | Gain in percentage points |
| --- | ---: | ---: | ---: |
| Straight travel | 99.58% | Above 99.99% | 0.42 |
| B turns left | 97.24% | 99.19% | 1.96 |
| B turns left with a bus | 5.53% | 7.40% | 1.87 |
| All three cases | 67.64% | 69.05% | 1.41 |

The gains use the unrounded estimates. The turning scene shows the largest gain at these settings. The straight path already has a high expected delivery rate with the pilot rule. In the bus case, both cars can receive a message only while both light paths are available. The mean modeled tile-and-gain cost across all three cases rises from 0.1475 to 0.1642 with the correction. When we select settings under the pilot rule’s average-cost allowance on the validation drives, ridge still gains 1.03 percentage points overall on the held-out drives, with mean costs of 0.1475 for the pilot rule and 0.1486 for ridge. [Packet results by road scene](packet_summary.csv) · [Average-cost comparison](cost_matched_summary.csv)

## What we learned

The larger active panel gives both cars time to receive light around the building in the tested straight and turning drives. Those windows depend on both outgoing paths being available. In the matched bus replay, A can still receive enough light while B is blocked. The packet comparison then shows why we look at delivery and cost together. We test that trade-off under a change in receiver noise by repeating B’s turn in daylight. [Next, test the turn in daylight](../daylight_turn/README.md)

Run `python reproduce.py compact-signalized --output runs/corner_01` from the repository root. The [input guide](../../data/signalized_corner/README.md) gives the settings and splits.

| Files | What they tell you |
| --- | --- |
| [optical_summary.csv](optical_summary.csv) and [paired_bus.csv](paired_bus.csv) | Passing samples and drive counts, and the matched effect of adding the bus. |
| [optical_sensitivity.csv](optical_sensitivity.csv), [noise_limits.csv](noise_limits.csv), and [mount_summary.csv](mount_summary.csv) | What changes with launch, receiver noise, tile noise, tile-noise correlation, and mounting height or angle. |
| [allocation_choices.csv](allocation_choices.csv) | Tile counts, gains and modeled cost for exact selection and the fixed-gain benchmark at the same feasible poses. |
| [packet_summary.csv](packet_summary.csv), [paired_ridge_advantage.csv](paired_ridge_advantage.csv), and [calibration_error.csv](calibration_error.csv) | Expected and sampled delivery, cost, paired differences and link-estimation error. |
| [cost_matched_summary.csv](cost_matched_summary.csv) and [cost_matched_intervals.csv](cost_matched_intervals.csv) | The same packet comparison with operating points chosen under matched average-cost allowances on validation data. |
| [raw_records.zip](raw_records.zip) and [verification.json](verification.json) | Per-pose optics, per-message delivery, validation grids, command counters and the reconstructed checks. |
