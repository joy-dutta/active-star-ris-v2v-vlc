# Replay the signalized corner figures

The opening illustration and the three technical panels depict the same compact junction. The north–south road has two lanes in each direction, and the east–west road has one lane in each direction. A and B approach in adjacent southbound lanes, and C approaches eastbound from the west. At the plotted instant, 6.4 s, the north approach is green and the west approach is red. The panel sits beside the corner building at a modeled center height of 0.45 m. [Technical figure](../../figures/sumo_optical_paths.png)

Run these commands from this folder with SUMO 1.28.0 on your PATH.

```sh
sumo -c straight.sumocfg
sumo -c turning.sumocfg
sumo -c bus.sumocfg
```

Each run writes its vehicle trajectory to a `.fcd.xml` file and its saved state at 6.4 s to a `.state.xml` file. In the trajectories, `tx` is C, `r` is A, and `t` is B. The turning and bus scenes have the same car positions and headings at the saved instant.

The link check uses a modeled 4,096-tile active surface and a 2 Mb/s target per receiver at 5 MHz. The reconstructed headlamp intensity is 0.275 W/sr RMS per lamp. Both links meet the modeled target in the straight and turning snapshots. When the bus crosses the transmitted path, A meets its target through reflection and B is blocked.

The figure replays add an empty northbound lane to the original junction used in the seeded motion and daylight studies. The illustrated cars and bus follow the same lane centerlines and signal timing for their routes. All three figure replays matched their original vehicle trajectories and optical distances. [Seeded study inputs](../signalized_corner/README.md)

| File | What it records |
| --- | --- |
| [corner.net.xml](corner.net.xml) and [signals.add.xml](signals.add.xml) | SUMO lane and junction geometry and the shared traffic signal program. |
| [straight.sumocfg](straight.sumocfg), [turning.sumocfg](turning.sumocfg), and [bus.sumocfg](bus.sumocfg) | Replay settings and output paths. |
| [straight.rou.xml](straight.rou.xml), [turning.rou.xml](turning.rou.xml), and [bus.rou.xml](bus.rou.xml) | Vehicle properties, departure positions, and lane routes for each scene. |
| [snapshot_checks.json](snapshot_checks.json) | Panel and building geometry, optical assumptions, vehicle poses, distances, and branch checks for the three plotted snapshots. |
| [optical_checks.csv](optical_checks.csv) | Modeled path availability and joint feasibility at successive replay steps. |
