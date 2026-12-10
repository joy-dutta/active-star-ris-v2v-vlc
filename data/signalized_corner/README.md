# Record signalized junction inputs

A and B approach in adjacent lanes on the north road. C approaches from the west. The curbside panel, building and vehicle paths match the [figure replays](../figure_replays/README.md). The archive below supplies the original study road, with one northbound lane. We use that network and signal program across the seeded motion and daylight runs to study the effects of a turn, a bus and changing light.

| File | What it records |
| --- | --- |
| [study_setup.json](study_setup.json) | Seed ranges, approach positions and speeds, the scoring interval, and the modeled sun direction and noise settings. Seed ranges include both endpoints. |
| [replay_inputs.zip](replay_inputs.zip) | All 440 SUMO trajectories with their route and configuration files. Each group includes a network, signals, a traffic manifest and an index of the runs. |

In the archive, `motion/` contains 240 straight, turning and bus trajectories. We use 32 seed groups for training, 16 for validation and 32 for testing, with three drives per group. The turn and bus cases share the A, B and C trajectories in the scored interval. `daylight/` contains 48 training, 24 validation and 64 test turns. `confirmation/` contains 64 further test turns. Each daylight drive is replayed in Python under paired direct and diffuse light, with two additional sunlight strengths for sensitivity. SUMO supplies movement and headings. The optical model supplies the simulated sunlight response.

The approach speeds are 2.25–2.75 m/s. We score 0.1 s samples from 4.5 s up to 12.0 s, with the north approach green and the west approach red. The output trajectories extend ahead of or beyond that scoring window as the vehicles complete their routes. In the files, `tx` means C, `r` means A and `t` means B.

To replay a saved trajectory’s traffic settings, extract the archive and run `sumo -c motion/traffic/7301/turning/corner.sumocfg` from the extracted directory. The [two public commands](../../docs/reproduction.md#run-the-signalized-corner) generate the traffic afresh and run the complete optical and packet experiments.
