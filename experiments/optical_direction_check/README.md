# Replay each optical direction

We replay the 96 held-out SUMO drives from the [signalized junction study](../../results/signalized_corner/README.md). At each pose, cars A, B and C take turns sending. The same per-tile optical model checks whether a message can travel around the building to another car and whether that car could reply from the same pose in a separate turn.

## How the comparison works

The traffic and the panel placement stay fixed. When a different car sends, we recalculate the angles, obstacles, light reaching the panel and light reaching the receiver. Each link uses reflection when source and receiver are on the same side of the panel or transmission when they are on opposite sides.

For the reply check, each direction gets its own panel setting and can use all 4,096 tiles. A drive counts if both directions independently meet the guarded rate target at the same pose while the building blocks both direct paths. For the supplementary two-receiver check, the branches use separate groups of 2,048 tiles. The model allows illumination of either face, with the same gain, steering and noise assumptions.

The calculation uses the same 5 MHz bandwidth, 2 Mb/s per receiver and 6 dB guard as the forward junction study. The [run record](../../results/optical_direction_check/run.json) gives the modeled per-headlamp launch, panel location, steering, gain, tile noise and measured beam profiles. C sending to A and B serves as a control. The replay checks its drive and pose counts against the forward study before writing results.

## Run and verify

Set up the Python environment from the [reproduction guide](../../docs/reproduction.md#install-the-tools). From the repository root, extract the bundled traces and replay them. Use a new output folder for each run.

~~~sh
python -m zipfile -e data/signalized_corner/replay_inputs.zip runs/direction_check_inputs
python experiments/optical_direction_check/run_directions.py --output runs/direction_check_01
python experiments/optical_direction_check/verify_results.py runs/direction_check_01
~~~

The default input is the `motion` folder in the extracted traces. To supply a different trace folder, use `--traffic` with the folder that contains `traffic_index.csv`. To supply another checkout of the optical model, use `--release` with its root.

The independent verifier recounts each direction from the individual pose records. It can also check the [saved direction results](../../results/optical_direction_check/README.md) directly.

~~~sh
python experiments/optical_direction_check/verify_results.py results/optical_direction_check
~~~

| File | What it does |
| --- | --- |
| [run_directions.py](run_directions.py) | Replays each drive, assigns reflection and transmission from the geometry, and writes all direction records and summaries. |
| [verify_results.py](verify_results.py) | Recounts passes and checks the summaries independently from the saved pose records. |
