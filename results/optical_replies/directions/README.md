# Find a path for an optical reply

At the signalized corner, we ask whether a car that can receive light through the roadside panel could also send a message back. We let C, A and B each send in a separate turn at the same vehicle poses. The forward control reproduces the joint pass counts in the [moving-vehicle study](../../signalized_corner/README.md).

## What we found

A and C can each reach the other at a common pose on all 32 drives in each road case. The table counts opportunities where the building blocks the direct path in both directions and each separate optical turn meets the guarded rate target.

| Road case | A and C can reach each other in separate turns | B and C can reach each other in separate turns |
| --- | ---: | ---: |
| Straight | 32/32 drives, 826 poses | 0/32 drives |
| Turn | 32/32 drives, 826 poses | 0/32 drives |
| Turn with a bus | 32/32 drives, 700 poses | 0/32 drives |

B can receive light from the panel in the forward study. When B becomes the sender, its headlamps need to illuminate the panel from a different angle. The panel is outside the supported range of the measured beam profile at the blocked B-to-C poses. The reply result thus identifies one available path at this junction and shows where a change in alignment or beam coverage would be needed for B.

The reply check evaluates modeled optical rate one direction at a time. The [signed optical alerts study](../../signed_optical_alerts/README.md) evaluates message delivery for C sending to A and B with modeled radio feedback.

## Read the records

| File | What it contains |
| --- | --- |
| [paired_reversal.csv](paired_reversal.csv) | Matched poses where the building blocks the direct link, with forward, reverse and shared passing counts. |
| [per_link.csv](per_link.csv) | Link-by-link checks for headlamp coverage, visibility and passing rate with part or all of the panel. |
| [per_sender.csv](per_sender.csv) | Two-receiver checks for each source car, with separate counts for poses where one or both direct paths are blocked. |
| [per_pose.csv](per_pose.csv) | 43,200 records at 7,200 poses with the optical path, required launch level and pass outcome in each direction. |
| [run.json](run.json) | Seed range, optical settings and trace and release hashes used in the original replay. |

## Replay setup

We replay the 96 held-out SUMO drives from the [signalized junction study](../../signalized_corner/README.md). At each pose, cars A, B and C take turns sending. The same per-tile optical model checks whether a message can travel around the building to another car and whether that car could reply from the same pose in a separate turn.

## How the comparison works

The traffic and the panel placement stay fixed. When a different car sends, we recalculate the angles, obstacles, light reaching the panel and light reaching the receiver. Each link uses reflection when source and receiver are on the same side of the panel or transmission when they are on opposite sides.

For the reply check, each direction gets its own panel setting and can use all 4,096 tiles. A drive counts if both directions independently meet the guarded rate target at the same pose while the building blocks both direct paths. For the supplementary two-receiver check, the branches use separate groups of 2,048 tiles. The model allows illumination of either face, with the same gain, steering and noise assumptions.

The calculation uses the same 5 MHz bandwidth, 2 Mb/s per receiver and 6 dB guard as the forward junction study. The [run record](run.json) gives the modeled per-headlamp launch, panel location, steering, gain, tile noise and measured beam profiles. C sending to A and B serves as a control. The replay checks its drive and pose counts against the forward study before writing results.

## Run and verify

Set up the Python environment from the [reproduction guide](../../../docs/reproduction.md#install-the-tools). From the repository root, extract the bundled traces and replay them. Use a new output folder for each run.

~~~sh
python -m zipfile -e data/signalized_corner/replay_inputs.zip runs/direction_check_inputs
python results/optical_replies/directions/run_directions.py --output runs/direction_check_01
python results/optical_replies/directions/verify_results.py runs/direction_check_01
~~~

The default input is the `motion` folder in the extracted traces. To supply a different trace folder, use `--traffic` with the folder that contains `traffic_index.csv`. To supply another checkout of the optical model, use `--release` with its root.

The independent verifier recounts each direction from the individual pose records. It can also check the [saved direction results](#what-we-found) directly.

~~~sh
python results/optical_replies/directions/verify_results.py results/optical_replies/directions
~~~

| File | What it does |
| --- | --- |
| [run_directions.py](run_directions.py) | Replays each drive, assigns reflection and transmission from the geometry, and writes all direction records and summaries. |
| [verify_results.py](verify_results.py) | Recounts passes and checks the summaries independently from the saved pose records. |
