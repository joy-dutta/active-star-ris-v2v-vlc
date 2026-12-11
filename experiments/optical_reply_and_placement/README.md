# Can a car send an optical reply through the same panel?

C can send a headlight warning to A and B around the blind corner. Here we give A and B a turn as the sender. We use the same 96 held-out drives from Fig. 6, with 32 drives each for straight travel, turning, and turning with a bus. The reference panel has 4,096 tiles and sits 0.45 m above the road. Each tested direction has to meet the same 2 Mb/s rate target with a 6 dB guard while the direct path is blocked. [Moving-traffic setup](../../results/signalized_corner/README.md)

## What the replay showed

| What we checked | What we found |
| --- | --- |
| Can A and C each send to the other? | In every drive, we found at least one blocked position where both directions met the guarded rate target in separate turns. [Matched directions](results/directions/paired_reversal.csv) |
| Is there time for A to reply after the panel switches? | When C sent a warning and A then replied, the modeled exchange succeeded from 794 of 1,591 starting positions in straight travel, 794 of 1,591 during turning, and 668 of 1,591 with a bus. Each drive had at least one successful start. [Timed reply results](results/timed_reply/summary.csv) |
| Could B send to C if we moved the panel a little? | We checked 65 layouts with horizontal shifts up to 0.5 m and rotations up to 6° in either direction. Across those layouts, B's headlamps had no clear path to the panel within the measured beam angles. [Placement sweep](results/placement/b_to_c_sweep.csv) |
| Did the changes preserve the existing paths? | The original mount gave C a window to reach both receivers in 32 straight drives, 32 turning drives, and 10 bus drives. The six representative changes each reduced that count in at least one traffic case. [Comparison of existing paths](results/placement/path_preservation.csv) |

The same panel can serve A and C when they take turns as the sender. The replay supplies the sender and evaluates the appropriate panel setting for that turn. A roadside controller could select and apply these settings automatically in a deployed system. For B, a practical option is to receive C's warning by light and send a reply by radio. The separate signed-alert experiment models radio pilot reports. A radio acknowledgment of the warning would extend that experiment. [Signed-alert setup](../signed_optical_alerts/README.md)

## How we ran the checks

- **Direction check.** We replay the original vehicle positions and score each sender and receiver separately. Each direction can use up to all 4,096 tiles. To count a common position, both separate turns must meet the rate target where both direct paths are blocked. The shared direction experiment provides the underlying pose records, and this folder contains its compact result. [Code and pose records](../optical_direction_check/README.md)
- **Timed reply.** At each eligible starting position, C sends a 256-byte warning with its panel setting ready. A sends a 32-byte reply after the warning and a modeled panel-switching delay of 300 ms. Each message must meet the guarded rate in the same reflection or transmission mode at the sampled positions that bracket it. The timed model uses payload duration at 2 Mb/s, so a passing exchange takes about 301 ms. It evaluates rate and timing under the preset schedule. [Run settings](results/timed_reply/run.json) · [Individual starts](results/timed_reply/attempts.csv) · [Per-drive results](results/timed_reply/by_drive.csv) · [Headlamp coverage](results/timed_reply/headlamp_coverage.csv)
- **Placement check.** We retain the mounting height and compare horizontal positions on a 0.25 m grid within 0.5 m of the reference. At each position, the panel angle changes by −6°, −3°, 0°, 3°, and 6°. The sweep uses the measured headlamp beam grid. We also compare the original mount with four 0.5 m shifts and the two ±3° rotations for C's two-receiver link and A's return path. These are modeled layouts at the same junction. [Run settings](results/placement/run.json)

## Check or rerun

From the repository root, recount the saved results with Python. This check uses the standard library.

```sh
python experiments/optical_reply_and_placement/verify_results.py
```

To replay the tests, use the [repository environment](../../docs/reproduction.md#install-the-tools) and run the following commands from the root. The reply and placement checks read the archived traffic traces. The commands put regenerated results in `runs/`.

```sh
python -m zipfile -e data/signalized_corner/replay_inputs.zip runs/optical_reply_and_placement/inputs
python experiments/optical_direction_check/run_directions.py --traffic runs/optical_reply_and_placement/inputs/motion --output runs/optical_reply_and_placement/directions
python experiments/optical_reply_and_placement/replay_optical_reply.py --directions runs/optical_reply_and_placement/directions/per_pose.csv
python experiments/optical_reply_and_placement/sweep_placement.py --directions runs/optical_reply_and_placement/directions/per_pose.csv
python experiments/optical_reply_and_placement/verify_results.py runs/optical_reply_and_placement
```
