# Find a path for an optical reply

At the signalized corner, we ask whether a car that can receive light through the roadside panel could also send a message back. We let C, A and B each send in a separate turn at the same vehicle poses. The forward control reproduces the joint pass counts in the [moving-vehicle study](../signalized_corner/README.md).

## What we found

A and C can each reach the other at a common pose on all 32 drives in each road case. The table counts opportunities where the building blocks the direct path in both directions and each separate optical turn meets the guarded rate target.

| Road case | A and C can reach each other in separate turns | B and C can reach each other in separate turns |
| --- | ---: | ---: |
| Straight | 32/32 drives, 826 poses | 0/32 drives |
| Turn | 32/32 drives, 826 poses | 0/32 drives |
| Turn with a bus | 32/32 drives, 700 poses | 0/32 drives |

B can receive light from the panel in the forward study. When B becomes the sender, its headlamps need to illuminate the panel from a different angle. The panel is outside the supported range of the measured beam profile at the blocked B-to-C poses. The reply result thus identifies one available path at this junction and shows where a change in alignment or beam coverage would be needed for B.

The reply check evaluates modeled optical rate one direction at a time. The [signed optical alerts study](../signed_optical_alerts/README.md) evaluates message delivery for C sending to A and B with modeled radio feedback.

## Read the records

| File | What it contains |
| --- | --- |
| [paired_reversal.csv](paired_reversal.csv) | Matched poses where the building blocks the direct link, with forward, reverse and shared passing counts. |
| [per_link.csv](per_link.csv) | Link-by-link checks for headlamp coverage, visibility and passing rate with part or all of the panel. |
| [per_sender.csv](per_sender.csv) | Two-receiver checks for each source car, with separate counts for poses where one or both direct paths are blocked. |
| [per_pose.csv](per_pose.csv) | 43,200 records at 7,200 poses with the optical path, required launch level and pass outcome in each direction. |
| [run.json](run.json) | Seed range, optical settings and trace and release hashes used in the original replay. |

The [direction replay guide](../../experiments/optical_direction_check/README.md) shows how to regenerate and verify these results from the bundled SUMO traces.
