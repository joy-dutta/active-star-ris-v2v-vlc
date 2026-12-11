# Does a wider panel give both cars more time?

We replay the same 96 held-out [junction drives](../README.md) used for Fig. 6. The reference panel has 64 × 64 tiles. The wider panel has 128 × 64, keeping the center 0.45 m above the road and retaining the original tile positions and assignments. Both use the same gain, noise, tile pitch, and guarded 2 Mb/s target per receiver. We count a joint window while the building blocks the direct paths and both receivers meet the target through the panel.

| Road case | Drives with a joint window, 4,096 → 8,192 tiles | Median longest window |
| --- | ---: | ---: |
| Straight | 32/32 → 32/32 | 0.6 → 0.7 s |
| Turn | 32/32 → 32/32 | 0.6 → 0.7 s |
| Turn with a bus | 10/32 → 11/32 | 0.1 → 0.2 s across the same 10 drives with a window at both sizes |

The wider panel added one bus drive with a single passing sample. A single sample has zero elapsed span. The median across all 32 bus drives was zero at both sizes. All ten additional passing bus samples occurred where both sizes already had geometric support on both paths. The wider panel restored zero joint passes at the 195 matched positions where the bus blocked the original path to B.

[Results by road case](size_comparison.csv) · [Paired drives](by_drive.csv) · [Frame records](by_frame.csv) · [Replay settings](run.json)

## Run and verify

From the repository root, use the [study environment](../../../docs/reproduction.md#install-the-tools) to replay the archived trajectories and compare the original panel with the wider one.

```sh
python results/signalized_corner/wider_panel/compare_apertures.py --output runs/wider_panel
python results/signalized_corner/wider_panel/verify_results.py runs/wider_panel
```

To check the saved results, omit the output path when running the verifier.
