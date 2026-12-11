# Run the paper experiments

Start at the repository root. `python reproduce.py verify` checks the hashes and recalculates key totals from the included records using the Python standard library.

## Install the tools

We verified the runner on Windows x64 with Python 3.14.4 and SUMO 1.28.0. Use Python 3.14 with the [pinned dependencies](../requirements.txt).

**Windows PowerShell**

```powershell
py -3.14 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe reproduce.py paper --output runs/paper_01
```

**Linux or macOS with compatible wheels**

```sh
python3.14 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python reproduce.py paper --output runs/paper_01
```

A standalone SUMO installation can be selected with `--sumo-bin PATH_TO_SUMO_BIN`. If the SUMO wheels are unavailable, install the numerical dependencies without `eclipse-sumo` and `sumo-data` and use the standalone installation. All output commands take a new directory.

## Run the signalized corner

```sh
python reproduce.py compact-signalized --output runs/corner_01
python reproduce.py daylight --output runs/daylight_01
```

The first command runs the straight, turning and matched bus cases. The second repeats B’s turn in different lighting conditions and runs the independent confirmation. Both commands create fresh traffic from the network and signals stored with the [seeded study inputs](../data/signalized_corner/README.md). The [figure replays](../data/figure_replays/README.md) show the same vehicle paths at 6.4 s, with a second northbound lane.

## How we built the experiments

SUMO supplies positions and headings at 0.1 s intervals. Python checks the optical paths, estimates the links and runs the exact allocator. NumPy and SciPy handle the numerical work. Scikit-learn supplies the tree baselines and feature scaling.

| Stage | What we replay and where to find it |
| --- | --- |
| `sizing` | Fixed-link count searches and independent allocation checks in [analytical design](../results/analytical_design/README.md). |
| `headlamp` | The measured LED angles and held-out fit errors in [headlamp checks](../results/headlamp_checks/README.md). |
| `compact-signalized` | Three traffic cases in each of 80 seed groups. We use 32 groups to fit, 16 to select operating points and 32 to test the packet methods. The held-out groups also serve the per-tile optical comparison. [Signalized corner results](../results/signalized_corner/README.md) |
| `daylight` | B’s turn under paired lighting. We use 48 training drives, 24 validation drives and 64 test drives, then 64 fresh drives to check the result against a finer-tuned conventional rule. [Daylight results](../results/daylight_turn/README.md) |

Each stage writes to the corresponding subdirectory of the output path and compares its tables with the released [results](../results/README.md). The daylight stage creates `primary/` and `confirmation/` within its output directory.

## Run the signed alert experiment

The [signed alert replay](../results/signed_optical_alerts/README.md) adds optical framing, SignedData and modeled RF pilot feedback. It starts from the archived SUMO trajectories and uses the same optical model and optimizer. Use the Python 3.14 environment above, then install the additional packages:

```sh
python -m pip install -r results/signed_optical_alerts/requirements.txt
python -m zipfile -e data/signalized_corner/replay_inputs.zip runs/signed_alert_inputs
```

Download `1609.2-2022_downloads.zip` from the Additional Resources section of the [IEEE 1609.2-2022 page](https://standards.ieee.org/ieee/1609.2/10258/) and save it as `runs/1609.2-2022_downloads.zip`. The runner checks the archive SHA-256 (`8af5b5b6ddb2c8c868880c2f4c8731fc0f684ecae13fa131e3ba401cc45d7e8f`). The arguments `--traffic` and `--schema` accept alternate locations. Signing credentials are created for each run.

```sh
python results/signed_optical_alerts/run_trial.py --wire-timing results/signed_optical_alerts/wire_timing.json --suite motion --output runs/signed_motion
python results/signed_optical_alerts/run_trial.py --wire-timing results/signed_optical_alerts/wire_timing.json --suite daylight --output runs/signed_daylight
python results/signed_optical_alerts/run_trial.py --wire-timing results/signed_optical_alerts/wire_timing.json --suite daylight --load loaded --fit-load reference --read-settings runs/signed_daylight --output runs/signed_loaded
python results/signed_optical_alerts/run_trial.py --wire-timing results/signed_optical_alerts/wire_timing.json --suite daylight --direct-only --chip-scale-db=-1 --read-settings runs/signed_daylight --output runs/signed_lower_snr
python results/signed_optical_alerts/verify_trial.py runs/signed_motion runs/signed_daylight runs/signed_loaded runs/signed_lower_snr
```

Use a new output path per run. Compare `summary.csv` and `paired_intervals.csv` with the [saved results](../results/signed_optical_alerts/README.md). With the recorded timing file the simulator uses the same signing and verification allowances as the study. For a quick check of the bundled data and outcomes, run `python reproduce.py verify`. That check needs neither the additional libraries nor the IEEE archive.

## Run the optical direction check

Use the [direction replay commands](../results/optical_replies/directions/README.md) to replay the bundled traffic with each vehicle acting as sender. The [saved direction results](../results/optical_replies/directions/README.md) give the counts for individual and paired paths.

The [timed reply and placement guide](../results/optical_replies/README.md#check-or-rerun) shows how to replay and verify the follow-up checks on the same drives.

## Compare the wider panel

The [wider-panel comparison](../results/signalized_corner/wider_panel/README.md) replays the same 96 test drives with 4,096 and 8,192 tiles at the same mounting height.

```sh
python results/signalized_corner/wider_panel/compare_apertures.py --output runs/wider_panel
python results/signalized_corner/wider_panel/verify_results.py runs/wider_panel
```

## Regenerate the paper figures

The [plot guide](../figures/paper_results/README.md) shows how to generate the vector PDFs and 600 dpi PNGs directly from the archived result tables. This step uses Python and Matplotlib and can run without replaying the traffic.
