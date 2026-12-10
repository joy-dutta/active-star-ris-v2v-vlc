# Reproduce the updated junction

We use the [archived seeded-study network and signals](../../data/signalized_corner/README.md) for three movement cases and a paired daylight replay. The figure replays use the same vehicle paths on a road with an added northbound lane. These modules share the project’s sizing and allocation code. Only the optical observations and estimates change between the replay policies.

Start with `python reproduce.py compact-signalized --output runs/corner_01` or `python reproduce.py daylight --output runs/daylight_01`. [Input settings](../../data/signalized_corner/README.md) · [Run guide](../../docs/reproduction.md)

| File | What it does |
| --- | --- |
| [__init__.py](__init__.py) | Identifies this package of junction experiments. |
| [geometry.py](geometry.py) | Loads the shared network and scene, writes route settings, and reads the resulting vehicle paths. |
| [study_traffic.py](study_traffic.py) | Generates the seeded straight, turning, and bus drives. |
| [study_optics.py](study_optics.py) | Scores the matched apertures and compares the turn and bus poses. |
| [study_mount.py](study_mount.py) | Compares panel mounting and exact choices against fixed gain. |
| [study_noise.py](study_noise.py) | Checks how much added tile noise both receivers can tolerate. |
| [study_controller.py](study_controller.py) | Fits estimators and scores the held-out packets with the same optimizer. |
| [study_resource_match.py](study_resource_match.py) | Selects comparison points under shared average-cost allowances on validation runs. |
| [study_verify.py](study_verify.py) | Recounts traffic, optical passes, allocation cost, and released packets. |
| [glare_replay.py](glare_replay.py) | Generates the daylight drives and models where sunlight reaches each receiver. |
| [glare_optics.py](glare_optics.py) | Replays the 5 MHz budget under the matched daylight settings. |
| [glare_estimates.py](glare_estimates.py) | Builds the projected geometry, noise and causal pilot observations for the controller. |
| [glare_control.py](glare_control.py) | Compares ridge against conventional and nonlinear alternatives on identical released messages. |
| [glare_confirm.py](glare_confirm.py) | Repeats the primary comparison with fresh drives and a finer-tuned conventional rule. |
| [glare_verify.py](glare_verify.py) | Recounts both daylight runs from the optical, packet and cost records. |
| [reproduction.py](reproduction.py) | Runs and compares the tables for the two public commands. |
