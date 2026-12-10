# Test the turn in daylight

We follow B through the same left turn shown in the [middle panel](../../figures/sumo_optical_paths.png). As B moves out of the building’s shadow, sunlight can enter the receiver and add noise even while the path from the panel is clear. We replay each drive under direct and diffuse light to isolate this effect. The daylight response is modeled. The receiver-noise mechanism is motivated by [outdoor vehicular VLC measurements](https://doi.org/10.1109/OJCOMS.2025.3609481).

The 5 MHz per-tile study evaluates whether both optical paths meet the guarded target. With the 4,096-tile active panel, both paths meet it in a window in 39 of 64 direct-sun drives and 64 of 64 matched diffuse-light drives. The same comparison on the independent drives gives 38 of 64 and 64 of 64. The [optical summary](optical_summary.csv) also records the weaker and stronger sunlight cases. The [confirmation optical summary](confirmation_optical_summary.csv) gives the repeat.

## What the learner adds

We use supervised ridge regression. Each training example describes the forecast vehicle geometry, the estimated receiver noise and any available pilot. Its label is the difference between the nominal link estimate and the simulated reference at command actuation time. The fit uses 48 drives and 3,346 labeled links. We select the operating settings on 24 separate validation drives. Each method shares the 0.5 s pilot period, 0.3 s command delay, 150 ms delivery deadline, 64-unit normalized panel budget and the exact allocator.

The first held-out test uses 547 messages over 64 drives. The follow-up uses 537 messages over 64 fresh drives and a conventional rule tuned on a finer grid. Both conventional comparisons account for the sun, the building’s shadow and the latest receiver pilot. The reference operating point uses an average-cost allowance of 0.22 on the validation drives.

| Test | Conventional rule | Pilot-aided ridge | Reduction in mean modeled cost |
| --- | ---: | ---: | ---: |
| First direct-sun test | 97.51% | 99.34% | 4.60% |
| Independent direct-sun confirmation | 97.68% | 98.77% | 4.52% |

At the same reference allowance, the first set of held-out drives shows gains of 1.87 percentage points under diffuse light, 1.43 under weaker sun and 2.62 under stronger sun. The strongest modeled sunlight gives the largest gain across these four lighting levels. Mean modeled tile-and-gain cost falls in all four. [Results across lighting levels](packet_summary.csv) · [Paired comparisons](paired_comparisons.csv)

The paired 95% intervals for the expected gains are 0.76 to 3.06 and 0.38 to 1.89 percentage points. Masking the pilot inputs reduces expected delivery by 1.11 and 2.14 points, respectively. The normalized resource objective weights element count and gain. The per-tile optical windows and normalized packet delivery are two separate evaluations.

We also compare link estimates from geometry alone, other pilot rules, a fitted model with fixed nonlinear features, random forest, boosted trees and two neural models. Each method supplies a link estimate to the same allocator. [Full estimator comparison](packet_summary.csv)

## What we learned

As B leaves the shadow, a test flash tells us what the link was like when it was measured. The learned correction helps estimate the link when the new panel setting will actually take effect. At the reference allowance, the same exact allocator can use that correction to improve expected joint delivery while using less of the modeled tile-and-gain resource. We see that pattern on both sets of held-out drives, and expected delivery falls when we hide the pilot readings. [First comparison](paired_comparisons.csv) · [Independent comparison and pilot check](confirmation_paired_comparisons.csv)

The result depends on the operating allowance. At the tightest allowance, the conventional rule gives higher expected delivery and ridge uses fewer modeled resources. The independent repeat gives a clear gain in expected delivery, while its interval for the difference in sampled deliveries includes zero. [Delivery and cost across allowances](packet_summary.csv) · [Independent intervals](confirmation_paired_comparisons.csv)

Run `python reproduce.py daylight --output runs/daylight_01` from the repository root. Look for `operating_point=medium` and `exposure=direct_sun` in the primary packet summary. `physical` names pilot-aided ridge, `physical_no_pilot` names the masked fit, and `solar_pilot` names the primary conventional predictor. The confirmation includes the original and refined conventional predictors.

| Files | What they tell you |
| --- | --- |
| [run.json](run.json), [operating_points.csv](operating_points.csv), and [confirmation_setup.json](confirmation_setup.json) | The settings chosen on separate validation data, including the finer-tuned baseline. |
| [optical_summary.csv](optical_summary.csv) and [confirmation_optical_summary.csv](confirmation_optical_summary.csv) | Feasibility windows for matched lighting levels, apertures and active or passive operation. |
| [packet_summary.csv](packet_summary.csv) and [confirmation_packet_summary.csv](confirmation_packet_summary.csv) | Expected and sampled delivery, modeled cost, and packet and pilot counts. |
| [paired_comparisons.csv](paired_comparisons.csv) and [confirmation_paired_comparisons.csv](confirmation_paired_comparisons.csv) | Paired intervals for delivery and the modeled cost changes, including the pilot ablation. |
| [calibration_error.csv](calibration_error.csv) and [shade_transition.csv](shade_transition.csv) | Errors in the link estimate and the diagnostic near B’s modeled change in illumination. |
| [raw_records.zip](raw_records.zip) and [verification.json](verification.json) | The original and confirmation per-pose and per-packet records, fit logs, and checks. |
