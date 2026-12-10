# Check measured beam angles

When C moves, its headlamps illuminate the panel from different angles. We test the analytical beam shape and the measured-table interpolation on angular samples withheld from the fit.

## What we learned

The measured-table interpolation follows the held-out light intensities more closely than either fit of the analytical beam shape, including near the edge of the low beam. That matters because the panel can see a brighter or dimmer part of the beam as C approaches. We use the measured table for the relative change with angle and set the amount of modulated light from each lamp separately in the simulation. [Next, follow both light paths at the corner](../signalized_corner/README.md)

| File | What it records |
| --- | --- |
| [heldout_angles.csv](heldout_angles.csv) | Measured and predicted relative light intensity for each withheld angle, LED percentile and model. |
| [fit_summary.csv](fit_summary.csv) | Fit errors over all held-out angles and near the beam cutoff. |

`draft_rho_0.0175` identifies the analytical angular form with the supplied parameter. `draft_rho_refit` uses the same form with that parameter fitted. `coarsened_photometry` uses an interpolation from the retained angles.

Run `python reproduce.py headlamp --output runs/headlamp_01`. [Measured data and provenance](../../sumo_poc/reference_data/README.md)
