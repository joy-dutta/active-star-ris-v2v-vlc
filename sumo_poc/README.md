# Follow the simulation code

We start with where the cars are and which way they face. The optical model checks both paths. The allocator chooses tile counts and gains from the estimated links. The packet study uses the same allocator to test what changes when the estimates use pilot feedback and a fitted correction. [Equations](../docs/equations.md) · [Reproduction guide](../docs/reproduction.md)

| File or folder | What it does |
| --- | --- |
| [compact_signalized](compact_signalized/README.md) | Runs the pictured traffic and daylight cases, then checks the saved results. |
| [traffic.py](traffic.py) | Finds and runs SUMO and defines the traffic records. |
| [optics.py](optics.py) | Evaluates the optical geometry and solves the exact joint allocation. |
| [paper_dimensioning.py](paper_dimensioning.py) | Evaluates the closed-form sizing and fixed-link resource comparisons. |
| [equation_checks.py](equation_checks.py) | Compares the equations with independent algebra and exhaustive enumeration. |
| [optical_rays.py](optical_rays.py) | Calculates per-tile optical paths with modeled gain, noise and steering. |
| [optical_matched_aperture.py](optical_matched_aperture.py) | Supplies shared per-tile settings and paired pose checks. |
| [optical_measurements.py](optical_measurements.py) | Reads the angular headlamp table and checks fits on held-out angles. |
| [reference_data](reference_data/README.md) | Gives the measured headlamp input and source. |
| [validate.py](validate.py) | Constructs causal pilot and pose observations and scores deadline delivery. |
| [validation_optics.py](validation_optics.py) | Provides the synthetic reference link for packet evaluation. |
| [validation_estimation.py](validation_estimation.py) and [learning.py](learning.py) | Implement the features, supervised ridge and fixed nonlinear estimate. |
| [residual_benchmark.py](residual_benchmark.py) and [benchmark_models.py](benchmark_models.py) | Fit and compare the rule-based, tree and neural alternatives on the same packet problem. |
