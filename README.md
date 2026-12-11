# Active STAR-RIS for NLoS V2V Visible Light Communications: Analytical Design, Joint Optimization, and Learning-Assisted Link Estimation

## Can a headlight message travel around a blind corner?

Imagine a shuttle approaching a blind junction at an airport pickup area. Its headlamps can carry a short local message for two vehicles on the connecting road. The corner building cuts off the direct light, even though all three vehicles can keep moving. We study whether a slim roadside optical panel could give the message two clear paths around that corner.

![A signalized blind corner with two lanes in each direction on the north–south road. A and B approach in adjacent southbound lanes and C approaches from the west. Two dotted gold rays stop at the sidewalk STAR-RIS panel. Blue goes toward A and teal leaves at a steeper angle toward B.](figures/junction_concept.png)

*Car C has a message for A and B, but the building is in the way. C's headlights carry the message to a small panel beside the road along the gold lines. The panel reflects the light toward A in blue and lets it pass through toward B in teal.*

## Where learning-assisted link estimation helps

**AI helps us estimate how well a car will receive the light when the next panel setting takes effect.** A test flash tells us how well the signal reached the car at the time of the flash. By the time the panel adjusts, the car can be closer, farther away, or facing a different direction. We use the recent reading and the predicted vehicle positions and headings to estimate the link at that later moment. The exact optimizer uses this estimate to choose the tile count and gain for each path.

**When B turns into sunlight, a test flash taken before the turn can miss the change in background light at the receiver.** The conventional pilot rule gives older reports less weight. Our ridge model also considers where the cars will be facing and the light the receivers are expected to see when the panel adjusts. In both held-out sunlight tests, the same exact optimizer used the corrected estimates to help both cars verify more signed alerts within 150 ms at a lower modeled panel cost. [Signed-alert results and independent repeat](results/signed_optical_alerts/README.md#main-comparison)

## What we built

We study an active STAR-RIS whose powered tiles can amplify light. The panel reflects light toward A and transmits it toward B at the same time.

- **Analytical design:** In the optical model, we calculate the fewest tiles each path needs to meet its receiver’s target at a given gain, accounting for the noise from amplification. [Sizing one link](docs/equations.md#sizing-one-link)
- **Joint optimization:** At the roadside controller, we use that sizing rule to choose the tile counts and gains for A and B together. We pick the lowest modeled cost among settings that fit the shared panel and meet both targets. [Choosing both settings](docs/equations.md#choosing-both-settings)
- **Learning-assisted link estimation:** We use **supervised ridge regression** to learn from simulated examples where we know how far the optical model’s estimate was from the reference value. The fitted model combines the latest available test-flash reading and its age with predicted vehicle positions, headings, and receiver background light. [Training data and models](results/daylight_turn/README.md#what-the-learner-adds)

## Follow one message

1. The controller uses any available readings from earlier test flashes sent through the panel. We call these flashes optical pilots.
2. **AI updates the prediction.** The trained model estimates how much to adjust the predicted link quality for A and B by the time the new setting takes effect.
3. **The exact optimizer sets the panel.** Using the corrected estimates, it assigns tiles and gain to each path. The panel reflects C’s headlight message toward A and transmits it toward B.
4. The signed-alert test asks whether **both** receivers decode and verify the message within 150 ms of its release.

## What we tested

We start by checking how many tiles and how much gain each path needs at fixed distances. Next, we move the cars along the approaches shown in the opening illustration and vary their starting positions and speeds. This lets us see how long both paths can be used together as the cars move. [Analytical design checks](results/analytical_design/README.md) · [Signalized corner results](results/signalized_corner/README.md)

![Three SUMO scenarios on the same signalized junction. A and B travel straight in the first view. B starts a left turn in the second. In the matched third view, a bus blocks the transmitted path to B while the reflected path to A stays clear.](figures/sumo_optical_paths.png)

*The first panel shows the same straight-travel scene as the opening illustration. The yellow divider separates two lanes in each direction on the north–south road. All three panels use the same junction and panel position. Each distance shows how far light travels on one leg of the route at 6.4 seconds.* [Full-size figure](figures/sumo_optical_paths.png) · [Paper Fig. 4 (PDF)](figures/paper_results/sumo_optical_paths_paper.pdf) · [Replay inputs and snapshot checks](data/figure_replays/README.md)

| Road scene | What it helps us understand |
| --- | --- |
| Straight travel | The cars follow their approaches. As they move, the headlamp signal and both outgoing links cover changing distances. |
| Turning vehicle | B starts a left turn, so the angle between its front receiver and the panel changes. The controller has to account for where the vehicles are facing as well as where they are. |
| Turning with a bus | We repeat B’s turn with a bus proceeding through the junction ahead of A. The bus blocks the light to B while the reflection path to A stays clear in the illustrated snapshot. |

**We also repeat the turn in the middle scene under different lighting.** B follows the same route past the building. In one replay it leaves the shadow and enters direct sunlight. In the matched replay there is only diffuse light, with no direct sun at the receiver. Keeping the drive the same lets us see how the change in light affects B’s receiver and how well the controller can prepare the next panel setting. [Daylight setup and results](results/daylight_turn/README.md)

Straight travel lets us study a change in distance. Turning adds a change in alignment. Matching the car positions across paired drives lets us study the effect of the bus and the effect of lighting on their own. [How we set up the experiments](docs/reproduction.md#how-we-built-the-experiments)

For the timed packet test, we compare a geometry-based estimate, a rule that gives older pilot readings less weight, and the learned correction. In the daylight case, the conventional rules can also use a model of the sun and the building’s shadow. We fit ridge with the pilot hidden as well so we can see what the reading itself adds. **We hold the pilot opportunities, panel limits, and exact optimizer fixed** across the same previously unseen drives. This lets us test whether better estimates help both cars receive more messages on time. [Model comparisons and findings](results/daylight_turn/README.md#what-the-learner-adds)

We also replay the alerts with selected IEEE optical framing and message signing. C sends one signed alert by light to A and B. Each receiver measures a brief test flash and reports its reading to the roadside controller over a modeled radio link. We check whether both cars decode and verify C’s alert before the deadline. [Communication paths](experiments/signed_optical_alerts/README.md#which-directions-did-we-test) · [Signed alert results](results/signed_optical_alerts/README.md)

We also check where a car could reply by light. We replay the same poses with each car taking a turn as the sender and configure the panel for that direction. [Optical direction check](results/optical_direction_check/README.md)

We then check whether A has enough time to reply by light after the panel switches settings. We also shift and rotate the panel to see whether B’s headlights can reach it when B becomes the sender. [Optical replies and panel placement](results/optical_replies/README.md)

## Read the results

Start with the sizing and headlamp checks, then follow both optical paths through the junction. The signed-alert results show what ridge adds when the exact optimizer stays the same. The earlier motion and daylight packet studies show how expected delivery changes across the road scenes and lighting conditions. [Follow the results](results/README.md) · [Read the paper’s signed-alert comparison](results/signed_optical_alerts/README.md#main-comparison)

## Where this could help

An airport pickup lane or campus shuttle route often has a few predictable approaches and places where a building limits visibility. A roadside optical path could help deliver a local arrival or merge message to vehicles on both sides of a corner. A logistics yard offers a related case. A delivery van and a yard vehicle could share a short message near a blind loading-bay exit while a moving truck briefly interrupts one path.

What makes these settings interesting is the ability to choose a curbside mounting point and study how the message travels as vehicles approach it. Our tests help work out what the panel would need to do there. The headlamp beam shapes come from measurements. We simulate the panel’s gain, added noise and steering, as well as the optical paths and message deliveries.

## Explore the work or run it

| What you want to do | Where to start |
| --- | --- |
| Understand why the two links need different settings | [Equation map](docs/equations.md) |
| See how the comparisons were set up | [Results by experiment](results/README.md) · [Repository map](docs/folder-map.md) |
| Check the bundled data and run records | `python reproduce.py verify` |
| Try a short sizing run | `python reproduce.py sizing --output runs/sizing_01` |
| Replay the signalized corner or the daylight test | [Run the two junction studies](docs/reproduction.md#run-the-signalized-corner) |
| Reproduce the original optical and controller studies | `python reproduce.py paper --output runs/paper_01` after [setup](docs/reproduction.md) |
| Reproduce the signed optical alerts | [Run the signed alert experiment](docs/reproduction.md#run-the-signed-alert-experiment) |
| Check optical replies and regenerate the paper figures | [Run the optical direction check](docs/reproduction.md#run-the-optical-direction-check) · [Regenerate the paper figures](docs/reproduction.md#regenerate-the-paper-figures) |

We verified the workflow on Windows with Python 3.14.4 and SUMO 1.28.0. In the signed-alert simulation, we use IEEE 802.15.7-2018 PHY I for optical framing, IEEE 1609.2-2022 for message signing, and an IEEE 802.11p-based model for radio pilot feedback, counting optical transmission and signature verification time toward the 150 ms delivery deadline. [Signed-alert experiment](experiments/signed_optical_alerts/README.md#follow-one-message) The [reproduction guide](docs/reproduction.md) explains which runs generate fresh traffic, which replay bundled traces, and where the output files go. The [data guide](data/README.md) links to the measured headlamp data. The project code is available under the MIT License. [License](LICENSE)
