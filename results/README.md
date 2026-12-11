# What we learned at the blind corner

Can a headlight message travel around a blind corner? In our simulation, the larger active panel gives C short windows to reach both A and B while the building blocks the direct paths. We first check how to size the panel and share it between the two cars. Then we follow both light paths through the junction and test where a better link estimate helps the controller.

## Find the result you need

| Results folder | What you’ll find | Question it answers |
| --- | --- | --- |
| [Analytical design](analytical_design/README.md) | Checks of the sizing rule and exact allocator | How many tiles does each light path need, and how can the two cars share one panel? |
| [Headlamp checks](headlamp_checks/README.md) | Measured beam angles and model comparisons | How well does the model describe the headlamp beam at different angles? |
| [Signalized corner](signalized_corner/README.md) | Straight travel, B’s turn and the matched turn with a bus | When can both cars receive the light, and what does the learned correction add in each road scene? |
| [Optical direction check](optical_direction_check/README.md) | The same poses with each vehicle taking a turn as sender | Where can a car reply by light around the corner? |
| [Optical replies](optical_replies/README.md) | A timed optical reply and a test of nearby panel placements | Can A reply after the panel switches, and can a small placement change let B send to C? |
| [Daylight turn](daylight_turn/README.md) | The same turn under different light, with a repeat on fresh drives | When can the learned correction improve on-time delivery and lower modeled cost together? |
| [Signed optical alerts](signed_optical_alerts/README.md) | Framed alerts and signed RF pilot feedback | Does ridge still help both cars verify an alert on time under the same exact allocator? |

The paper’s two results figures draw directly from the sizing, allocation, and optical feasibility CSV files. The [plot guide](../figures/paper_results/README.md) links each panel to its inputs. The [signed optical alert results](signed_optical_alerts/README.md) contain the three comparisons in the paper’s results table and the records behind them.

## How do we size the panel and share it between two cars?

**1. Start with the analytical design.** A and B can need different amounts of light. We calculate how many tiles each path needs for a given gain, allowing for the extra noise from amplification. The calculated counts agree with a direct search. On small panels, the joint allocator also agrees with checking every allowed setting. Across feasible poses in the moving study, choosing tile counts and gains together uses fewer modeled resources on average than fixing both gains at their maximum. [Analytical design checks](analytical_design/README.md) · [Moving-vehicle allocation comparison](signalized_corner/allocation_choices.csv)

## When can the light reach both cars?

**2. Check the headlamp beam.** As C moves, the panel sees a different part of its headlamp beam. Interpolating the measured beam shape gives a closer match at the angles we held back than either version of the analytical fit. This gives us a measured basis for how light falls off with angle in the moving studies. [Headlamp checks](headlamp_checks/README.md)

**3. Follow the cars through the signalized corner.** We compare panel sizes and active and passive settings at the same positions. The larger active panel creates intervals where both paths meet their target as the cars go straight or B turns. Repeating the turn with a bus shows how B can lose its light path while A’s remains usable. The comparison identifies when the design can serve both cars and how much that depends on alignment, aperture and noise. [Signalized corner results](signalized_corner/README.md)

**Check the reply path.** We find matched poses in each road case where A and C can reach one another in separate turns. The same replay shows why B’s headlamp angle matters when we choose where to place the panel. [Optical direction results](optical_direction_check/README.md)

## Where does AI help?

**4. Predict the changing link as the cars move.** When the light paths are open, a change in distance or heading can change what a car receives between a test flash and the next panel setting. We use supervised ridge regression to learn how to correct the estimate for that later moment. At the main junction settings, with the same exact allocator, expected on-time delivery to both cars increases by **0.42 percentage points** in straight travel, **1.96** on the turn and **1.87** on the matched turn with a bus, compared with the age-weighted pilot rule. These settings use more modeled resources overall. Under the pilot rule’s cost allowance, the gain was 1.03 percentage points overall at nearly the same modeled cost. The bus still cuts off B’s path while it is in the way. [Results by traffic case](signalized_corner/README.md#compare-how-we-estimate-the-links)

**Repeat the same turn under changing light.** When B leaves the building’s shadow, sunlight can add receiver noise even with a clear path to the panel. We compare the learned correction with a conventional rule that already uses the sun, shadow and recent flashes. At the reference resource allowance, expected delivery rises by **1.87 points** in diffuse light, **1.82** in the main direct-sun test, and up to **2.62** in the stronger-sun test. Mean modeled tile-and-gain cost falls in each case. In the main direct-sun test it falls by **4.60%**, and the fresh drives confirm the same delivery and cost pattern. Hiding the test-flash readings from the learner lowers expected delivery, which shows why those readings matter. [Daylight results](daylight_turn/README.md#what-the-learner-adds) · [Independent comparison](daylight_turn/confirmation_paired_comparisons.csv)

The optical tests count when both paths meet a modeled capacity target. The separate packet tests estimate how often both cars get the message by the deadline. We use measured headlamp beam shapes and simulate the panel and receiver response. [Follow the equations](../docs/equations.md) · [Run all four stages](../docs/reproduction.md)

## Do both cars verify the signed alert on time?

We count an alert only when both cars decode it and verify its signature within 150 ms. The same estimator comparison shows higher delivery with ridge in the pooled road scenes and in both direct-sun sets. The direct-sun runs also show lower modeled panel cost. [Three-row comparison and saved records](signed_optical_alerts/README.md)
