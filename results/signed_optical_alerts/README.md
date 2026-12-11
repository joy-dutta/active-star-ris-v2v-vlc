# Does ridge still help with framed and authenticated alerts?

Yes, under this simulation profile. On two disjoint sets of direct-sun test drives, the ridge correction resulted in more on-time, authenticated alerts to both cars and a lower modeled tile-and-gain cost. On the three motion cases combined, it improved delivery at a similar mean cost. The estimates and outcomes here use the archived STAR-RIS junction and held-out drives from release `7efdcfa`.

## Main comparison

Both methods used the same exact allocator and the same mean cost allowance on validation. We locked the chosen settings before scoring the test sets. Each alert counted only when A and B both decoded and verified it within 150 ms of release. The 95% intervals resample whole seed groups, preserving pairs across policies.

| Paired test | Drives | Conventional | Ridge | Difference, percentage points (95% interval) | Change in mean panel cost |
| --- | ---: | ---: | ---: | ---: | ---: |
| Straight, turn and bus combined | 96 across 32 seeds | 556/848 (65.57%) | 575/848 (67.81%) | +2.24 (+0.95 to +3.75) | +0.81% |
| Direct sunlight | 64 | 517/547 (94.52%) | 532/547 (97.26%) | +2.74 (+1.10 to +4.59) | −4.26% |
| Independent direct-sun confirmation | 64 | 514/537 (95.72%) | 526/537 (97.95%) | +2.23 (+0.19 to +4.30) | −4.50% |

In the motion cases, the gain was 2.10 points for straight travel, 1.78 for the turn, and 2.85 for the bus case. The turn-only interval included zero, and absolute delivery with the bus stayed low (4.27% to 7.12%). The pooled motion cost interval included zero (difference −0.00235 to +0.00493 in normalized cost units). In direct sun, the cost difference intervals stayed below zero in both test sets.

The earlier settings give the same direction. The earlier daylight rule went from 508/547 to 532/547, and the earlier stronger conventional rule on the confirmation drives went from 505/537 to 526/537 when compared with ridge. The table above gives both families the opportunity to select settings under the same cost allowance for the new interface.

## What the pilot reports add

In direct sun, hiding pilot information from ridge and fitting the corresponding geometry-only model reduced authenticated delivery by 2.74 points on the first set and 5.03 on the confirmation set. The respective paired intervals were +0.18 to +6.06 and +1.50 to +9.52 points for pilot-fed ridge minus the masked fit. The pooled motion ablation was smaller (+0.35 points, with an interval crossing zero).

For the direct-sun test, 1,014 signed reports were sent. 100 were lost to modeled radio collisions and 914 arrived and verified. The average time from the start of the probe to verification was about 2.02 ms for reports that arrived. All arrived before the next 100 ms controller tick. This shows tolerance to some missing reports under the chosen model. Long feedback delays were outside this run.

## Sensitivity checks

We kept the reference settings locked, fitted the same reference training drives, and changed one test factor at a time.

| Change | Direct-sun ridge gain (95% interval), points | Independent repeat, points |
| --- | ---: | ---: |
| 300 background radio packets/s | +3.47 (+1.66 to +5.41) | +3.35 (+0.95 to +6.19) |
| Chip decision SNR reduced by 1 dB | +3.47 (+1.27 to +5.80) | +2.98 (+0.19 to +5.97) |

Under reference radio conditions, the daylight gains were +2.56 points in diffuse light, +2.56 with weaker sun, and +3.29 with stronger sun on the paired test drives.

## What ran and what this evidence supports

- **Optical framing.** The DAOWS codec encoded the actual signed envelope with the selected IEEE 802.15.7-2018 PHY I broadcast profile. A 256-byte application alert became 471 SignedData bytes and 8,684 transmitted chips, or 43.42 ms of airtime. The two opportunities still fit within the 150 ms deadline. Chip noise and conditional link availability were modeled. Receiver tests used actual header and payload decoding and byte checks on the decoded packet.
- **SignedData.** The DAOWS implementation used the official IEEE 1609.2-2022 ASN.1 archive and a local test CA, with pre-provisioned certificates and P-256 signatures. The alert and the 151-byte signed report were both checked. Smoke checks rejected a wrong signer, a tampered signature and an expired report. The local CPU timing profile charged 208 μs per sign and 306 μs per verify. These are execution allowances from this local instance. The implementation uses the testing PSID and application-specific payloads.
- **RF feedback.** The native OMNeT++/Veins runtime was unavailable. We ran the transparent [802.11p-profile event model](radio/README.md), including actual report length, OFDM airtime, two-reporter shared contention, background load, collisions and report availability before control selection. It models RF feedback from both cars to the controller, with the optical sounding observation retaining the released 1 ms measurement model.
- **Scope.** These runs use the released normalized optical model. The transfer to chip SNR uses a simulation assumption that needs calibration against an active STAR-RIS. Panel cost is the normalized tile-and-gain objective. The results support a standards-based simulation of forward optical delivery with RF feedback. Hardware interoperability, actual RF reliability at the site, and full duplex optical operation remain open tests.

## Evidence files

When two runs produce the same file, we store it once. The [output map](output_aliases.json) points each omitted run filename to the saved copy, and the verifier follows those paths.

- [Reference daylight](reference_daylight/summary.csv) · [Paired intervals](reference_daylight/paired_intervals.csv) · [Radio feedback counts](reference_daylight/radio_feedback.csv)
- [Three motion cases](reference_motion/summary.csv) · [Paired intervals](reference_motion/paired_intervals.csv)
- [Radio-load sensitivity](loaded_daylight/summary.csv) · [Paired intervals](loaded_daylight/paired_intervals.csv)
- [Lower chip SNR sensitivity](lower_chip_snr/summary.csv) · [Paired intervals](lower_chip_snr/paired_intervals.csv)

The [run guide](../../docs/reproduction.md#run-the-signed-alert-experiment) gives the commands. The saved records passed [the recount](verify_trial.py), including pair membership, exact authenticated delivery counts, cost, and traceable radio report losses.

## Experiment setup

This experiment uses the archived SUMO drives and normalized optical controller from STAR-RIS release `7efdcfa`. It checks how the pilot correction performs when C sends a framed, authenticated optical message and the receivers send signed optical pilot reports back to the roadside controller.

See [the results and saved records](#main-comparison) or [run the experiment](../../docs/reproduction.md#run-the-signed-alert-experiment).

## Follow one message

1. C releases a 256-byte alert and signs it with a test certificate. The optical encoder writes the selected IEEE 802.15.7-2018 PHY I broadcast frame at 200 kchips/s. The complete frame contains the preamble, the protected MCS 0 header, and the Manchester MCS 4 payload. Up to two blind optical attempts use the same schedule and 150 ms deadline as the earlier packet study. The measured processing allowances and actual frame airtime count toward the deadline.
2. A and B each observe the scheduled optical pilot if the modeled probe reaches them. A signed report contains the original probe time, receiver, drive identifier and quantized pilot gain residual. Each receiver and the controller know the reference used for the probe. Reports contend on a local IEEE 802.11p-parameterized channel. The controller waits for delivery and signature verification, ignores stale reports, and uses the newest available report in each branch. The optical alert and radio report use the IEEE 1609.2-2022 SignedData test profile with pre-provisioned certificates.
3. The two policies receive the same reports. The conventional rule reduces the weight of an older report exponentially. Ridge applies the released physics-informed supervised correction. Each feeds the same exact tile and gain allocator, the same normalized 64-element budget and the same per-command cost cap. The controller updates continuously, with the released three-tick command delay. A message deadline starts when the alert is released with the update pipeline already operating.
4. The recorded outcome is whether both A and B decode and authenticate C's alert before the deadline. A frame may span more than one SUMO tick. Both policies share the same per-chip noise draws at the same physical time. The received bytes, expected signer, message context and application age are checked. This experiment models optical forward traffic and radio pilot feedback.

## How we compare

The released SNR threshold and optimizer are used across policies. The original normalized SNR is mapped directly to chip decision SNR for the reference run, an uncalibrated transfer assumption. The receiver model uses hard decisions, known chip timing, independent Gaussian noise and strict preamble/body checks. Corrupted headers are decoded through the original DAOWS header codec. The expected score for the validation grid assumes ideal protected-header recovery, and the held-out analysis separately reports outcomes with actual coded header and payload decoding.

The settings previously reported in the STAR-RIS repository give the locked comparison. The second comparison allows both method families to select a guard margin on separate validation drives under the original reference mean cost allowance. The age-weighted rule also selects its decay time on validation. Both methods are then locked on the held-out drives. The fresh daylight confirmation uses the stronger originally published rule in the locked-settings analysis and the common validation selections in the matched analysis. A pilot-hidden ridge fit checks whether a gain comes from pilot information. We resample whole seed groups for the paired intervals. All results refer to modeled panel resource cost.

The reference radio model implements selected 10 MHz 802.11p timing and shared backoff without automatic acknowledgements. The native OMNeT++/Veins program is a different implementation. The local model and limitations are described in [radio/README.md](radio/README.md). Open issues for external validation include the physical panel's calibrated waveform response, the optical channel's SNR at the chip rate, interference in the real radio channel, and device interoperability. The source standards are [IEEE 802.15.7-2018](https://standards.ieee.org/ieee/802.15.7/6820/) and [IEEE 1609.2-2022](https://standards.ieee.org/ieee/1609.2/10258/). The selected framing and SignedData implementations come from the [DAOWS communication profile](https://github.com/joy-dutta/DAOWS/blob/main/docs/communication-profile.md).

## Which directions did we test?

| Direction | What the experiment models |
| --- | --- |
| C → panel → A | The panel reflects C's optical alert to A. |
| C → panel → B | The panel transmits the same optical alert to B. |
| A and B → roadside controller | Each receiver returns signed pilot reports over modeled RF. |
| A → C, B → C, and A ↔ B | These vehicle-to-vehicle paths are outside the experiment. |

Joint delivery means both A and B verify C's alert within the deadline. RF supplies pilot feedback to the controller. It provides no alert fallback in this setup.

## Files

| File | What it does |
| --- | --- |
| [run_trial.py](run_trial.py) | Selects methods on validation drives and replays the held-out alerts. |
| [trial_data.py](trial_data.py) | Loads the saved SUMO drives and supplies radio reports that have arrived and verified. |
| [trial_wire.py](trial_wire.py), [standards_framing.py](standards_framing.py) and [daows_parts](daows_parts/README.md) | Build and verify the signed messages, and encode the optical frame. |
| [optical_channel.py](optical_channel.py) | Models chip errors and checks frame decoding. |
| [trial_score.py](trial_score.py) | Applies the exact allocator and computes per-alert outcomes and paired intervals. |
| [radio](radio/README.md) | Models RF access, frame timing and report delivery. |
| [wire_timing.json](wire_timing.json) | Records the signing and verification timing allowances used for reproduction. |
| [verify_trial.py](verify_trial.py) | Recounts the saved outcomes against the summary tables. |
