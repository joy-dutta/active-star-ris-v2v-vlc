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
- **RF feedback.** The native OMNeT++/Veins runtime was unavailable. We ran the transparent [802.11p-profile event model](../../experiments/signed_optical_alerts/radio/README.md), including actual report length, OFDM airtime, two-reporter shared contention, background load, collisions and report availability before control selection. It models RF feedback from both cars to the controller, with the optical sounding observation retaining the released 1 ms measurement model.
- **Scope.** These runs use the released normalized optical model. The transfer to chip SNR uses a simulation assumption that needs calibration against an active STAR-RIS. Panel cost is the normalized tile-and-gain objective. The results support a standards-based simulation of forward optical delivery with RF feedback. Hardware interoperability, actual RF reliability at the site, and full duplex optical operation remain open tests.

## Evidence files

- [Reference daylight](reference_daylight/summary.csv) · [Paired intervals](reference_daylight/paired_intervals.csv) · [Radio feedback counts](reference_daylight/radio_feedback.csv)
- [Three motion cases](reference_motion/summary.csv) · [Paired intervals](reference_motion/paired_intervals.csv)
- [Radio-load sensitivity](loaded_daylight/summary.csv) · [Paired intervals](loaded_daylight/paired_intervals.csv)
- [Lower chip SNR sensitivity](lower_chip_snr/summary.csv) · [Paired intervals](lower_chip_snr/paired_intervals.csv)

The [run guide](../../docs/reproduction.md#run-the-signed-alert-experiment) gives the commands. The saved records passed [the recount](../../experiments/signed_optical_alerts/verify_trial.py), including pair membership, exact authenticated delivery counts, cost, and traceable radio report losses.
