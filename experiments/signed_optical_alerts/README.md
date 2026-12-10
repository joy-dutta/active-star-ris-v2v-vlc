# Signed optical alerts with RF pilot feedback

This experiment uses the archived SUMO drives and normalized optical controller from STAR-RIS release `7efdcfa`. It checks how the pilot correction performs when C sends a framed, authenticated optical message and the receivers send signed optical pilot reports back to the roadside controller.

See [the results and saved records](../../results/signed_optical_alerts/README.md) or [run the experiment](../../docs/reproduction.md#run-the-signed-alert-experiment).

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
