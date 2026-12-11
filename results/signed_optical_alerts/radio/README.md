# Radio feedback for the local STAR-RIS trial

The application offers a signed pilot report from A or B only after that car obtains a usable optical pilot reading. A report can enter the radio queue after optical reception and local preparation. The roadside controller can use it only after radio delivery and the signature check.

The Python radio model follows a declared subset of the settings from the [DAOWS communication profile](https://github.com/joy-dutta/DAOWS/blob/72702e98f9719212d022102d12145191ad12d58b/docs/communication-profile.md) and its [Study adapter](https://github.com/joy-dutta/DAOWS/blob/main/native/study/Study.cc). The same model and stochastic streams apply to both allocation methods. These are simulation inputs for the trial.

| Setting | Local trial |
| --- | --- |
| PHY | Fixed channel at 5.890 GHz, 10 MHz OFDM at 6 Mb/s and 20 mW. Airtime includes a 40 μs preamble and SIGNAL field, 16 service bits, 6 tail bits, padding to 48 data bits per 8 μs symbol, 16 transport bytes and 34 MAC/FCS bytes in addition to each actual signed report. |
| Shared access | Both reporters and the background sender share one carrier-sense domain. A 13 μs slot, 32 μs SIFS, AIFSN of 3 and initial contention window 0–7 follow the selected priority-5 (AC_VI) timing. A station draws a backoff for each new offer. Busy periods freeze competing countdowns and reset the required idle interval. |
| Collisions | Frames that begin in the same contention slot fail together. Broadcast has no MAC acknowledgement or retry. |
| Propagation and reception | Isotropic free-space loss with exponent 2 and a −98 dBm noise floor. The simplified receiver requires a fixed 10 dB SNR. An explicit extra attenuation can support sensitivity runs. The default assigns no extra RF loss to the building or bus. |
| Traffic | The reference has only A and B report offers. The loaded case adds one carrier-sensed station offering a Poisson process at 300 packets/s with 300-byte payloads, as in the selected DAOWS load case. Instead of DAOWS's continuous traffic profile, each STAR-RIS pilot opportunity draws a fresh realization with a 12 ms background preroll and a 100 ms RF access horizon. |
| Time and scope | The returned time includes queueing, airtime and one-way propagation. The calling application adds signature verification time. The local model omits channel switching, capture, hidden stations, calibrated fading, receiver waveform decoding and traffic coupling between separate optical pilot opportunities. |

The transport runs as a Python event model, using the archived SUMO vehicle geometry. This study uses the Python radio model in place of native OMNeT++/Veins. These results describe the selected simulated radio profile. A native stack replay and site-specific propagation remain separate validation steps.

The timing terms are described in the [primary Veins EDCA implementation paper](https://www.ccs-labs.org/bib/eckhoff2012multichannel/eckhoff2012multichannel.pdf), and the selected priority mapping is visible in the [release source](https://github.com/sommer/veins/blob/veins-5.3.1/src/veins/modules/mac/ieee80211p/Mac1609_4.cc).
