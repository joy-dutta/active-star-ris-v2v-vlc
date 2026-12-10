# Follow the headlamp beam

A small change in vehicle heading can move a roadside panel from the bright part of a headlamp beam toward its edge. We use measured beam shapes to represent that change in the optical model. [Held-out angle checks](../../results/headlamp_checks/README.md)

[umtri_2019_led_low_beam.csv](umtri_2019_led_low_beam.csv) transcribes three LED percentile columns from Table 2 of the UMTRI report. The model divides each curve by its own on-axis value so we can compare relative light intensity across angles. The RMS modulation at 5 MHz is supplied separately as a model input. [UMTRI-2019-5](https://hdl.handle.net/2027.42/154777)
