# Follow the paper equations

Car C’s two headlamps send light to the roadside panel. The panel reflects the light toward A and transmits it toward B. We calculate the light on each hop, work out the tile count each receiver needs, and then choose settings that let both cars share one panel.

The equation and algorithm numbers follow the current manuscript PDF. The accompanying paper gives the full derivations and parameter definitions. In the equations, $k$ identifies the reflection branch $r$ for A or the transmission branch $t$ for B. The indices $i$ and $m$ identify a headlamp and a tile, respectively.

## From the cars to the optical links

**Light delivered by the tiles:**

For receiver $k$, add the light contributions from both headlamps and all tiles assigned to that receiver. Each contribution includes the incoming gain, the tile amplification and the outgoing gain. **Eq. (4)**

$$
H_k = \sum_{i=1}^{2}\sum_{m\in\mathcal{M}_k}
\beta_{k,m} h_{as_{i,m}} h_{sk,m}
$$

**Headlamp to tile:**

This gain describes how much light reaches tile $m$ from headlamp $i$. It depends on the tile aperture $D_s$, beam divergence $\varphi_{\mathrm{div}}$, geometry and atmospheric extinction $c$. **Eq. (9)**

$$
h_{as_{i,m}} =
\frac{1}{2}\left(\frac{D_s}{\varphi_{\mathrm{div}}}\right)^2
\frac{d_{as}^{(1+\Delta\delta)/\rho}}
     {L_{as_{i,m}}^{2+(1+\Delta\delta)/\rho}}
\exp\left(-\frac{z_{as_{i,m}}}{2\rho L_{as_{i,m}}}\right)
\exp(-cL_{as_{i,m}})
$$

**Tile to receiver:**

This gain describes the second hop, from the tile to receiver $k$. The aperture $D_k$ belongs to the receiver. **Eq. (10)**

$$
h_{sk,m} =
\frac{1}{2}\left(\frac{D_k}{\varphi_{\mathrm{div}}}\right)^2
\frac{d_{sk}^{(1+\Delta\delta)/\rho}}
     {L_{sk,m}^{2+(1+\Delta\delta)/\rho}}
\exp\left(-\frac{z_{sk,m}}{2\rho L_{sk,m}}\right)
\exp(-cL_{sk,m})
$$

**Distances and headlamp offsets:**

Each hop length comes from its longitudinal, lateral and vertical offsets, denoted by $d$, $y$ and $z$. The two signs in the headlamp offset place the lamps on opposite sides of C. The manuscript uses vehicle width $w_v$ and height $h_v$ for these offsets. The lines below follow **Eqs. (11), (12) and (13)** in order.

$$
\begin{aligned}
L_{as_{i,m}} &= \sqrt{d_{as}^2 + y_{as_{i,m}}^2 + z_{as_{i,m}}^2},\\
L_{sk,m} &= \sqrt{d_{sk}^2 + y_{sk,m}^2 + z_{sk,m}^2},\\
y_{as_{i,m}} &= y_{as} \pm \frac{w_v}{2},\qquad
z_{as_{i,m}} = z_{as} + h_v.
\end{aligned}
$$

## Sizing one link

**Rate at a given signal quality:**

The paper uses a high-SNR capacity approximation for intensity modulation and direct detection. It converts the receiver’s electrical signal-to-noise ratio $\gamma_k$ and bandwidth $B$ into a capacity estimate. The same expression is used for each branch during allocation. **Eqs. (19) and (36)**

$$
C_k \approx \frac{B}{2\ln(2)}
\ln\left(1+\frac{\exp(1)\gamma_k}{2\pi}\right)
$$

**Signal and noise across individual tiles:**

The useful signal uses the combined gain $H_k$. The denominator adds independent amplifier noise from the assigned tiles and the receiver noise variance $\sigma_k^2$. Here $P_t$ is transmit power, $\sigma_s^2$ is one tile’s input noise variance, and $\xi_{\mathrm{sys}}$ is the aggregate conversion factor defined in Eq. (3). **Eq. (20)**

$$
\gamma_k =
\frac{\xi_{\mathrm{sys}}^2 P_t H_k^2}
{\sigma_s^2\displaystyle\sum_{m\in\mathcal{M}_k}
 \beta_{k,m}^2 h_{sk,m}^2 + \sigma_k^2}
$$

**Signal and noise for a compact group of tiles:**

When neighboring tiles see similar optical gains, we use $h_{as_{i,m}}\approx\bar h_{as_i}$ and $h_{sk,m}\approx\bar h_{sk}$ from Eq. (14). With one amplification gain $\beta_k$ for the branch, the two-hop coefficient $\bar h_k$ combines both lamps. The expressions below show that coefficient, the combined gain and the resulting SNR. **Eqs. (16), (17) and (21)**

$$
\bar h_k = \sum_{i=1}^{2}\bar h_{as_i}\bar h_{sk},
\qquad H_k \approx M_k\beta_k\bar h_k
$$

$$
\gamma_k =
\frac{\xi_{\mathrm{sys}}^2 P_t M_k^2\beta_k^2\bar h_k^2}
     {M_k\beta_k^2\bar h_{sk}^{\,2}\sigma_s^2+\sigma_k^2}
$$

**What changes as we add tiles:**

The coefficients below group the useful signal, one tile’s noise contribution and the receiver noise, respectively. The useful contributions add before their sum is squared in the SNR. The independent tile noise variances add in the denominator. **Eqs. (22)–(25)**

$$
\begin{aligned}
A_k &= \xi_{\mathrm{sys}}^2 P_t \beta_k^2 \bar h_k^2,\\
B_k &= \beta_k^2\bar h_{sk}^{\,2}\sigma_s^2,\\
D_k &= \sigma_k^2,\\
\gamma_k &= \frac{A_k M_k^2}{B_k M_k + D_k}.
\end{aligned}
$$

The ideal passive reference uses unity gain and zero amplifier noise.

**Signal quality required by the target:**

We turn the requested rate $C_{\mathrm{target}}$ into a minimum SNR. The branch must then satisfy $\gamma_k\geq\gamma_{\mathrm{req}}$. **Eqs. (26) and (27)**

$$
\gamma_{\mathrm{req}} =
\frac{2\pi}{\exp(1)}
\left[\exp\left(\frac{2C_{\mathrm{target}}\ln(2)}{B}\right)-1\right]
$$

**Fewest tiles that meet the target at a fixed gain:**

Substituting the compact SNR gives a quadratic inequality in the tile count. For a usable link with a positive target, we round up the positive root to obtain the smallest whole number of tiles. A blocked link with a positive target is infeasible. **Eqs. (28) and (30)**

$$
A_k M_k^2 - \gamma_{\mathrm{req}} B_k M_k - \gamma_{\mathrm{req}} D_k \geq 0
$$

$$
M_{k,\mathrm{req}} =
\left\lceil
\frac{\gamma_{\mathrm{req}}B_k +
\sqrt{\gamma_{\mathrm{req}}^2 B_k^2 + 4A_k\gamma_{\mathrm{req}}D_k}}
{2 A_k}
\right\rceil
$$

## Choosing both settings

**One panel serves both cars:**

The total tile count must fit the available panel. Because changing the gain affects both useful signal and amplifier noise, we write the SNR with gain as an explicit input. **Eqs. (31) and (32)**

$$
M_r+M_t\leq M_{\max}, \qquad
\gamma_k(M_k,\beta_k)
= \frac{A_k(\beta_k) M_k^2}{B_k(\beta_k) M_k + D_k}
$$

**Cost of a setting:**

The paper assigns a weight to the fraction of the panel used and another to the amplification above unity gain. The result is a modeled resource score. **Eqs. (37) and (38)**

$$
J_k(M_k,\beta_k) =
\omega_M\frac{M_k}{M_{\max}} +
\omega_\beta\frac{\beta_k-1}{\beta_{\max}-1},
\qquad \omega_M+\omega_\beta=1
$$

**Joint objective and limits:**

We minimize the sum of the two resource scores while meeting both receiver targets. The tile counts must be whole numbers and the gains must come from the allowed set. The five lines below correspond to **Eqs. (39a)–(39e)**.

$$
\begin{aligned}
\min_{M_r,M_t,\beta_r,\beta_t}\quad &
\sum_{k\in\{r,t\}} J_k(M_k,\beta_k)\\
\text{subject to}\quad &
C_k(M_k,\beta_k)\geq C_{\mathrm{target},k}, \quad k\in\{r,t\},\\
& M_r + M_t \leq M_{\max},\\
& M_k\in\mathbb{Z}_{+}, \quad k\in\{r,t\},\\
& \beta_k\in\mathcal{B}=\{1,2,\ldots,\beta_{\max}\},\quad k\in\{r,t\}.
\end{aligned}
$$

**Sizing at each candidate gain:**

We apply the same positive-root rule to each branch’s own target and gain. A pair of gains is feasible when the two required counts fit the panel. **Eqs. (40) and (43)**

$$
M_{k,\mathrm{req}}(\beta_k) =
\left\lceil
\frac{\gamma_{\mathrm{req},k}B_k(\beta_k) +
\sqrt{\gamma_{\mathrm{req},k}^{2} B_k^{2}(\beta_k)
+ 4 A_k(\beta_k)\gamma_{\mathrm{req},k}D_k}}
{2 A_k(\beta_k)}
\right\rceil
$$

$$
M_{r,\mathrm{req}} + M_{t,\mathrm{req}}\leq M_{\max}
$$

### Algorithm 1. Exact STAR-RIS configuration optimization

The roadside controller uses **Algorithm 1** to choose the tile counts and gains for A and B together.

1. For each allowed gain, calculate the minimum tile count for each receiver using Eq. (40).
2. Try each pair of gains and keep the pairs whose required counts fit the shared panel using Eq. (43).
3. Score each feasible setting with the sum of the two costs in Eq. (37). Return the setting with the lowest score, or report infeasibility if no pair fits.

At fixed gains, adding tiles beyond the required counts cannot reduce the modeled cost. The search therefore needs only the minimum counts for each pair of gains.

## Extending the model to moving vehicles

The moving-vehicle optical replay evaluates individual tiles using measured headlamp beam shapes, modeled steering, aperture projection and the two hop distances. It checks blockage and amplifier noise to find the launch intensity needed for both links. A separate sensitivity check varies the correlation between tile noise terms. The reconstructed launch is specified in W/sr RMS per headlamp.

The timed packet replay uses a normalized optical model. Its learner estimates how far the nominal probe SNR is from the simulated reference at the time the panel setting takes effect. For each path $k$ and update $i$ with positive SNR in both models, the training target is **Eq. (41)**.

$$
e_{k,i} = \ln\!\left(\frac{\gamma_{k,i}^{\mathrm{ref}}}
{\gamma_{k,i}^{\mathrm{nom}}}\right).
$$

Supervised ridge regression uses the forecast geometry, estimated receiver background, and recent pilot information to predict $\widehat e_{k,i}$. The prediction and the operating margin $\delta_{\mathrm{op}}$ chosen on validation drives scale the useful-signal coefficient in **Eq. (42)**.

$$
\begin{aligned}
s_{k,i} &= \operatorname{clip}(\widehat e_{k,i}+\delta_{\mathrm{op}},-8,8),\\
\widehat A_{k,i}(\beta_k) &= A_k(\beta_k)\exp(s_{k,i}).
\end{aligned}
$$

In the daylight replay, the sun and shadow model first adjusts the receiver noise. The corrected link estimates then go into the same exact optimizer in Algorithm 1. [Daylight estimate](../sumo_poc/compact_signalized/glare_estimates.py) · [Signed-alert results](../results/signed_optical_alerts/README.md)

## Where to read and check each step

| Paper expression or method | Where to read and check it |
| --- | --- |
| Optical gains and offsets for the two hops, Eqs. (9)–(13) | `hop` in [paper_dimensioning.py](../sumo_poc/paper_dimensioning.py) evaluates the aligned-link law. `verify_hop` in [equation_checks.py](../sumo_poc/equation_checks.py) checks 100 transmitter-hop and 100 receiver-hop cases. |
| Combined gain and electrical SNR, Eqs. (4), (16)–(17), (20)–(25) and (32) | `explicit_rate` in [paper_dimensioning.py](../sumo_poc/paper_dimensioning.py) sums the contributions of the individual tiles under a common branch gain. `snr` in [optics.py](../sumo_poc/optics.py) evaluates the uniform-element form. |
| Capacity and required SNR, Eqs. (19), (26) and (36) | `rate_mbps` and `required_snr` in [optics.py](../sumo_poc/optics.py) evaluate the capacity approximation and its inverse. |
| Minimum count at a given gain, Eqs. (28), (30) and (40) | `required_elements` in [optics.py](../sumo_poc/optics.py) evaluates the closed-form rule. `direct_integer_search` in [paper_dimensioning.py](../sumo_poc/paper_dimensioning.py) checks it against a direct search. [The 504 cases](../results/analytical_design/closed_form_counts.csv) |
| Shared panel and exact choice, Eqs. (31), (37)–(38), (39a)–(39e), (43) and Algorithm 1 | `action_cost` and `optimize` in [optics.py](../sumo_poc/optics.py) score and select the feasible setting. `verify_allocator` in [equation_checks.py](../sumo_poc/equation_checks.py) independently checks all allowed settings in 120 small-panel cases. |
| Per-tile optical replay | `launch_at_threshold` in [optical_rays.py](../sumo_poc/optical_rays.py) computes the light level required at the source. [Signalized replay](../sumo_poc/compact_signalized/study_optics.py) · [Optical results](../results/signalized_corner/README.md) |
| Pilot-aided correction, Eqs. (41)–(42) | [validation_estimation.py](../sumo_poc/validation_estimation.py) defines the features and fit. [glare_control.py](../sumo_poc/compact_signalized/glare_control.py) compares estimates under the same exact allocator, pilot schedule and packet deadline. |

Start with `python reproduce.py sizing --output runs/sizing_01` to run the numerical checks. [Reproduction guide](reproduction.md)
