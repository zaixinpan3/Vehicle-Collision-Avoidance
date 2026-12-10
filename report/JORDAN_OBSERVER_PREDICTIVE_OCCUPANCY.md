# Predictive occupancy with four conditioned Jordan moments

The four-moment observer produced strictly nested one-second forecast rectangles inside the high-gain observer (HGO) rectangles on 258 of 953 matched forecasts. All 258 occurred on the two faster moving targets, starting more than a second after acquisition. Holding the affine decoder and parameter cells fixed and disabling the cell's hyperplane projection changed none of these final rectangles. These observations distinguish the performance of the complete observer from the effect attributable to exact conditioning.

## Matched target replay

Run `addpath('scripts'); t=benchmarkObserverOccupancy();` in MATLAB. For the historical comparisons, place the same benchmark in the scripts directory of each checkout. The HGO revision was `e18624a8b56e0a50e6fe48be2bf2b093f7c34b72` and the preceding four-moment revision was `b8d7937ece6b1f4f541159ad2f31a9f8d7607cf9`. For the conditioning ablation, return the unconditional center and radius from `cellDisks` immediately after computing them. This preserves the parameter-consistency test, cubic-root selection, interval bounds and independent radar constraint.

The benchmark uses fixed, known ego axes, an 80 Hz sensor period, three seconds per encounter, a 0.02 m radar error disk and identical bounded noise drawn with seed 20261104. Body heading is supplied below 1 m/s. The target prediction and rectangle-envelope routines are identical in the compared revisions. Each initialized sample produces a fresh rectangle predicting the physical footprint one second ahead. The area ratio divides its area by that of the physical target rectangle. Unavailable forecasts are excluded from paired comparisons.

| Admission motion | Paired forecasts | Mean area ratio, HGO | Previous four moments | Conditioned four moments | HGO / conditioned area ratios at age 0.5 s |
|---|---:|---:|---:|---:|---:|
| Straight cruise, 15 m/s | 238 | 7.489 | 6.959 | 6.931 | 12.448 / 12.488 |
| Braking turn, 15 m/s, −0.6 m/s², sideslip 0.01 rad | 238 | 7.615 | 7.174 | 7.136 | 11.937 / 12.056 |
| Braking to rest, 2 m/s, −2 m/s², sideslip −0.012 rad | 237 | 1.775 | 1.774 | 1.774 | 2.605 / 2.717 |
| Initially stationary | 240 | 1.256 | 1.256 | 1.256 | 1.188 / 1.188 |

For containment, project all four corners of each reported box on the axes of the other and compare the extents with its half-lengths, using a tolerance of $10^{-8}$ m in each direction. Test both inclusions. For area equality use a tolerance of $10^{-9}$ in the dimensionless ratio.

| Comparison of conditioned forecast with reference | Strict subset | Equal | Strict superset | Neither contains the other |
|---|---:|---:|---:|---:|
| HGO | 258 | 440 | 0 | 255 |
| Previous four moments | 115 | 828 | 0 | 10 |
| Same affine decoder with unconditional cell disks | 0 | 953 | 0 | 0 |

The conditioned forecast had smaller area than the HGO forecast on 373 samples and larger area on 140. The first strict inclusions on straight cruise and the braking turn occurred at acquisition ages 1.3500 s and 1.3875 s. At age 2 s the respective area ratios were 2.076 and 2.681, compared with 3.159 and 3.525 for HGO. All four true future corners lay inside every available conditioned forecast. The smallest sampled margin to a box face was 0.0086 m. These are checks at the forecast endpoints on the sampled trajectories.

In a warmed, single-computational-thread MATLAB repeat, the mean / maximum measured target-update and forecast times over the 953 paired outputs were 0.34 / 8.54 ms for HGO and 1.25 / 11.87 ms for the conditioned observer. The preceding decoder measured 0.47 / 9.80 ms. All fit the 12.5 ms sample period in this replay. Timing depends on the host and workload.

## Raw-sensor closed loop and ego proxy

Use `runJointOutputFeedbackScenario(Scenarios=["stoppedLead","trafficHeadOn"],Speeds=15,Frames=200,RandomSeed=20261104)` with the standard CasADi/IPOPT controller. Use the same forecast-recording diagnostics in the HGO checkout. Each controller applies its own commands, so these are matched scenario settings with different subsequent sensor streams. The ratios use decision times exposing explicit one-second forecast boxes. Each variant completed 200 holds of 50 ms in each scenario.

| Scenario | Proxy / target observer | Decisions with boxes | Mean area ratio | Minimum replay clearance (m) | Mean / maximum controller call (ms) |
|---|---|---:|---:|---:|---:|
| Stopped lead | Original HGO | 113 | 1.507 | 0.187 | 8.8 / 89.0 |
| Stopped lead | Motion-corrected / conditioned | 113 | 1.304 | 0.166 | 13.5 / 67.2 |
| Stopped lead | Box midpoint / conditioned | 113 | 1.280 | 0.163 | 14.1 / 74.5 |
| Head-on | Original HGO | 63 | 6.674 | 1.172 | 4.5 / 38.9 |
| Head-on | Motion-corrected / conditioned | 62 | 4.412 | 0.752 | 8.4 / 45.1 |
| Head-on | Box midpoint / conditioned | 63 | 4.256 | 0.743 | 8.1 / 49.9 |

The minimum represented gap lower bound, when available, was 0.10 m for all six runs. With the adopted ego proxy the one-second area ratios in these scenarios matched the preceding four-moment implementation to the displayed precision. The midpoint minimizes the Euclidean disk around the instantaneous velocity box and yielded smaller mean forecast areas here. Its longitudinal speed error on the independent unknown-initial-cruise regression was 1.399 m/s against the existing 0.5 m/s acceptance threshold. The motion-corrected proxy passed that regression and remains the default.

The fixed-parameter disk is an exact projection of the mathematical ellipsoid section. The sampled controller combines parameter cells, marginal disks and other physical constraints. Set inclusion against HGO varies with the trajectory and acquisition age. Full-domain ordering, hardware timing bounds and closed-loop safety require separate evidence.

## Decoder cost and failed continuation in the December 9 controller

The December 3 controller completed 39 of 39 encounters with mean and peak call times of 4.001 and 45.085 ms. The December 9 controller completed 36 of 39 with mean and peak times of 10.505 and 278.945 ms. These are archived, prewarmed PC campaigns. The newer controller attempted 11,771 candidate validations in 5,004 successful active continuation calls. Six of those calls invoked IPOPT. The two campaigns used the same seed and scenario settings. Their closed-loop trajectories can differ.

### Same-input decoder comparison

The isolated experiment used MATLAB R2026a on a Ryzen 7 7800X3D with one MATLAB computational thread. The input set contains 953 decoder calls from the matched observer replay above and ten from three saved refusal frames. The x86 MATLAB Coder MEX evaluates the stock four-moment decoder. A separate MATLAB variant hoists cell-invariant algebra and exits the cell loop once the union attains its parent bounds.

| Computation | Stock MATLAB | Isolated variant | Agreement on these inputs |
|---|---:|---:|---|
| One decode, median of six batch means | 0.869 ms | 0.715 ms, hoisted MATLAB | All outputs identical on 963/963 |
| One decode, median of six batch means | 0.875 ms | 0.040 ms, native MEX | All point estimates identical, largest absolute bound discrepancy 7.11 × 10⁻¹⁵ |
| Full controller call, 20 active snapshots | 28.46 ms | 25.45 ms, native decoder only | Identical commanded steering and longitudinal input in every pair |

The full-call statistic is the mean of six-repeat per-snapshot medians, with method order alternated. The 20 active snapshots come from 27 saved raw-sensor calls in the 8 m/s head-on, hard-braking and crossing encounters (seed 20261107). Both paths used the same prior controller state, observations, reference, CasADi/IPOPT backend and acceptance rules. Suppressing the parameter-cell union yielded 0.185 ms per decode but changed 674 of 963 uncertainty certificates. In a separate recursive observer replay it changed 125 of 953 one-second forecast rectangles. This ablation changes the input to the controller.

### Why the worst call entered a search

At the two reproducible 8 m/s continuation refusals, the observer identified a stopped target and reported a 0.02828 m position radius. The target footprint carried root-position padding. The companion center range represented displacement from the estimated root and had effectively zero width before the coordinate change. The whole-footprint compatibility check passed. The subsequent center-range intersection failed at every forecast node, including time zero. The largest axis gap at the first node was 3.44 mm for hard braking and 8.80 mm for traffic braking, after the ego-frame uncertainty had been included.

A diagnostic added the recorded position radius to the fresh center-box half-widths at this intersection only. It kept the original frozen state, measurements, footprint, solver and budget tests. This isolates the consequence of the missing origin allowance at this gate. It does not certify the stored historical center enclosure or establish inclusion for the full controller.

| Frozen call, original solve deadlines | Compatible nodes, stock / diagnostic | Decisions returned out of six, stock / diagnostic | Median full call, stock / diagnostic |
|---|---:|---:|---:|
| Hard-braking lead, original campaign peak | 0/201 → 201/201 | 0 → 6 | 336.9 → 37.0 ms |
| Traffic braking lead | 0/211 → 211/211 | 0 → 0 | 262.3 → 261.6 ms |

The first diagnostic accepted the shifted controls with zero deficit. In the second, the shifted trajectory reached the budget check, which recomputed a deficit of 0.00023537 m·s against zero remaining budget. This quantity bounds the deficit calculated by the verifier. The third saved refusal, braking lead at admission, returned a command with either decoder in all six paired repeats. The original 278.945 ms peak and the frozen-call medians measure different executions. The diagnostic results cover frozen calls. The simulated ego tube still omits a nonlinear remainder, so sampled agreement alone cannot justify unconditional certificate reuse.
