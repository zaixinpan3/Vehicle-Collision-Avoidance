# Predictive occupancy with four conditioned Jordan moments

This report records the experiments that led to the [unified covariant
high-gain observer](../ALGORITHM.md#one-high-gain-law-for-both-vehicles).
The earlier campaigns below used the observer versions available at the
time. The last section identifies the change to the current runtime.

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

## Center uncertainty and shifted-plan validation in the raw-sensor controller

The target center enclosure now includes the initial position disk at every forecast time, including a stopped target. The occupied rectangle already includes that disk. Both range-based release and measurement intersection use the corrected center enclosure. On a shifted plan, the controller can carry the accepted clearance deficit through the matching controls in the preceding joint coordinates when the measured successor restricts the old prediction. It checks changed controls, physical admissibility, the terminal continuation and both budget caps. For saved states with displacement-only center ranges, transfer ends before any hold whose geometry could have been skipped on the strength of that range.

The desktop MATLAB runtime dispatches the four-moment decoder and the three ego force-bound kernels to native MEX functions when available. The decoder uses the same MATLAB source for code generation and interpreted execution. A paired replay of 24 ego sensor blocks (96 readings) gave zero maximum absolute difference in the compared states, uncertainty generators and hold bounds. The selected observer, forecast, compact-controller and native-kernel tests passed (73 + 4).

The experiment used the same 13 encounters at 8, 15 and 20 m/s, seed 20261107, 400 holds per encounter, the default raw-sensor controller and CasADi/IPOPT. All 39 passed initial physical qualification, completed 20 seconds and showed positive clearance in independent plant replay. Across 15,600 calls, the mean was 7.931 ms, median 3.378 ms, 95th percentile 21.302 ms, 99th percentile 31.355 ms and maximum 66.238 ms. Five calls exceeded the 50 ms control period. All finished within 100 ms. Startup warmup took 27.0 s and was excluded from these times. The smallest replayed gap was 0.135 m in the 8 m/s traffic-braking encounter. The recorded common and per-label budget checks had zero violations at an audit tolerance of 1e-10.

| Encounter | 8 m/s mean / max (ms) | 15 m/s mean / max (ms) | 20 m/s mean / max (ms) |
|---|---:|---:|---:|
| stoppedLead | 30.96 / 66.24 | 6.55 / 36.30 | 5.34 / 37.97 |
| hardBrakingLead | 8.80 / 41.01 | 10.44 / 31.00 | 5.07 / 30.64 |
| brakingLead | 14.63 / 39.77 | 13.45 / 39.85 | 11.05 / 40.93 |
| headOn | 5.29 / 54.11 | 4.96 / 40.76 | 4.99 / 35.26 |
| acceleratingHeadOn | 5.11 / 27.14 | 4.92 / 42.39 | 4.91 / 36.88 |
| intersectionCrossing | 6.64 / 46.95 | 7.16 / 33.91 | 7.28 / 26.27 |
| crossing | 9.46 / 31.73 | 17.80 / 42.51 | 7.16 / 47.67 |
| turningCrossing | 9.14 / 30.67 | 6.50 / 25.30 | 6.22 / 29.40 |
| curvedHeadOn | 5.28 / 29.86 | 5.10 / 34.84 | 5.29 / 46.04 |
| curvedCrossing | 9.23 / 28.18 | 6.89 / 25.77 | 6.59 / 28.98 |
| trafficBrakingLead | 8.57 / 34.63 | 8.85 / 57.24 | 5.37 / 36.23 |
| trafficHeadOn | 4.95 / 26.92 | 4.72 / 33.01 | 4.70 / 33.20 |
| trafficCrossing | 6.99 / 44.17 | 6.36 / 25.95 | 6.60 / 29.22 |

The longest call occurred at 0.05 s, on admission of the stopped lead at 8 m/s. It took 66.238 ms, including one 27.131 ms IPOPT call, 9.585 ms of certificate replay, 6.465 ms of target forecasting and 4.626 ms of information update. Active-target calls averaged 15.654 ms across 5,854 frames. The December 3 reference averaged 8.254 ms across 5,461 active frames. Full calls to IPOPT totaled 35 here and 42 in that reference.

An independent restart loaded each earlier 8 m/s refusal directly from its saved controller state after the three-speed startup warmup. The hard-braking and traffic-braking continuations returned commands on their first replay in 66.24 and 47.77 ms. The braking-lead admission still refused after 187.44 ms on the first replay and returned a command in 40.45 ms on the second. A separate warmup trial with a private braking target also produced a first-replay refusal. The 66.238 ms campaign maximum applies to the sequential closed-loop experiment. Restarting from a saved admission state follows a different timing path.

By the separate driving-quality criteria, 34 encounters kept the ego footprint on the road at all hold ends, 31 recovered cruise throughout the final second and 30 met both. The immediately preceding campaign met both in 29 runs and the December 3 reference in 37. The 8 m/s stopped-lead encounter regressed on this measure. It retained the shifted joint plan on 219 frames, left the road at 322 hold ends and ended at 0.56 m/s. The preceding run of the same case ended at 8.00 m/s. The mean time for this encounter rose to 30.956 ms. These results measure sampled closed-loop behavior and desktop latency. The ego-tube nonlinear remainder and a hardware execution-time bound remain unverified.

## Which decision changed the stopped-lead encounter?

The immediately preceding controller (555136b) and the repaired controller (1ccf287) were replayed at 8 m/s with seed 20261107. Their first 26 commands each reproduced their respective archived trace. Across versions the largest absolute command-component difference through frame 17 was 7.05e-9 or less. At frame 18 (0.85 s) both controllers had zero remaining deficit budget. The selected longitudinal commands were 0.90725 and 0.21211, respectively. These are dimensionless actuator inputs.

The following comparisons use the **same frame-18 measurements, previously applied command, control history and nominal CLF forecast** from the repaired controller. Both plans contain 100 holds of 0.05 s. The fresh observer enclosure and the preceding joint prediction restricted by those measurements provide two numerical representations at this same decision time. The table reports independent full-plan replay, including terminal membership. The secondary cost uses the implementation's normalized input weights and factor of one half.

| Candidate | Clearance deficit (m·s) | Terminal, fresh enclosure | Terminal, restricted preceding prediction | Nominal input cost |
|---|---:|---|---|---:|
| Retained suffix selected by 1ccf287 | 0 | Failed, residual 1.52666 | Passed | 0.224553 |
| Repair selected by 555136b | 0 | Passed | Passed | 0.296239 |
| Convex combination of controls, 75% repair and 25% retained | 0 | Passed | Passed | 0.197931 |

The preceding version invoked IPOPT once and took one iteration to repair the suffix. The repaired controller accepted the restriction of the preceding prediction and made zero IPOPT calls on this frame. Replaying the same decision with the new code and temporarily withholding the inherited witness from the feasibility search reproduced the old repair to a maximum input-component difference of 3.49e-8 in four trials. The lower-cost convex combination was also replayed against the nonlinear dynamics and both budget caps. Its feasibility follows from those checks, independently of how the candidate was generated.

In a second experiment, each run restored the identical controller state and sensor block at 0.85 s. Only the **entire plan committed at that update** was varied. From the following update onward the repaired controller ran normally on the resulting sensor measurements. Each treatment was run twice for the original 20-second encounter. All six runs completed without sampled collision or a recorded common-budget violation. Hold-end road containment uses the complete vehicle footprint. Cruise recovery uses the original final-second path, heading, speed, lateral velocity and yaw-rate criteria.

| Plan committed at frame 18 | Minimum replayed gap (m), two runs | Hold ends outside the road (out of 400) | Final speed (m/s) | Cruise recovered |
|---|---|---|---|---|
| Retained suffix | 9.428, 9.431 | 322, 323 | 0.526, 0.544 | 0/2 |
| Repair | 1.200, 1.200 | 0, 0 | 7.994, 7.993 | 2/2 |
| 75% repair | 5.210, 4.779 | 155, 118 | 8.011, 7.998 | 2/2 |

The repaired controller could certify and generate the previously successful maneuver. Certificate inheritance changed when the feasibility search ran. The cost in the secondary objective also favored the retained suffix over the repair. Expanding the search produced an even lower input cost while allowing road departures. Open-loop extrapolation adds a further qualification. From the fresh root the repair predicted 52.02 m of peak lateral displacement if held for the full five seconds, compared with 7.90 m for the retained plan. Later feedback was essential to the repair's observed road containment. These single-encounter interventions isolate the decision at 0.85 s. They establish neither global optimality nor a road-recovery guarantee. Snapshot I/O and injected plans make these diagnostic runs unsuitable as latency benchmarks.

## Route recovery after a slow terminal handoff

When a shifted plan has zero horizon deficit in the current observer coordinates but fails its terminal check, the controller can try to repair the handoff before committing the previous-coordinate plan. This comparison applies when the vehicle starts above the low-speed regime and the prediction ends below it. If the repaired path departs from the guidance corridor, the existing lateral CLF correction can retain the longitudinal commands from the repair. The original cruise command forecast determines the intervention cost throughout. Accepting the correction requires a full nonlinear replay of its controls, including terminal membership and the inherited budgets. At equal zero deficit it must also cost less than the shifted controls. The previous-coordinate witness remains available if the comparison fails.

In the recorded 8 m/s stopped-lead encounter the first material command difference occurred at 0.85 s. One IPOPT iteration supplied a longitudinal input of 0.90725. The lateral correction selected a steering input of −0.16428 rad. The completed controller call took 63.053 ms and returned zero deficit and zero terminal residual. In the subsequent closed loop the minimum replayed clearance was 0.479 m. The smallest road margin at the 400 hold ends was 5.133 m, and cruise was recovered throughout the final second. The final speed was 7.9975 m/s. Two alternatives explain the independent road audit. Spreading the original longitudinal commands uniformly lowered the frozen-frame input cost, but one campaign run subsequently refused a continuation. Replacing the end of the repaired sequence with nominal inputs recovered final cruise in a separate run but left the road at 129 hold ends.

The full campaign used the same 13 encounters, three speeds, seed 20261107 and 400 holds per run as the preceding benchmark. The measured interval was the full raw-sensor controller call. Startup warmup took 30.117 s. All 39 runs passed initial physical qualification and completed with positive sampled clearance. The smallest gap was 0.135 m in the 8 m/s traffic-braking case. Recorded common and per-label budget caps had zero violations at a tolerance of 1e-10.

| Measure | Previous campaign | Revised controller |
|---|---:|---:|
| Complete, collision-free runs | 39/39 | 39/39 |
| Footprint on the road at every hold end | 34/39 | 35/39 |
| Cruise recovered throughout the final second | 31/39 | 32/39 |
| Both road containment and cruise recovery | 30/39 | 31/39 |
| Mean full call, 8 m/s stopped lead | 30.956 ms | 12.463 ms |
| Mean full call, all 15,600 calls | 7.931 ms | 8.833 ms |
| 99th percentile, all calls | 31.355 ms | 30.383 ms |
| Maximum full call | 66.238 ms | 78.328 ms |
| Calls exceeding 50 ms / 100 ms | 5 / 0 | 10 / 0 |

Only the 8 m/s stopped-lead case changed its combined pass/fail classification. In both campaigns the largest latency occurred when this target first entered planning at 0.05 s. The revised run recorded 35.745 ms inside IPOPT, 9.347 ms in certificate replay, 6.517 ms in target forecasting and 5.437 ms in information update on that call. Among the 28 encounters whose applied command components agreed within 1e-5 throughout, mean latency was 6.887 ms in the preceding campaign and 8.219 ms in this run. These timings include host variability. They quantify the observed peak and do not establish a worst-case execution-time bound.

A same-day rerun from the clean pre-change revision a8f8442 used the three-speed observer domain and a separate 8 m/s warmup. The stopped-lead case averaged 39.067 ms, peaked at 104.922 ms, ended at 0.524 m/s and left the road at 323 hold ends. The head-on control case averaged 6.427 ms and completed without contact. The new stopped-lead regression and four existing controller tests passed, including shifted zero deficit, terminal revalidation and transverse road recovery.

## December 11 tail latency of the raw-sensor controller

Pooling cruise and encounter calls obscures two different sources of latency. In the December 10 campaign, 9,954 of 15,600 calls had no active target. The full-call P99 was 30.383 ms, compared with 37.204 ms during an encounter and 33.533 ms on active continuations alone. Of the 57 continuations at or above their P99, 51 made no IPOPT call. These 57 averaged 3.4 nonlinear certificate replays and 18.71 ms inside replay. In contrast, the 78.328 ms maximum was the first admission of the 8 m/s stopped lead. One physical hypothesis, 32 control variables and 100 prediction holds led to four IPOPT iterations. The IPOPT call took 35.745 ms. The physical rollout kernel was already in cache on all 57 calls at or above the active P99. The cache flag does not measure construction of the frame-specific IPOPT problem.

A fixed-input experiment repeated three saved stopped-lead updates in rotation, after the standard private three-speed startup. The original controller returned the same commands and solver iteration counts on all 16 repetitions of each input. The first admission took 64.256 ms on the first repetition and a median of 47.629 ms over the following 15. The corresponding medians were 48.559 ms for the one-iteration terminal correction at 0.85 s and 28.124 ms for the continuation at 0.70 s that made no IPOPT call. These repetitions diagnose code paths. Recorded encounter inputs were excluded from production warmup.

Two MATLAB Coder kernels evaluate the four-moment prediction model and its radius along the requested times. The build evaluates the fixed Gamma integration weights in advance. At runtime each kernel uses the current measurements or forecast model, including the rest, unresolved and unbounded-parameter cases. The MATLAB functions supply the equations for both interpreted and generated execution. Run `buildNrmmObserverKernel` with `scripts` on the MATLAB path to build the optional kernels before simulation. The transition from the observer to the geometric constraints, the PCBF optimization and the terminal continuation use the existing mathematical definitions.

An additional private warmup exposed a failure in the compiled-forecast version before the terminal change. In the 15 m/s crossing, call 149 at 7.40 s returned no command in 177.874 ms. Calls 1 to 31 applied identical inputs in the ordinary and extra-warm campaigns. Call 32 selected different feasible cruise corrections. By call 149 their longitudinal positions differed by about 0.45 m. On the saved failing input, the restricted joint driving prefix had zero deficit and the terminal validator returned a positive residual of 0.007563 m. Three retries with a 100 ms search budget and one with a 500 ms budget all refused a command. The 500 ms retry took 535.686 ms. The timing-dependent choice among feasible candidates can therefore change which future optimization problem is encountered.

When the entire shifted driving prefix passes and only terminal membership fails, the controller can test an earlier handoff in the restricted joint prediction. The candidate follows the existing continuation input subject to the ordinary actuator slew limits. Its full nonlinear trajectory must pass the existing domain, clearance, terminal and budget checks at zero deficit. The previously shifted plan is tested first. On the saved failure the earlier handoff was accepted with two certificate attempts and no IPOPT call. An independent plant replay restored the preceding physical state and sensor stream, then completed the remaining 252 holds. Minimum sampled clearance over the suffix was 0.416080 m. The first call took 59.371 ms and was the slowest on this suffix.

The following comparisons use 13 scenarios at 8, 15 and 20 m/s, seed 20261107, 400 requested holds per run and a 50 ms control period. P99 is the nearest rank of the pooled complete raw-sensor calls in the indicated population. A refused call contributes its full elapsed time. Startup, independent plant replay and the road audit are outside the timed call. Runs used MATLAB R2026a with a single computation thread on the Ryzen 7 7800X3D.

| Version and startup | Completed without sampled contact | All-call P99 (ms) | Active P99 (ms) | Continuation P99 (ms) | Maximum (ms) | Calls above 50 / 100 ms |
|---|---:|---:|---:|---:|---:|---:|
| Pre-change, Dec 10 | 39/39 | 30.383 | 37.204 | 33.533 | 78.328 | 10 / 0 |
| Pre-change, Dec 11 | 39/39 | 24.238 | 30.110 | 27.607 | 65.943 | 4 / 0 |
| Compiled forecast, ordinary startup | 39/39 | 22.853 | 27.807 | 25.374 | 60.313 | 5 / 0 |
| Compiled forecast, extra private startup, before the handoff fix | 38/39 | 22.853 | 27.751 | 24.595 | 177.874 | 6 / 1 |
| Compiled forecast and handoff fix, ordinary startup | 39/39 | 22.650 | 27.135 | 24.526 | 62.436 | 3 / 0 |
| Compiled forecast and handoff fix, extra private startup | 39/39 | 22.987 | 28.760 | 24.895 | 389.217 | 12 / 8 |

Both final runs completed 15,600 commands with minimum sampled clearance 0.134895 m. In each, 35/39 stayed on road, 32/39 recovered cruise and 31/39 met both criteria. In the standard run (26.158 s startup), the three calls above 50 ms were initial admissions. The maximum occurred at 0.05 s for the 8 m/s stopped lead. Four IPOPT iterations took 26.735 ms, candidate certification took 9.374 ms, target forecasting took 4.220 ms and sensor processing took 4.119 ms. The slowest active continuation took 49.742 ms. Of the 57 continuations at or above their P99, 53 made no IPOPT call. The same-day pre-change reference shared the host with an exploratory compilation for part of the run. The measured differences are descriptive.

The extra private preparation took 26.228 s followed by 1.676 s in the campaign startup in the same process. In the 15 m/s braking-lead run, eight consecutive calls (186–193) took 207.48–389.22 ms. All eight had one physical hypothesis and zero IPOPT attempts. On the 389.217 ms call at 9.25 s, sensor conditioning took 301.541 ms, target forecasting 40.829 ms and nonlinear certificate replay 23.311 ms. Standard startup gave 16.98 ms on the corresponding call, including 3.67, 2.11 and 7.39 ms in those stages. The two runs had identical preceding applied controls and raw sensor blocks through call 186. Starting at call 187 the applied inputs diverged. The extra-warm campaign therefore missed the 100 ms requirement despite its lower all-call P99 compared with the pre-change reference. Wall-time measurements alone do not identify the system-level cause of this burst.

The independent plant and the original input sequence reconstructed the sensor blocks through call 194. The replay reproduced both ego and target estimates to 1e-9. On 1,000 repetitions of the call-186 conditioning input with outputs checked, median / P99 / maximum elapsed time were 3.634 / 4.426 / 5.467 ms. A separate 32-repeat block ranged from 3.735 to 4.119 ms. The first subsequent execution at a different call site took 33.400 ms in the latter trial. These are conditioning times only. An instrumented 200-call closed-loop repeat followed different controls from call 64 and reached 101.300 ms on call 187. It is a separate diagnostic, excluded from the full-campaign statistics. No per-thread timing was recorded during the original 389.217 ms call.

In standard startup the slowest 57 continuations averaged 3.49 certificate attempts and 14.715 ms in certificate replay, down from 15.663 ms before the change. Target forecasting on those tails fell from 5.242 ms to 3.246 ms. Initial admission still requires live sensor data and may need a nonlinear correction before any active-target plan exists. On continuation the math permits inheriting a covered suffix. The current implementation often evaluates several candidates against that suffix. Sharing computations where the candidate controls, joint conditioning and certificate scope agree is a remaining opportunity. The current search time budget does not preempt observation, forecast or a nonlinear validation already in progress.

## One multistage high-gain observer for both vehicles

On the 80 Hz maneuver replay, changing only the map from the four stored target vectors to a physical point estimate reduced the one-second center RMSE from 1.476 m to 0.375 m. Replacing the ego stage and the intersample prediction as well gave 0.323 m. During aggressive ego motion the same three errors were 1.627, 0.841 and 0.325 m. Revision `f6009bd7` recorded this comparison before adoption. The online runtime now uses the two high-gain stages throughout. The controller stores the target chain in the equivalent unit-mass basis derived below to retain its existing joint uncertainty calculation.

### One construction for both stages

[Sharma, Alai and Rajamani (2026)](https://doi.org/10.1016/j.trc.2025.105411) use GNSS position feedback, yaw reconstruction and relative-position feedback in Sections 3.1 and 3.3, especially (28), (33), (37) and (65). The observer keeps that cascade. The change is to put the unmeasured rotation in the **input of a linear companion chain**. For ego it is the heading multiplying measured acceleration. For the target it is the turn multiplying measured position and estimated ego velocity. This avoids differentiating IMU signals and removes the zero body-acceleration derivative and zero yaw-acceleration assumptions.

Use complex planar vectors and $\nabla_r=\partial_t+ir$. Let $J_n$ have ones just above the diagonal, $e_j$ be the coordinate columns, $F_n=J_n-L_n e_1^\top$, $L_2=(2,1)^\top$, $L_3=(3,3,1)^\top$. Scale velocity by the observer pole $\lambda$ and acceleration by $\lambda^2$ so all rows have units of length. The common high-gain law for a candidate input $u$ and position measurement $y$ is

$$
 \mathcal D\hat X=J_n\hat X+u+L_n(y-\hat X_1),
 \qquad \mathcal D=\lambda^{-1}\nabla_{r_m}.
$$

Use zero frame rate in inertial axes. Undoing the scaling gives the usual powers of the gain. If $u=u_0+G\theta$ and $\dot\theta/\lambda=S\theta$, propagate only

$$
 \mathcal D B=F_nB+u_0+L_n y,\qquad
 \mathcal D M=F_nM+G-MS,\qquad
 \hat X(\theta)=B+M\theta .
$$

The product rule proves the identity along each candidate trajectory. This is a filtered regressor construction related to [Zhang's adaptive observer](https://doi.org/10.1109/9.989154). The measurement history is shared. Evaluating a different candidate changes the readout without rerunning the observer. Convergence of the error **at the true parameter** and identification of that parameter are separate questions.

### Ego translation and heading

Let $s=e^{i\psi_E}$, $w=sv$, $\dot s=irs$, and $a=\nabla_r v$. In world axes $X_E=(p,w/\lambda_E)^\top$. Since $\dot w=s a$, take $y=p_m$, $u_0=0$, $G=e_2a_m/\lambda_E^2$, $\theta=s$ and $S=ir_m/\lambda_E$. Denote $B,M$ here by $b,m$. Then

$$
 \dot b=\lambda_E(F_2b+L_2p_m),\qquad
 \nabla_{r_m}m=\lambda_E F_2m+e_2a_m/\lambda_E,\qquad
 \hat v=\lambda_E(\overline{\hat s}b_2+m_2).
$$

There are two vector pairs for the same heading. In the ideal zero-error limit $p_m-b_1=s m_1$ and $b_2=s(v/\lambda_E-m_2)$. The second pair allows a lateral-velocity constraint to supply heading information in straight cruise. The synthetic maneuver uses $v_y=l_E r$. Set $y_b=l_E r_m/\lambda_E-\Im m_2$ and $b_v=\sqrt{[|b_2|^2-y_b^2]_+}+i y_b$ on the assumed forward branch $\Re(v/\lambda_E-m_2)>0$. With $H=\overline{m_1}(p_m-b_1)+\overline{b_v}b_2$ and $I=|m_1|^2+|b_v|^2$, use

$$
 \dot{\hat s}=i\left(r_m+k_\psi\frac{\Im(\overline{\hat s}H)}{\sigma^2+I}\right)\hat s .
$$

With exact gyro and $H=Is$, the angle error $\delta=\arg(s\overline{\hat s})$ satisfies $\dot\delta=-k_\psi I\sin\delta/(\sigma^2+I)$. For $0<|\delta(0)|<\pi$, convergence requires $\int_0^\infty I/(\sigma^2+I)\,dt=\infty$. Without a valid lateral cue omit the second pair from both $H$ and $I$. In straight cruise with $a=0$ and $m(0)=0$ the remaining pair contains no heading information. Keep the gyro prior. For the nonlinear bicycle the controller propagates a body-velocity enclosure and uses the cue only on a resolved forward branch. Neither the square-root clip nor the kinematic equality certifies that interval.

### A target variable that removes the turn

Let $d$ denote the target course unit vector expressed in ego axes. The target has constant tangential acceleration $A$ and curvature $\kappa$ until its absorbing stop. The two relations $\nabla_r d=i\kappa Vd$ and $\nabla_r\rho=Vd-v$ give the cancellation

$$
 f=d-i\kappa\rho,\qquad \nabla_r f=i\kappa v .
$$

This is the vector from the turn center to the ego origin multiplied by $i\kappa$, with a regular straight-line limit. Write $\lambda=\lambda_T$, $U=V/\lambda$, $a_*=A/\lambda^2$, $\omega=\kappa U$, $\chi=\kappa a_*$ and $u=v/\lambda$. The moving state and its equations become

$$
 X=(\rho,Uf,a_*f)^\top,\qquad
 \frac{\nabla_r X}{\lambda}=J_3 X-e_1u+
 i\omega(e_1\rho+e_2u)+i\chi e_3 u,\qquad
 \frac{\dot\omega}{\lambda}=\chi,\quad\dot\chi=0 .
$$

The two real parameters $(\omega,\chi)$ are the scaled turn rate and its scaled derivative. Every pair uses the same three-vector $B$ and one extra complex state $Q$. With $y=\rho_m$, $\hat u=\hat v/\lambda$, take

$$
\begin{aligned}
 \mathcal D B &= F_3 B+L_3y-e_1\hat u, &
 \mathcal D Q &= B_2-3B_3-Q,\\
 C &=(B_3,3B_3-B_1,3B_3-B_2)^\top,\\
 D &=(C_3+3Q,6Q,-B_1+3B_2-6B_3+3Q)^\top,\\
 Z &= B+i\omega C+i\chi D .
\end{aligned}
$$

Indeed $\mathcal D C=F_3C+e_1 y+e_2\hat u$ and $\mathcal D D=F_3D+e_3\hat u-C$. The last term cancels the derivative of $\omega$ in $Z$. This proves the common observer equation for the whole moving family. No angular rate is supplied by target truth.

The filter memory has an exact relation to the four measured Jordan states $z_j$. For the same continuous inputs, pole and matched initialization,

$$
 B_1=3z_1-3z_2+z_3,\quad B_2=3z_1-5z_2+2z_3,\quad
 B_3=z_1-2z_2+z_3,\quad Q=z_3-z_4 .
$$

This invertible change follows by substitution in the four filter equations. The new derivation needs neither a backward trajectory nor a moment inverse. The same-moments experiment isolates the effect of changing the readout on identical stored data.

### Two real parameters from one complex residual

Write $(U,a_*)=R(g,h)$, with $R>0$, $(g,h)=(\cos\phi,\sin\phi)$ and $g>0$. Let $k=\kappa R$. Then $\omega=kg$, $\chi=kh$, and $X=(\rho,gP,hP)^\top$ with $P=Rf$. The last two entries are parallel. Rotate those two rows by $\phi$ to obtain a physical estimate and a residual,

$$
 Z=B+ik(gC+hD),\qquad
 \hat P=gZ_2+hZ_3,\qquad r_T=gZ_3-hZ_2 .
$$

The vector $W=P+ik\rho=Rd$ gives $q=\lambda g W$ and $s_B=\lambda^2(h+ikg^2)W$. At ideal steady straight cruise $B_2=W\ne0$, $B_3=0$. The differential at $(\phi,k)=(0,0)$ is $dr_T=-B_2(d\phi+i\,dk)$. Thus the two columns are orthogonal and equally long even when the vehicle never turns. The earlier readout at `28f345e` added $r_T/B_2$ to $\phi+ik$ for a **local point estimate**. It gives a zero iteration derivative at that ideal solution. For a convex parameter box a sufficient contraction test is $\sup\|Dr_T+B_2 I\|_2<|B_2|$, where complex multiplication acts on two real coordinates. Projection onto the box is nonexpansive. If the derivative bound is $\mu<|B_2|$, a candidate error ball of radius $E$ puts any compatible pair in that box within $E/(|B_2|-\mu)$ of the projected fixed point. Indeed the true pair moves by at most $E/|B_2|$ in one iteration and the contraction factor is at most $\mu/|B_2|$. This local argument provides no global root selection rule.

A set estimate avoids division. For any uniform error ball $\|Z-X\|\le E$ the exact constraint is

$$
 |Z_1-\rho|^2+|\hat P-P|^2\le E^2-|r_T|^2 .
$$

For each $\phi$, $r_T$ is affine in real $k$. The inequality $|r_T|\le E$ gives an interval, possibly empty, a singleton or the entire line. Intersect with the physical prior. For horizon $t$ put $b=\int_0^{\lambda t}[g+h\tau]_+\,d\tau$ and $D_b=\int_0^b e^{ikx}dx$. The target center in the current frozen axes is

$$
 \rho+D_bW=e^{ikb}\rho+D_bP .
$$

Before further physical restrictions the ball projects to a disk with center $e^{ikb}Z_1+D_b\hat P$ and radius $\sqrt{(1+|D_b|^2)(E^2-|r_T|^2)}$. The center freezes when a braking target stops. For each moving hypothesis the future body heading is $\arg W+kb-\arcsin(l_Tk/|W|)$. Keep only admissible physical states and retain **all** compatible headings on an initially absorbed branch.

### Conditional error bound and stopping

At the true parameter, define $e$ as the conditional estimate minus the physical state. For either chain $\dot e=(\lambda F_n-ir I)e+d_n$, taking frame rate zero in the ego chain. With $\delta r=r_m-r$, $\delta a=a_m-a$, $\delta u=\hat u-u$, $n_p=p_m-p$ and $n_\rho=\rho_m-\rho$, direct subtraction yields

$$
\begin{aligned}
 d_2&=\lambda_E L_2 n_p+s(e_2\delta a/\lambda_E-i\delta r\,m),\\
 d_3&=\lambda_T\left[(L_3+i\omega e_1)n_\rho+
           (-e_1+i\omega e_2+i\chi e_3)\delta u\right]-i\delta r\,Z .
\end{aligned}
$$

Let the rows of $T_n$ be $e_1^\top(F_n+I)^j$ for $0\le j<n$. Then $T_n F_n T_n^{-1}=J_n-I$. The common rotation drops out of the norm, and the largest eigenvalue of the symmetric part of $J_n$ is $\cos(\pi/(n+1))$. Therefore

$$
 D^+\|T_n e\|\le-\lambda(1-\cos(\pi/(n+1)))\|T_n e\|+\|T_n d_n\|.
$$

This gives a continuous input-to-state bound. Initialize from the prior and upper-bound the forcing over the same family. Multiply the resulting scalar radius by $\|T_n^{-1}\|$ for an ordinary ball. In particular, the velocity error for a selected heading includes the term $\lambda_E |b_2|\,|\hat s-s|$ in addition to $\lambda_E |e_2^\top e|$. The target bound must include both contributions. Increasing gain also increases noise injection.

For the heading bound let $c_v=v/\lambda_E-m_2$, and write $e_{E,j}$ for the ego error components. The identity

$$
 H-Is=\overline{m_1}(n_p-e_{E,1})+\overline{b_v}\big(e_{E,2}+s(c_v-b_v)\big)
$$

separates sensor and filter errors from the lateral model. For $|H-Is|\le D_H$ and $|\delta r|\le\epsilon_r$, the upper angular comparison on $[0,\pi]$ is
$D^+|\delta|\le\epsilon_r+k_\psi(D_H-I\sin|\delta|)/(\sigma^2+I)$.
A physical bound on $c_v-b_v$ must include clipping, model error and any sign ambiguity.

At a candidate stop, switch that hypothesis to $X^+=(\rho,0,0)^\top$ and zero turn inputs. With $\Pi=\operatorname{diag}(1,0,0)$ the exact error update is $e^+=\Pi e^-+B-\Pi Z^-$. The shared filter stays continuous. Preserve the reached pose and the alternative stop times. The moving point iteration alone cannot resolve an absorbed target. The forecast inclusion theorem requires the transported joint prior intersected with valid bounds, including intersample and numerical errors for a sampled implementation. An independently fitted disk does not ensure forecast inclusion under a horizon shift.

### Paired moving-target replay

For the four-column comparison below, use `benchmarkCovariantHighGain` at revision `f6009bd7`. The current driver compares the adopted runtime with the same runtime deprived of the lateral cue. The [research driver](../scripts/benchmarkCovariantHighGain.m) reuses the 12 s complex-maneuver scenario. The target starts at 12.5 m/s with $A=0.08$ m/s² and sideslip 0.0064 rad. Only the ego profile changes. For each profile the table pools equal-length runs with bounded-uniform sensor noise and seeds 7, 17 and 23. GNSS and radar vector bounds are 0.12 m each, accelerometer 0.05 m/s² and gyro 0.002 rad/s. State RMSEs cover 2–12 s. The forecast compares the estimated center one second ahead with the later truth sample in the true ego axes frozen at each query from 2–11 s.

The original paired replay used $\lambda_E=2.5\,\mathrm{s}^{-1}$, $\lambda_T=6\,\mathrm{s}^{-1}$, $k_\psi=1\,\mathrm{s}^{-1}$ and $\sigma=0.05$ m. Initialize from the first positions and the scenario ego velocity and yaw guesses with $m=0$, $B=(y,0,0)^\top$ and $Q=0$. For the target point perform five projected iterations from $(0,0)$ with $|\phi|\le\pi/2$ and $|k|$ bounded by the target domain. Suppress division for $|B_2|\le10^{-10}$ m. At 80 Hz reset only the two predicted positions. Between samples use $\dot y_p=\hat w$, $\nabla_{r_m}y_\rho=\hat q-\hat v$, held IMU inputs and joint RK4 steps of 2.5 ms. The earlier standalone runtime used its own sampling scheme. The “Same moments” column keeps that entire runtime and changes only the target readout after each step.

| Ego maneuver | Earlier runtime (m) | Same moments, new readout (m) | Joint HGO (m) | Both, lateral cue removed (m) |
|---|---:|---:|---:|---:|
| Default | 1.476 | 0.375 | 0.323 | 0.765 |
| Straight | 1.440 | 0.330 | 0.322 | 0.518 |
| Aggressive | 1.627 | 0.841 | 0.325 | 0.429 |

On the default maneuver the joint design reduced ego velocity RMSE from 0.171 to 0.016 m/s, yaw RMSE from 0.00299 to 0.00105 rad and target inertial velocity RMSE from 0.789 to 0.150 m/s. Without the lateral cue the joint yaw RMSE was 0.0606 rad. The scenario generates exactly the lateral relation used by the benchmark before adding sensor noise. In the separate noise-free straight run the earlier one-second error was smaller, 0.0033 versus 0.0091 m. These comparisons concern point accuracy on one target law. They establish neither a smaller certified footprint nor closed-loop safety. These runs used ten projected iterations to fit the point. The controller retains the measured-motion constraints and the common error shape across all four coordinates. Its completed-hold realization uses the force and momentum bounds, while the synthetic replay uses the scenario's lateral relation. The replay alone cannot establish tighter closed-loop bounds during braking or steering.

### Validation after adopting the joint observer

At `7719fb9`, the one-second center RMSEs on the same three noisy profiles were 0.323, 0.322 and 0.325 m. Removing the lateral cue raised them to 0.765, 0.518 and 0.429 m. These results use the synchronized observer. The following tests use completed sensor holds and the raw-sensor controller.

To isolate the ego estimate, we replayed identical raw measurements and applied commands through two readouts of the same chain. The first averaged the high-gain point and the center of a reachable disk with weights based on their error radii. At low speed, the midpoint of a one-sided velocity interval can pull that average above the measured speed. The adopted readout projects the high-gain point onto the reachable disk, then onto the box allowed by tire forces. A projection onto a closed convex set cannot increase the distance to any true velocity in that set.

| Fixed 8 m/s input trace, 160 holds each | Body velocity RMSE with weighting (m/s) | Body velocity RMSE with projection (m/s) |
|---|---:|---:|
| Stopped lead | 0.1078 | 0.0133 |
| Head-on | 0.0130 | 0.0105 |
| Intersection crossing | 0.0245 | 0.0115 |
| Hard-braking lead | 0.0019 | 0.0053 |

The stopped-lead peak longitudinal error fell from 0.758 to 0.010 m/s. The hard-braking trace shows the tradeoff when the disk center itself is accurate. All six ego components stayed within their reported bounds at the 640 sampled hold ends for both readouts. These fixed inputs isolate the readout change. The closed-loop runs below allow the commands and measurements to change together.

In MATLAB R2026a, `runJointOutputFeedbackScenario` ran the CasADi/IPOPT controller at 8 m/s with seed 20261107. The head-on, intersection-crossing and hard-braking-lead encounters each completed 160 holds. Independent plant replay gave minimum sampled clearances of 1.267, 0.307 and 0.129 m, respectively. Four calls exceeded the 50 ms deadline, one in the head-on encounter and three in the braking encounter. The longest took 66.0 ms. Other tests ran concurrently, so these times are specific to that run.

**The stopped-lead encounter failed the road and cruise checks.** With the target domain for 8, 15 and 20 m/s over 20 s, `aSlowTerminalHandoffCanPassTheLeadAndRecoverCruise` completed 400 holds at 8 m/s with positive sampled separation. Each decision passed the terminal membership and deficit checks. Yet the minimum signed road margin of the full footprint was −4.11 m. In the final second the maximum lateral displacement was 11.28 m and the maximum speed error was 7.47 m/s. A second 400-hold replay with the same settings reached a minimum road margin of −9.20 m and left the road at 331 hold ends. Its minimum sampled separation was 9.95 m. Across the 399 decisions after initialization, the maximum longitudinal velocity error was 0.010 m/s. The vehicle left the road despite accurate speed estimates.

Before the projection change, separate 160-hold runs with the ego pole set to 2.5, 4, 6 or 8 per second all reached roughly 10 m of lateral displacement at 8 s. The preceding revision (1d9435a) recovered cruise in one replay and left the road in another. These runs leave the cause of the change unresolved.

In the 18-hold hard-braking-lead test, `theTerminalCruiseInputRenewsTheRequestedHorizon`, decision 17 restored the requested horizon with zero deficit and no new nonlinear solve. The terminal check passed. With the one-second solve budget used in the test, a trace replay identified `interpolatedCruiseWithCertifiedContinuation` as the source. The test expected a retained fine plan or a guide with a driving suffix. The 160-hold run with the usual budget did use the guide at decision 17. Positive sampled clearances in these runs cannot establish road containment, recovery of cruise or recursive feasibility.

MATLAB Coder generated the joint interval and target update for ARM64 with both the default and the explicit target domains. Compiling the generated sources on x86-64 and running `arm64_parity.c` against `arm64ParityFixtures` gave a maximum absolute difference of 5.12 × 10⁻¹³ over 15,351 scalar comparisons per configuration across target tracking, prediction and geometry. A separate check of one synchronized hold compared all eleven complex entries with MATLAB to within 5 × 10⁻¹⁴. These tests establish numerical agreement on the host for those inputs. They leave target-board timing unmeasured.

### Projecting the turn before fitting acceleration

For a fixed acceleration angle, the turn moves the residual along a line. The closest point on the allowed segment supplies the nominal turn. The [derivation](../ALGORITHM.md#two-parameters-from-one-planar-residual) also gives the interval compatible with a uniform error ball. The point search starts at straight cruise. The joint uncertainty calculation tests its own motion cells.

We compared the point readout at `28f345e` with the scalar fit on 225 ideal histories. We used the `localArc` construction in `geometricObserverTest`, heading 0.3 rad, a pole of 6 s⁻¹, five speeds from 10 to 20 m/s, five accelerations from −2 to 2 m/s² and nine curvatures from −0.009 to 0.009 m⁻¹, all evenly spaced. The inputs were exact model moments computed by numerical quadrature.

| Maximum norm of the error | Ten projected updates | Scalar fit |
|---|---:|---:|
| Position (m) | 1.87 × 10⁻⁸ | 9.06 × 10⁻¹⁵ |
| Velocity (m/s) | 2.86 × 10⁻⁷ | 7.83 × 10⁻¹⁴ |
| Acceleration (m/s²) | 6.48 × 10⁻⁶ | 1.90 × 10⁻¹³ |

The scalar fit evaluated the residual once in 45 cases, three times in 112 and four times in 68. These counts measure work on ideal histories. On the noisy 80 Hz replay with the lateral cue and seeds 7, 17 and 23, the one-second center RMSE changed by less than 0.000001 m for each of the three ego maneuvers.

The turn interval matters during acquisition. In the 15 m/s crossing with seed 20261107 and the 20 s observer domain for 8, 15 and 20 m/s, the planner first acted on six returns. Using the global turn limit gave a target heading of −1.542 rad and the ego vehicle kept moving. Applying the current speed, acceleration and curvature bounds before the readout gave −1.664 rad and the ego vehicle braked to rest. All 150 active decisions enforced the terminal set and recorded zero deficit. Minimum sampled clearance over 180 holds was 2.023 m.

With the same seed, the 160-hold head-on, intersection-crossing and hard-braking-lead runs at 8 m/s had minimum sampled clearances of 1.267, 0.296 and 0.147 m. Four of the 660 calls across the four replays exceeded 50 ms under concurrent testing. The separate 400-hold stopped-lead test still failed road containment with a minimum margin of −9.184 m. These checks leave continuous clearance, terminal closure and deadline guarantees open.

The generated observer and prediction kernels passed 15,351 host comparisons with a maximum absolute difference of 7.29 × 10⁻¹³. The native application built from the same export passed the session check. Its plant replay stopped before the first sensor update. The application still reads `trackingWeights` and `inputWeight`, which commit `492bf79` removed from the controller configuration. The host comparisons establish agreement for the tested kernel inputs only.

### Course and travel from the same radar chord

The [signed half-angle](../ALGORITHM.md#two-positions-constrain-one-turn) links the target's final course and distance traveled. The tracker now uses the same angle interval for both. The raw sensor update also uses it for course between fixes in one block. The sharper continuous-time observer gains in (3d) are a separate analytical result. The sampled error propagation used here does not implement those gains.

We ran `benchmarkObserverOccupancy` at `3eb3993` and with the chord update, using the matched target replay above (seed 20261104). The fixed ego frame isolates the tracker from control decisions. Each row compares the mean one-second forecast area divided by the physical target area, before the optional velocity tile check.

| Admission motion | Paired forecasts | Previous mean | Revised mean | Smaller area |
|---|---:|---:|---:|---:|
| Straight cruise | 238 | 6.9278 | 6.4092 | 238 |
| Braking turn | 238 | 7.3081 | 6.8752 | 237 |
| Braking to rest | 237 | 1.7729 | 1.6627 | 91 |
| Initially stationary | 240 | 1.2563 | 1.2544 | 240 |
| All forecasts | 953 | 4.3125 | 4.0470 | 806 |

Mean area fell by **6.16%**. At 2.0625 s in the braking turn the ratio increased from 2.9262 to 2.9492. Testing containment in both directions gave 736 strict subsets, 146 equal rectangles and 71 pairs in which neither rectangle contained the other. All 3,812 simulated target corners lay inside the revised rectangles with at least 8.6 mm of margin. A tighter angle interval alone cannot guarantee nesting of the final rectangles.

In a separate CasADi/IPOPT replay, `runJointOutputFeedbackScenario` completed 160 holds per encounter at 8 m/s with seed 20261107. Minimum sampled clearances in head-on, intersection-crossing, hard-braking-lead and turning-crossing runs were 1.267, 0.296, 0.143 and 0.493 m. The preceding revision gave 1.267, 0.296, 0.147 and 0.492 m. Four revised calls exceeded 50 ms under concurrent testing, with a maximum of 76.4 ms. These runs leave continuous clearance, terminal closure and timing guarantees open.
