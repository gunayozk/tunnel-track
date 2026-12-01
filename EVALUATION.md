# Simulator evaluation

The simulator tracks a car along a known single-lane tunnel when GNSS drops out. The evaluation compares four estimators against the same simulated drive. Adding mapped bends to accelerometer dead reckoning lowered median along-track outage error in every curved nominal scenario. It met the exit-alert target in all 20 short and mid-length runs. In a 5 km slow-pitch stress test, the car reached the exit before the map-aided estimator could issue an alert in every run. [Local walkthrough](README.md)

## What the simulator models

- **Road and traffic.** The car starts 100 m before the entrance. All cars follow the same level centerline. The route has up to seven seeded turns of 30–80° in either direction with smooth curvature transitions. Dense, fast scenarios can reserve a longer straight before the first bend to give the ego car enough room to brake. Up to five cars ahead keep their distinct constant speeds. The model preserves ordering and spacing throughout.
- **Measurements.** At 50 Hz, a fixed, calibrated phone measures forward and lateral vehicle acceleration, gravity, damped road bumps, white noise, and a slowly wandering bias. Higher roughness makes bumps larger and more frequent. Each bump’s vibration velocity returns to zero, so it leaves no lasting speed change. The slow-pitch fixture changes the gravity projected onto the forward axis while the tracker still assumes a fixed mount.
- **GNSS and the exit.** The simulated receiver reports along-track position and speed at 1 Hz. GNSS readings degrade for three seconds inside the tunnel and disappear until two seconds after the far portal. Good fixes return after another two seconds. The mapped side exit is 65% of the way through the tunnel. The alert target is the point 60 m before it. The car continues through the tunnel to measure recovery. [Scenario model](src/scenarios/config.ts) · [Simulation](src/simulation/simulation.ts) · [GNSS emitter](src/sensors/gnss.ts)

## Position estimation

The tracker carries along-track distance, speed, and forward accelerometer bias in a Kalman filter. It assumes the correct route is already selected and the centerline and exit coordinates are accurate. The synthetic GNSS position is already projected onto that centerline. Before signal loss, GNSS position and speed correct the state, with less weight given to degraded fixes. After the outage, the tracker accepts the second of two good fixes if their change in position agrees with their reported speeds. The check uses the returned fixes so large accumulated drift can still be corrected.

| Method | During the outage |
| --- | --- |
| Constant speed | Propagate distance at the last GNSS-fused speed. |
| Unfiltered | Integrate forward acceleration after rotating the phone axes and subtracting gravity. |
| Low-pass only | Apply a causal second-order Butterworth filter at 0.8 Hz with phase-lead compensation on the forward axis, then integrate forward acceleration. |
| Map-aided | Extend the low-pass method with mapped bend observations. Update position on an accepted bend transition and infer speed from lateral acceleration on the central, constant-radius part of a matched bend. |

A bend transition becomes a position observation when its lateral signal persists and only one mapped bend agrees with the direction, route order, and the predicted distance and uncertainty. Speed on a matched bend is estimated as √(|lateral acceleration| × radius). A speed or position observation can also update the forward bias estimate. Braking and reacceleration still come from the phone, and the estimator never receives simulated vehicle truth or traffic state. [Estimator](src/estimation/position-tracker.ts) · [Bend matcher](src/estimation/bend-matcher.ts) · [Signal filter](src/estimation/phone-motion.ts)

## Evaluation

The evaluation uses five seeds per preset plus one fixed boundary fixture, with the same estimator settings throughout. The 36 runs span tunnels from 500 m to 5 km, zero to three bends, zero to three cars ahead, and starts from 25 to 120 km/h. All four methods share the same sensor stream and starting state at signal loss. The two 2 km braking presets also share the same driving trajectory and GNSS stream, verified by hashing every frame. Road vibration uses its own random stream, leaving the white-noise and bias draws matched. The 20 automated tests and evaluation checks cover vehicle spacing, bump impulse, estimator isolation, replay, and the order of entry, signal loss, side-exit crossing, far portal, and recovery. Minimum observed bumper clearance was 20.3 m with traffic present. The tightest fixture held the lateral limit of 1.8 m/s² and the 4.5 m/s² peak braking limit. [Scenario settings and targets](scenarios/evaluation.json) · [Per-run data](evaluation/runs.json)

The error window runs from the first unavailable GNSS status up to the first accepted returning fix. For each run, the evaluator computes the 95th percentile of absolute along-track error at 50 Hz. The table reports the median and worst of those per-run p95 values for each family, in metres.

| Preset | Map-aided | Low-pass only | Unfiltered | Constant speed |
| --- | ---: | ---: | ---: | ---: |
| 500 m straight, clean | 10 / 40 | 10 / 40 | 10 / 40 | 27 / 31 |
| 2 km, one bend | 17 / 95 | 79 / 583 | 79 / 583 | 196 / 399 |
| 2 km braking, smooth | 9 / 32 | 120 / 831 | 120 / 831 | 659 / 681 |
| 2 km braking, rough | 9 / 32 | 120 / 831 | 119 / 832 | 659 / 680 |
| 5 km, rough with traffic | 36 / 130 | 1,053 / 3,450 | 1,051 / 3,451 | 1,446 / 2,349 |
| 5 km slow-pitch stress | 4,210 / 4,457 | 4,210 / 4,457 | 4,211 / 4,457 | 446 / 497 |
| 500 m, 120 km/h, three bends | 3 / 4 | 14 / 26 | 14 / 26 | 9 / 22 |
| Fixed three 80° bends, one run | 4 | 33 | 33 | 23 |

The distance target is p95 ≤25 m on the short clean runs and ≤60 m on the three mid-length presets. The exit target requires issuance before the exit and within ±3 s of the true trigger. Nominal recovery requires a fix within 8 s of the far portal and error ≤15 m five seconds after that fix. The long and maximum-speed runs also count toward nominal recovery.

| Method | Position target | Exit target | Alerts after exit, all 36 | No alert by end | Nominal recovery target |
| --- | ---: | ---: | ---: | ---: | ---: |
| Map-aided | 16/20 | 20/20 | 5 | 0 | 31/31 |
| Low-pass only | 6/20 | 11/20 | 14 | 0 | 29/31 |
| Unfiltered | 6/20 | 12/20 | 14 | 0 | 29/31 |
| Constant speed | 1/20 | 5/20 | 0 | 0 | 31/31 |

The worst absolute map-aided timing error across the 20 scored exits was 0.99 s. Every run accepted a fix 5.03–5.98 s after leaving the tunnel. Map-aided recovery error five seconds later was at most 1.80 m in nominal runs and 14.03 m in the stress runs. Two long runs exceeded 15 m at that checkpoint for both inertial-only methods. [Per-family results](evaluation/summary.csv) · [Every exit and recovery outcome](evaluation/exit-recovery.csv)

### What the traces show

![Position error against simulated time. The shaded interval starts with GNSS loss and ends with accepted recovery.](evaluation/position-error.svg)

In the rough 2 km fixture with seed 101, map-aided and low-pass were both about 32 m behind the car just before the first match at 43.50 s. The map correction brought the estimate within 2 m of truth. Shortly before the next bend, the low-pass position was about 200 m behind and the map-aided estimate was about 6 m behind. In the one-bend fixture with seed 101, the estimate was about 81 m behind before its first match at 67.74 s and exceeded the 60 m p95 target. Its alert was 0.24 s late relative to the reference trigger. In two short clean runs, the estimator exceeded 25 m p95 without any bend observation to correct it. [Braking trace](evaluation/traces/mid-braking-rough-101.csv) · [One-bend trace](evaluation/traces/mid-corner-101.csv)

![Forward and upward acceleration on the same braking trajectory. The filtered rough-road signal suppresses the upward spikes and follows the braking signal with a small lag.](evaluation/acceleration.svg)

With the same seed and trajectory, roughness 10 raised raw upward RMS error to 0.473 m/s² from 0.061 m/s² at roughness 1. At roughness 10 the low-pass filter reduced this to 0.016 m/s², a 97% reduction. On this braking trace the true forward acceleration first crossed −0.20 m/s² at 27.10 s and the lag-compensated signal crossed at 27.16 s. Filtering can still distort sharp braking. On the fixed 120 km/h three-80° fixture, forward RMS error rose from 0.128 to 0.488 m/s² after filtering. The map-aided alert was 0.21 s late relative to the reference trigger. [Full-rate braking samples](evaluation/traces/mid-braking-rough-101-50hz.csv) · [Boundary-run samples](evaluation/traces/three-80-degree-101.csv)

### Long outages and failure under pitch

The table gives each long and stress seed’s map-aided outage p95 and signed alert offset. A positive offset means the alert came after the reference trigger. All five long nominal alerts preceded the side exit. All five stress alerts came at GNSS recovery, well after the side exit.

| Seed | 5 km rough p95 | Rough alert | 5 km pitch p95 | Pitch alert |
| ---: | ---: | ---: | ---: | ---: |
| 101 | 89.2 m | +1.00 s | 4,210.3 m | +266.31 s |
| 202 | 130.2 m | −0.74 s | 4,457.1 m | +266.31 s |
| 303 | 29.7 m | −1.27 s | 4,363.7 m | +266.31 s |
| 404 | 35.7 m | +2.17 s | 2,687.3 m | +266.31 s |
| 505 | 22.4 m | +0.11 s | 3,964.2 m | +266.31 s |

A 0.35° mount pitch at its peak projects about 0.060 m/s² of gravity onto the forward axis. Its 45 s period passes through the filter. In the seed-101 stress trace, the estimated speed reaches zero before 250 s even though the car is still moving at about 5.7 m/s. At 250 s the estimate is about 1.05 km behind, outside the association gate for the active bend. Only one of the five stress runs accepts a bend correction, and its error still reaches kilometres. The constant-speed baseline alerts up to 61 s early in this family. [Slow-pitch trace](evaluation/traces/slow-pitch-101.csv) · [Per-seed comparison for all methods](evaluation/exit-recovery.csv)

The filter’s nominal position band of ±1.96 standard deviations contained truth for a median of 99.2% of samples in long nominal runs and 3.4% in slow-pitch runs. These bands depend on the assumed bias and measurement models. A weak bend, long straight stretch, mount movement, or unmodelled grade can make actual error grow much faster than the reported uncertainty. [Coverage by preset](evaluation/summary.csv)

## Simulator view

![Three.js tunnel cutaway during a GNSS outage in a seven-bend, five-car scenario, with the estimated position marker and live telemetry.](docs/simulator.png)

At 28.38 s in this 1,300 m demo, the map-aided estimate is 1.6 m behind the true car. The timeline shows GNSS loss at 9.02 s and the latest bend match at 27.84 s. The scenario uses seed 4281702905, roughness 4, seven bends, five cars ahead, and a 60 km/h starting speed. The Up chart uses a common minimum scale so the vibration amplitudes can be compared across runs. [Run the browser demo](README.md#run-locally)

## Next steps with a real phone

Record timestamped accelerometer, gyroscope, and GNSS samples with a rigid mount on repeated drives. Obtain independent reference distance and event times from a synchronized vehicle speed log and surveyed markers or an instrumented reference system. Include straight and curved sections, grades, stops, traffic, rough pavement, and a deliberate change in mount angle. Fit noise and mount parameters on one set of drives and reserve other tunnels and devices for validation. Reuse position p95, exit timing, recovery, and uncertainty coverage metrics. Compare gyroscope-aided gravity estimation and an independent speed source against the accelerometer-only version, especially on long straight runs.

## Development credit

Codex assisted with implementation, tests, and evaluation documentation.
