# Tracking methodology

We track the car’s distance along a known tunnel centerline. GNSS supplies position and speed before signal loss. During the outage, we predict motion from a simulated phone accelerometer and use mapped bends to correct drift. When GNSS returns, we wait for two good fixes whose change in position agrees with their reported speeds. [Position tracker](src/estimation/position-tracker.ts)

## Accelerometer and Butterworth filter

We rotate the phone’s three-axis readings into the car’s frame using its known mount angle and subtract gravity. Forward acceleration captures braking and speeding up. Sustained sideways acceleration helps identify bend entry and exit, which give position observations. On a matched constant-radius bend, sideways acceleration and the mapped radius also give a speed estimate. [Phone motion](src/estimation/phone-motion.ts) · [Bend matcher](src/estimation/bend-matcher.ts)

We use a **second-order Butterworth low-pass filter at 0.8 Hz** to suppress fast road vibration while preserving sustained vehicle motion. The Butterworth stage has no passband ripple. A moving average can pass some higher-frequency vibration through its sidelobes. A single-stage exponential smoother rolls off more gradually at the same cutoff. On the forward axis, a phase-lead term compensates for the filter’s lag during braking. In one rough-road run, filtering reduced upward acceleration RMS error by 97%, and the tracking input crossed the braking threshold 0.06 s after the true signal. [Filter evaluation](EVALUATION.md#what-the-traces-show)

## Kalman filter and map corrections

The **Kalman filter** estimates distance, speed, and forward accelerometer bias. It predicts motion from acceleration and weights GNSS and bend observations by their uncertainty relative to the current estimate. Direct integration lets small biases accumulate into large distance errors. A fixed-weight blend cannot adapt its correction to changing uncertainty. A particle filter can track multiple plausible routes, with extra computation. This simulation follows one known route. [Along-track filter](src/estimation/along-track.ts)

We compared the map-aided method with constant speed, unfiltered acceleration, and filtered acceleration without bend corrections. On the 20 short and mid-length runs scored for exit timing, map-aided tracking met the target in all 20. Filtered acceleration without bend corrections met it in 11 runs, and unfiltered acceleration met it in 12. The tracker assumes a fixed phone mount. All five slow-tilt stress runs alerted after the exit because changing pitch let gravity leak into the forward acceleration estimate. [Evaluation and limitations](EVALUATION.md)
