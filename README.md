# Through the Tunnel

This project simulates a single-lane tunnel drive, the measurements a smartphone would record, and four ways to estimate the car’s position through a GNSS outage. The Three.js walkthrough and the headless CLI share the same simulation, tracker, and evaluator.

## Run locally

Requires Node.js 20.18 or newer and npm. The project was tested with Node.js 26.13.1 and npm 11.20.0. From the project directory, run

```sh
npm ci
npm run dev
```

Open `http://127.0.0.1:5173`. The initial browser scenario draws a tunnel length from 1,500 to 2,000 m in 50 m steps and shows the seed, three bends, roughness 4, three traffic cars, and a 60 km/h starting speed. Set the sliders and choose **Start simulation**. **Pause** freezes simulated time, **Reset** previews the current controls, and **Replay** restores the prior Start settings and seed. Use **4×** for a shorter walkthrough.

The cutaway shows the true car in mint and the map-aided estimate as an amber diamond. Negative distances are on the approach. Switch the accelerometer axis to **Up** to see bump attenuation, **Lateral** to see turns, or a phone axis to see the original reading. Enable **Low-pass only** on the position-error chart to compare the original estimate against the map-aided one. The run continues past the side exit and far portal so it can score GNSS recovery.

For a repeatable walkthrough, enter seed **314159**, select **4×**, and use these settings. Start each run after changing the sliders.

| Browser demo | Tunnel | Roughness | Bends | Traffic ahead | Start speed |
| --- | ---: | ---: | ---: | ---: | ---: |
| Clean baseline | 500 m | 1 | 0 | 0 | 60 km/h |
| Map-aided tracking | 1,500 m | 10 | 3 | 3 | 100 km/h |
| Long outage | 5,000 m | 10 | 3 | 3 | 120 km/h |

In **Map-aided tracking**, watch for **GNSS lost**, then **Latest bend match**. Check the signed error against the low-pass baseline, follow the alert and recovery in the timeline, and compare the four methods in **Run results**. Choose **Replay** to demonstrate the same run again. Change traffic and initial speed to vary braking. To isolate vibration, select **Up** and compare roughness 1 and 10 with the same seed. Roughness makes bumps larger and more frequent without changing the car’s path or speed.

`npm run build` compiles the shared TypeScript core. `npm run build:site` assembles the static site in `dist/` with a local copy of Three.js. Serve this directory over HTTP with `npm run preview`. Once the dependencies are installed, the build and walkthrough use local files.

## Run the headless model

```sh
npm test
npm run simulate
```

The default CLI run uses seed 314159, a 2 km tunnel, three bends, roughness 4, three traffic cars, and a 60 km/h starting speed. Its output includes resolved settings, bend angles and radii, minimum vehicle spacing, packet counts, and events for tunnel entry, GNSS loss, the in-tunnel exit marker, and GNSS return.

Read `metrics.methods` to compare map-aided, low-pass only (`filtered`), unfiltered, and constant-speed estimates over the same outage. Exit timing is measured against the true crossing of the point 60 m before the exit. A negative timing error means the instruction came early. Two consistent returning GNSS fixes correct the remaining drift.

## How the estimator limits drift

The phone filter suppresses fast vibration and compensates for forward-axis lag during braking. A residual forward acceleration bias still adds distance error during dead reckoning. The map-aided estimate also detects sustained lateral acceleration, compares its direction and position with nearby mapped bends, and uses uniquely matched bend transitions as position observations. On a matched bend with steady curvature `κ`, the filter can also estimate speed from `sqrt(abs(lateral acceleration / κ))`. It uses simulated phone samples, GNSS, and the mapped route. [Phone filter](src/estimation/phone-motion.ts) · [Bend matcher](src/estimation/bend-matcher.ts) · [Related research on inertial road landmarks](https://arxiv.org/abs/1510.03533)

In the default CLI run, bend corrections reduced outage p95 from 321.0 m to 12.8 m. The exit alert went from 9.67 s early to 0.46 s late relative to the reference trigger, still before the exit. A straight tunnel offers no bend observations, and weak or ambiguous bend signals can leave substantial drift. [Evaluation results](evaluation/summary.csv)

## Reproduce the evaluation

```sh
npm run evaluate
```

This runs 36 recorded fixtures through all four estimators at 50 Hz. It writes to `evaluation/` by default. To write to a different directory, use `npm run evaluate -- /path/to/results`. Repeating the command with the same code and runtime reproduces the data and charts.

| Output | Contents |
| --- | --- |
| [runs.json](evaluation/runs.json) | Resolved settings, seeds, geometry, initial vehicle placement, estimator settings, timings, per-run metrics, and target outcomes |
| [summary.csv](evaluation/summary.csv) | Median and range by scenario and method, uncertainty coverage, and target pass counts |
| [exit-recovery.csv](evaluation/exit-recovery.csv) | Alert outcomes and signed timing errors, fix timing, and correction for every run and method |
| [Selected traces](evaluation/traces/) | Seed-101 CSVs at 5 Hz for each fixture, plus two 50 Hz braking windows |
| [Position error](evaluation/position-error.svg) · [Acceleration](evaluation/acceleration.svg) | Charts generated from the recorded traces |

Replay an exact evaluation case in the headless model by extracting its resolved configuration. Change the run ID to replay a different fixture. The browser sliders reproduce the settings for fixtures with default traffic placement and sensor settings. The CLI also accepts explicit seed-matched traffic gaps and the slow-pitch override.

```sh
node -e 'const { config } = require("./evaluation/runs.json").runs.find(({id}) => id === "slow-pitch-101"); console.log(JSON.stringify(config, null, 2))' > replay.json
npm run simulate -- replay.json
```

See the report for estimator performance and failure cases. [Evaluation report](EVALUATION.md) · [Evaluation fixtures](scenarios/evaluation.json) · [Tracking methodology](METHODOLOGY.md)

## Change sensor or traffic settings in the CLI

Save this example as `scenario.json` and run `npm run simulate -- scenario.json`.

```json
{
  "seed": 314159,
  "tunnel_length_m": 500,
  "initial_speed_kmh": 120,
  "curve_count": 3,
  "bend_angles_deg": [80, -80, 80],
  "traffic_count": 3,
  "road_roughness": 10
}
```

- Set tunnel length from 500 to 5,000 m in 50 m steps and starting speed from 25 to 120 km/h. Set `traffic_count` from 0 to 5 and `curve_count` from 0 to 7. Omit the bend override to generate left and right bends from the seed. Change the traffic count or set explicit `traffic_speed_factors` and `traffic_gaps_m` to vary when the tracked car catches traffic.
- Set `road_roughness` from 1 to 10 to change vibration. Use the optional `sensors` object to override accelerometer noise, phone orientation, bias, slow pitch, or GNSS noise. Field names and units are in [config.ts](src/scenarios/config.ts).
- To demonstrate sensor drift headlessly, compare the replay above with a copy of `replay.json` where `sensors.slow_pitch_amplitude_deg` is set to 0. Leave the other fields intact to keep the trajectory and the random draws matched.
- Keep the settings and seed to replay a run. Sensor measurements are synthetic. The curve-speed model caps lateral acceleration at 1.8 m/s² and brakes the tracked car before tighter bends. GNSS degrades for three seconds after entry and begins to return two seconds past the far portal.
