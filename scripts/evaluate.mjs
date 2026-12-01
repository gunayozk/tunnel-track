import assert from 'node:assert/strict'
import { createHash } from 'node:crypto'
import { mkdir, readdir, readFile, writeFile } from 'node:fs/promises'
import { resolve, sep } from 'node:path'
import { fileURLToPath } from 'node:url'
import { ACCEL_STD_MPS2, BIAS_INITIAL_STD_MPS2, BIAS_WALK_MPS2_PER_SQRT_S } from '../dist-core/estimation/along-track.js'
import * as bendMatcher from '../dist-core/estimation/bend-matcher.js'
import { EXIT_LEAD_M } from '../dist-core/estimation/exit-guidance.js'
import { MOTION_CUTOFF_HZ } from '../dist-core/estimation/phone-motion.js'
import { mapTracks, PositionTracker, TRACKING_METHODS } from '../dist-core/estimation/position-tracker.js'
import { RunEvaluator } from '../dist-core/evaluation/run-evaluator.js'
import { SAMPLE_RATE_HZ, Simulation } from '../dist-core/simulation/simulation.js'
import { followingGap, MIN_GAP_M } from '../dist-core/simulation/vehicles.js'
import { writeEvaluationPlots } from './evaluation-plots.mjs'

const root = new URL('../', import.meta.url)
const fixtures = JSON.parse(await readFile(new URL('scenarios/evaluation.json', root), 'utf8'))
const destination = process.argv[2]
  ? resolve(process.argv[2]) + sep
  : fileURLToPath(new URL('evaluation/', root))
const traceDirectory = resolve(destination, 'traces')
const traceRateHz = 5

const estimator = {
  sample_rate_hz: SAMPLE_RATE_HZ,
  inertial_low_pass: { type: 'causal Butterworth', order: 2, cutoff_hz: MOTION_CUTOFF_HZ, forward_phase_lead: true },
  along_track: {
    acceleration_std_mps2: ACCEL_STD_MPS2,
    initial_bias_std_mps2: BIAS_INITIAL_STD_MPS2,
    bias_walk_mps2_per_sqrt_s: BIAS_WALK_MPS2_PER_SQRT_S,
  },
  bend_matching: {
    entry_mps2: bendMatcher.ENTER_MPS2,
    exit_mps2: bendMatcher.LEAVE_MPS2,
    confirmation_s: bendMatcher.CONFIRM_S,
    assumed_filter_delay_s: bendMatcher.FILTER_DELAY_S,
    landmark_std_m: bendMatcher.BEND_LANDMARK_STD_M,
    minimum_association_m: bendMatcher.MIN_ASSOCIATION_M,
    speed_update_interval_s: bendMatcher.SPEED_UPDATE_S,
  },
  exit_lead_m: EXIT_LEAD_M,
}

function runPreset(preset, seed, capture) {
  const simulation = new Simulation({ ...preset.settings, seed })
  const tracker = new PositionTracker(simulation.route, simulation.config.sensors.mount_euler_deg, SAMPLE_RATE_HZ)
  const evaluator = new RunEvaluator(simulation.route.exit_m)
  const truthAndGnss = createHash('sha256')
  const id = preset.id + '-' + seed
  const frameTrace = capture ? [] : null
  const brakingTrace = capture && preset.id.startsWith('mid-braking-') ? [] : null
  const timeline = []
  const tracking_events = []
  let minimumGap = Infinity
  let peakLateral = 0
  let peakBraking = 0
  let firstBraking = null
  let positiveOutageAccel = 0
  let sensorMode

  for (let frame = simulation.initial; frame; frame = simulation.step()) {
    const { truth, events, packets } = frame
    const tracking = tracker.update(packets)
    evaluator.record(frame, tracking)
    const { time_s, ego, traffic, motion_mps2: actual } = truth

    timeline.push(...events)
    tracking_events.push(...tracking.events)
    assert.equal(tracking.rejected_packets, 0, id)
    assert.ok(events.every(({ kind }) => kind !== 'collision_guard'), id)
    const vehicles = [ego, ...traffic]
    for (let i = 1; i < vehicles.length; i++) {
      assert.equal(vehicles[i].id, simulation.initial.truth.traffic[i - 1].id, id)
      assert.equal(vehicles[i].speed_mps, simulation.initial.truth.traffic[i - 1].speed_mps, id)
      minimumGap = Math.min(minimumGap, followingGap(vehicles[i - 1], vehicles[i]))
    }
    peakLateral = Math.max(peakLateral, Math.abs(actual[1]))
    peakBraking = Math.max(peakBraking, -actual[0])

    const gnss = packets.filter(({ kind }) => kind !== 'accel')
    for (const packet of gnss) {
      if (packet.kind === 'gnss_status') {
        sensorMode = packet.mode
        timeline.push(packet)
      } else {
        assert.notEqual(sensorMode, 'unavailable', id)
      }
    }
    truthAndGnss.update(JSON.stringify([truth, gnss]) + '\n')
    if (sensorMode === 'unavailable') {
      if (actual[0] <= -0.2) firstBraking ??= time_s
      positiveOutageAccel = Math.max(positiveOutageAccel, actual[0])
    }
    if (capture && Math.round(time_s * SAMPLE_RATE_HZ) % (SAMPLE_RATE_HZ / traceRateHz) === 0) {
      frameTrace.push({
        time_s, sensor_mode: sensorMode, tracker_mode: tracking.mode, true_s_m: ego.s_m, true_speed_mps: ego.speed_mps,
        true_mps2: actual, raw_mps2: tracking.motion?.vehicle_mps2 ?? null, filtered_mps2: tracking.motion?.filtered_mps2 ?? null,
        estimates: mapTracks((method) => {
          const value = tracking.estimates[method]
          return {
            error_m: value.s_m - ego.s_m, speed_mps: value.speed_mps,
            bias_mps2: value.accel_bias_mps2, position_std_m: value.position_std_m,
          }
        }),
      })
    }
    if (brakingTrace && time_s >= 20 && time_s <= 40) {
      brakingTrace.push([time_s, ...actual, ...tracking.motion.vehicle_mps2, ...tracking.motion.filtered_mps2])
    }
  }

  const metrics = evaluator.summarize()
  const { outage_started_s, true_exit_trigger_s, far_portal_s, recovery_fix_s } = metrics
  const eventTime = (kind) => timeline.find((event) => event.kind === kind)?.time_s
  const lost = timeline.find((event) => event.mode === 'unavailable')?.time_s
  const signalReturn = timeline.find((event) => event.mode === 'reacquiring')?.time_s
  assert.ok(eventTime('tunnel_entry') < lost && lost === outage_started_s &&
    lost < true_exit_trigger_s && true_exit_trigger_s < eventTime('side_exit_pass') &&
    eventTime('side_exit_pass') < far_portal_s && far_portal_s < signalReturn &&
    signalReturn < recovery_fix_s && recovery_fix_s + 5 <= eventTime('finished'), id)
  assert.ok(minimumGap >= MIN_GAP_M - 1e-8 && peakLateral <= 1.8 + 1e-8 && peakBraking <= 4.5 + 1e-8, id)
  if (preset.id.startsWith('mid-braking-')) assert.ok(firstBraking !== null, id)

  const targets = fixtures.targets
  const thresholds = { short: targets.short_p95_m, mid: targets.mid_p95_m }
  const target_results = mapTracks((method) => {
    const { outage, exit, recovery } = metrics.methods[method]
    return {
      position: preset.target_group ? outage.position_p95_m <= thresholds[preset.target_group] : null,
      exit: preset.target_group
        ? exit.outcome === 'before_exit' && Math.abs(exit.timing_error_s) <= targets.exit_abs_error_s
        : null,
      recovery: preset.nominal_recovery === false ? null : recovery.portal_to_fix_s <= targets.recovery_max_s &&
        recovery.abs_error_five_seconds_later_m !== null &&
        recovery.abs_error_five_seconds_later_m <= targets.recovery_abs_error_m,
    }
  })
  return {
    run: {
      id, preset: preset.id, seed, config: simulation.config, bends: simulation.route.bends,
      initial_vehicles: simulation.initial.truth, timeline, tracking_events, metrics, target_results,
      minimum_gap_m: Number.isFinite(minimumGap) ? minimumGap : null,
      peak_lateral_mps2: peakLateral, peak_braking_mps2: peakBraking,
      first_braking_in_outage_s: firstBraking, peak_positive_outage_mps2: positiveOutageAccel,
      truth_and_gnss_sha256: truthAndGnss.digest('hex'),
    },
    frameTrace,
    brakingTrace,
  }
}

function stats(values) {
  const sorted = values.filter((value) => value !== null).sort((a, b) => a - b)
  if (!sorted.length) return { median: null, min: null, max: null }
  const mid = Math.floor(sorted.length / 2)
  const median = sorted.length % 2 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2
  return { median, min: sorted[0], max: sorted.at(-1) }
}

function summarize(runs) {
  return fixtures.presets.flatMap(({ id }) => TRACKING_METHODS.map((method) => {
    const group = runs.filter(({ preset }) => preset === id)
    const metrics = group.map((run) => run.metrics.methods[method])
    const target = (key) => {
      const scored = group.map((run) => run.target_results[method][key]).filter((value) => value !== null)
      return { passed: scored.filter(Boolean).length, scored: scored.length }
    }
    const absTiming = ({ exit }) => exit.timing_error_s === null ? null : Math.abs(exit.timing_error_s)
    return {
      preset: id, method, runs: group.length,
      p95_m: stats(metrics.map(({ outage }) => outage.position_p95_m)),
      coverage_fraction: stats(metrics.map(({ outage }) => outage.position_95_coverage)),
      exit_abs_error_s: stats(metrics.map(absTiming)),
      before_exit: metrics.filter(({ exit }) => exit.outcome === 'before_exit').length,
      too_late: metrics.filter(({ exit }) => exit.outcome === 'too_late').length,
      missed: metrics.filter(({ exit }) => exit.outcome === 'missed').length,
      portal_to_fix_s: stats(metrics.map(({ recovery }) => recovery.portal_to_fix_s)),
      recovery_error_m: stats(metrics.map(({ recovery }) => recovery.abs_error_five_seconds_later_m)),
      position_target: target('position'), exit_target: target('exit'), recovery_target: target('recovery'),
    }
  }))
}

async function writeCsv(path, columns, rows) {
  await writeFile(path, [columns, ...rows].map((row) => row.join(',')).join('\n') + '\n')
}

const runs = []
const traces = new Map()
const braking = new Map()
await mkdir(traceDirectory, { recursive: true })
for (const preset of fixtures.presets) {
  for (const seed of preset.seeds ?? fixtures.seeds) {
    const { run, frameTrace, brakingTrace } = runPreset(preset, seed, seed === fixtures.trace_seed)
    runs.push(run)
    if (frameTrace) {
      traces.set(preset.id, frameTrace)
      const columns = [
        'time_s', 'sensor_mode', 'tracker_mode', 'true_s_m', 'true_speed_mps',
        ...['true', 'raw', 'filtered'].flatMap((label) => ['forward', 'lateral', 'up'].map((axis) => label + '_' + axis + '_mps2')),
        ...TRACKING_METHODS.flatMap((method) => ['error_m', 'speed_mps', 'bias_mps2', 'position_std_m'].map((field) => method + '_' + field)),
      ]
      await writeCsv(resolve(traceDirectory, run.id + '.csv'), columns, frameTrace.map((row) => [
        row.time_s, row.sensor_mode, row.tracker_mode, row.true_s_m, row.true_speed_mps,
        ...row.true_mps2, ...(row.raw_mps2 ?? ['', '', '']), ...(row.filtered_mps2 ?? ['', '', '']),
        ...TRACKING_METHODS.flatMap((method) => Object.values(row.estimates[method])),
      ]))
    }
    if (brakingTrace) {
      braking.set(preset.id, brakingTrace)
      await writeCsv(resolve(traceDirectory, run.id + '-50hz.csv'), [
        'time_s', ...['true', 'raw', 'filtered'].flatMap((label) =>
          ['forward', 'lateral', 'up'].map((axis) => label + '_' + axis + '_mps2')),
      ], brakingTrace)
    }
  }
}

for (const seed of fixtures.seeds) {
  const smooth = runs.find(({ id }) => id === 'mid-braking-smooth-' + seed)
  const rough = runs.find(({ id }) => id === 'mid-braking-rough-' + seed)
  assert.equal(smooth.truth_and_gnss_sha256, rough.truth_and_gnss_sha256, 'Roughness pair ' + seed)
}

const source = new URL('src/', root)
const sourceHash = createHash('sha256')
for (const path of (await readdir(source, { recursive: true })).filter((path) => path.endsWith('.ts')).sort()) {
  sourceHash.update(path + '\0').update(await readFile(resolve(fileURLToPath(source), path))).update('\0')
}
const summary = summarize(runs)
await writeFile(resolve(destination, 'runs.json'), JSON.stringify({
  fixture_version: fixtures.version, core_source_sha256: sourceHash.digest('hex'), estimator,
  targets: fixtures.targets, trace_rate_hz: traceRateHz, runs,
}, null, 2) + '\n')

const summaryStats = ['p95_m', 'coverage_fraction', 'exit_abs_error_s', 'portal_to_fix_s', 'recovery_error_m']
const summaryTargets = ['position_target', 'exit_target', 'recovery_target']
const basicColumns = ['preset', 'method', 'runs', 'before_exit', 'too_late', 'missed']
await writeCsv(resolve(destination, 'summary.csv'), [
  ...basicColumns,
  ...summaryStats.flatMap((field) => ['median', 'min', 'max'].map((stat) => field + '_' + stat)),
  ...summaryTargets.flatMap((field) => [field + '_passed', field + '_scored']),
], summary.map((row) => [
  ...basicColumns.map((key) => row[key]), ...summaryStats.flatMap((key) => Object.values(row[key])),
  ...summaryTargets.flatMap((key) => Object.values(row[key])),
]))

await writeCsv(resolve(destination, 'exit-recovery.csv'), [
  'run', 'method', 'true_exit_trigger_s', 'side_exit_pass_s', 'exit_outcome', 'alert_trigger_s', 'alert_emitted_s',
  'alert_error_s', 'far_portal_s', 'recovery_fix_s', 'portal_to_fix_s', 'pre_fix_abs_error_m', 'correction_m',
  'abs_error_five_seconds_later_m',
], runs.flatMap((run) => TRACKING_METHODS.map((method) => {
  const { metrics, timeline } = run
  const { exit, recovery } = metrics.methods[method]
  return [
    run.id, method, metrics.true_exit_trigger_s, timeline.find(({ kind }) => kind === 'side_exit_pass').time_s,
    exit.outcome, exit.alert?.trigger_time_s, exit.alert?.emitted_time_s, exit.timing_error_s, metrics.far_portal_s,
    metrics.recovery_fix_s, recovery.portal_to_fix_s, recovery.pre_fix_abs_error_m, recovery.correction_m,
    recovery.abs_error_five_seconds_later_m,
  ]
})))

const rough = runs.find(({ id }) => id === 'mid-braking-rough-' + fixtures.trace_seed)
await writeEvaluationPlots(destination, rough, traces.get(rough.preset), braking)
console.log('Evaluated ' + runs.length + ' runs × ' + TRACKING_METHODS.length + ' methods. Wrote results to ' + destination)
