import assert from 'node:assert/strict'
import test from 'node:test'
import { AlongTrackFilter } from '../dist-core/estimation/along-track.js'
import { BendMatcher } from '../dist-core/estimation/bend-matcher.js'
import { ExitGuidance } from '../dist-core/estimation/exit-guidance.js'
import { PhoneMotionFilter } from '../dist-core/estimation/phone-motion.js'
import { PositionTracker, TRACKING_METHODS } from '../dist-core/estimation/position-tracker.js'
import { RunEvaluator } from '../dist-core/evaluation/run-evaluator.js'
import { defaultScenario } from '../dist-core/scenarios/config.js'
import { GRAVITY_MPS2, MountRotation } from '../dist-core/sensors/mount.js'
import { SAMPLE_RATE_HZ, Simulation, STEP_S } from '../dist-core/simulation/simulation.js'

const angles = [8, -12, 25]
const mount = new MountRotation(angles)
const preset = { ...defaultScenario(314159), tunnel_length_m: 2000, curve_count: 2, bend_angles_deg: [55, -65] }
const route = new Simulation(preset).route

function close(actual, expected, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `Expected ${actual} to be within ${tolerance} of ${expected}`)
}

function fix(time_s, s_m, speed_mps, quality = 'good', position_std_m = 3, speed_std_mps = 0.2) {
  return { kind: 'gnss_fix', time_s, s_m, speed_mps, quality, position_std_m, speed_std_mps }
}

function status(time_s, mode) {
  return { kind: 'gnss_status', time_s, mode }
}

function sample(time_s, forward, left = 0, up = 0) {
  return { kind: 'accel', time_s, dt_s: STEP_S, phone_mps2: mount.toPhone([forward, left, up + GRAVITY_MPS2]) }
}

test('low-pass suppresses vibration and compensates forward lag while retaining turn motion', () => {
  const filter = new PhoneMotionFilter(angles, SAMPLE_RATE_HZ)
  const trace = []
  for (let index = 0; index < 32 * SAMPLE_RATE_HZ; index++) {
    const time = index / SAMPLE_RATE_HZ
    const phase = 2 * Math.PI * 0.18 * time
    const clean = [1.2 * Math.sin(phase), -0.9 * Math.cos(phase), 0]
    const vibration = Math.sin(2 * Math.PI * 6 * time)
    const motion = filter.update(sample(time, clean[0] + 0.4 * vibration, clean[1] + 0.25 * vibration, vibration))
    trace.push({ clean, motion })
  }
  for (const key of ['vehicle_mps2', 'filtered_mps2']) {
    close(trace[0].motion[key][0], 0)
    close(trace[0].motion[key][1], -0.9)
    close(trace[0].motion[key][2], 0)
  }
  function errorRms(key, axis, lag = 0) {
    const start = 5 * SAMPLE_RATE_HZ
    let sum = 0
    for (let index = start; index < trace.length; index++) {
      sum += (trace[index].motion[key][axis] - trace[index - lag].clean[axis]) ** 2
    }
    return Math.sqrt(sum / (trace.length - start))
  }
  assert.ok(errorRms('filtered_mps2', 0) < errorRms('vehicle_mps2', 0) / 4)
  const forward = Array.from({ length: 26 }, (_, lag) => errorRms('filtered_mps2', 0, lag))
  assert.ok(forward.indexOf(Math.min(...forward)) / SAMPLE_RATE_HZ <= 0.06, 'Forward phase lead should limit timing lag')
  const lateral = Array.from({ length: 26 }, (_, lag) => errorRms('filtered_mps2', 1, lag))
  const bestLateral = Math.min(...lateral)
  const lateralLag = lateral.indexOf(bestLateral) / SAMPLE_RATE_HZ
  assert.ok(lateralLag >= 0.24 && lateralLag <= 0.34, `Lateral delay was ${lateralLag} s`)
  assert.ok(bestLateral < 0.04 && bestLateral < errorRms('vehicle_mps2', 1) / 4)
  assert.ok(errorRms('filtered_mps2', 2) < 0.025 * errorRms('vehicle_mps2', 2))
})

test('predicts ideal speed changes, stops within the step, and exposes quadratic bias drift', () => {
  const ideal = AlongTrackFilter.fromFix(fix(0, -30, 8))
  for (let index = 0; index < 5 * SAMPLE_RATE_HZ; index++) ideal.predict(STEP_S, 0.5)
  close(ideal.value.s_m, -30 + 8 * 5 + 0.25 * 5 ** 2)
  close(ideal.value.speed_mps, 10.5)
  for (let index = 0; index < 2 * SAMPLE_RATE_HZ; index++) ideal.predict(STEP_S, -2)
  close(ideal.value.s_m, 16.25 + 10.5 * 2 - 2 ** 2)
  close(ideal.value.speed_mps, 6.5)

  const stopping = AlongTrackFilter.fromFix(fix(0, 10, 0.01))
  stopping.predict(STEP_S, -2)
  close(stopping.value.s_m, 10.000025)
  assert.equal(stopping.value.speed_mps, 0)
  stopping.predict(STEP_S, -2)
  close(stopping.value.s_m, 10.000025)
  assert.ok(Number.isFinite(stopping.value.position_std_m))

  const drifting = AlongTrackFilter.fromFix(fix(0, 0, 10))
  const duration = 60
  const injectedBias = 0.035
  for (let index = 0; index < duration * SAMPLE_RATE_HZ; index++) drifting.predict(STEP_S, injectedBias)
  close(drifting.value.s_m - 10 * duration, injectedBias * duration ** 2 / 2)
  assert.equal(drifting.value.accel_bias_mps2, 0)
  assert.ok(drifting.value.position_std_m > 3)
})

test('GNSS corrects acceleration bias and leaves a finite positive covariance', () => {
  const filter = AlongTrackFilter.fromFix(fix(0, 0, 10, 'good', 0.08, 0.025))
  for (let index = 1; index <= 20 * SAMPLE_RATE_HZ; index++) {
    filter.predict(STEP_S, 0.045)
    if (index % SAMPLE_RATE_HZ === 0) {
      const time = index / SAMPLE_RATE_HZ
      filter.correct(fix(time, 10 * time, 10, 'good', 0.08, 0.025))
    }
    assert.ok(Number.isFinite(filter.value.position_std_m) && filter.value.position_std_m > 0)
  }
  close(filter.value.accel_bias_mps2, 0.045, 0.003)
  close(filter.value.speed_mps, 10, 0.01)
})

test('splits all methods from the same outage state and maps their positions through each turn', () => {
  for (const bend of route.bends) {
    const tracker = new PositionTracker(route, angles, SAMPLE_RATE_HZ)
    const start = bend.start_m + 15
    const left = Math.sign(bend.angle_deg) * 0.7
    tracker.update([status(0, 'good'), fix(0, start, 8)])
    const split = tracker.update([sample(STEP_S, 0.5, left), status(STEP_S, 'unavailable')])
    assert.equal(split.mode, 'dead_reckoning')
    assert.deepEqual(split.estimates.filtered, split.estimates.unfiltered)
    assert.deepEqual(split.estimates.filtered, split.estimates.constant_speed)
    assert.deepEqual(split.estimates.filtered, split.estimates.map_aided)
    let output = split
    for (let index = 2; index <= 3 * SAMPLE_RATE_HZ; index++) {
      output = tracker.update([sample(index / SAMPLE_RATE_HZ, 0.5, left)])
    }
    const state = output.estimates.filtered
    close(state.s_m, start + 8 * 3 + 0.25 * 3 ** 2)
    close(state.speed_mps, 9.5)
    close(state.heading_rad, route.orientationAt(state.s_m).heading_rad)
    close(output.motion.filtered_mps2[1], left)
    assert.equal(Math.sign(state.heading_rad - bend.heading_at_start_rad), Math.sign(left))
    close(output.estimates.constant_speed.speed_mps, split.estimates.filtered.speed_mps)
    assert.ok(output.estimates.constant_speed.s_m < state.s_m)
  }
})

test('requires a sustained, uniquely associated lateral signal before applying a bend landmark', () => {
  const bend = route.bends[0]
  const state = { s_m: bend.start_m + 10, speed_mps: 12, position_std_m: 4, accel_bias_mps2: 0 }
  const probe = (matcher, values) =>
    values.map((value, index) => matcher.observe(index * STEP_S, value, state, true)).filter(({ landmark }) => landmark)
  const brief = [...Array(8).fill(0.7), ...Array(20).fill(0)]
  const turn = Array(25).fill(0.7)
  assert.equal(probe(new BendMatcher([bend]), brief).length, 0)
  assert.equal(probe(new BendMatcher([bend]), turn.map((value) => -value)).length, 0)
  assert.equal(probe(new BendMatcher([bend, { ...bend, start_m: bend.start_m + 15 }]), turn).length, 0)
  assert.equal(probe(new BendMatcher([bend]), turn).length, 1)
})

test('bend landmarks reduce drift on a matched drive and leave a straight drive unchanged', () => {
  for (const curveCount of [0, 2]) {
    const sim = new Simulation({ ...defaultScenario(314159), tunnel_length_m: 2000, curve_count: curveCount })
    const tracker = new PositionTracker(sim.route, sim.config.sensors.mount_euler_deg, SAMPLE_RATE_HZ)
    const evaluator = new RunEvaluator(sim.route.exit_m)
    const matches = []
    for (let frame = sim.initial; frame; frame = sim.step()) {
      const tracking = tracker.update(frame.packets)
      evaluator.record(frame, tracking)
      for (const event of tracking.events) {
        if (event.kind !== 'bend_matched') continue
        const bend = sim.route.bends[event.bend_index]
        close(frame.truth.ego.s_m, event.edge === 'entry' ? bend.start_m : bend.end_m, 20)
        matches.push([event.bend_index, event.edge])
      }
    }
    const { map_aided: aided, filtered } = evaluator.summarize().methods
    if (curveCount === 0) {
      assert.deepEqual(aided, filtered)
      assert.equal(matches.length, 0)
    } else {
      assert.deepEqual(matches, [[0, 'entry'], [0, 'exit'], [1, 'entry'], [1, 'exit']])
      assert.ok(aided.outage.position_p95_m < filtered.outage.position_p95_m / 4)
      assert.ok(Math.abs(aided.exit.timing_error_s) < 3)
      assert.equal(aided.exit.outcome, 'before_exit')
    }
  }
})

test('weights degraded fixes by reported accuracy and rejects stale and duplicate packets', () => {
  const updateWith = (std) => {
    const tracker = new PositionTracker(route, angles, SAMPLE_RATE_HZ)
    tracker.update([status(0, 'good'), fix(0, -100, 10)])
    const result = tracker.update([status(1, 'fading'), fix(1, -75, 10, 'degraded', std)])
    assert.equal(result.mode, 'fading')
    const rejected = tracker.update([status(0.9, 'unavailable'), fix(1, 200, 10), sample(1, 5)])
    assert.equal(rejected.rejected_packets, 3)
    assert.deepEqual(rejected.estimates, result.estimates)
    return result.estimates.filtered.s_m
  }
  assert.ok(updateWith(3) > updateWith(12))
})

test('reacquires from two coherent fixes after rejecting degraded and inconsistent fixes', () => {
  const tracker = new PositionTracker(route, angles, SAMPLE_RATE_HZ)
  tracker.update([status(0, 'good'), fix(0, -100, 5)])
  tracker.update([sample(STEP_S, 0.3), status(STEP_S, 'unavailable')])
  for (let index = 2; index <= 60 * SAMPLE_RATE_HZ; index++) {
    tracker.update([sample(index / SAMPLE_RATE_HZ, 0.3)])
  }
  const degraded = tracker.update([status(60, 'reacquiring'), fix(60, 200, 5, 'degraded', 12, 0.8)])
  assert.equal(degraded.mode, 'reacquiring')
  assert.ok(degraded.estimates.filtered.s_m - 200 > 500)
  const candidate = tracker.update([status(61, 'returned'), fix(61, 205, 5)])
  const outlier = tracker.update([fix(62, 1000, 5)])
  const newCandidate = tracker.update([fix(63, 215, 5)])
  for (const result of [candidate, outlier, newCandidate]) {
    assert.equal(result.mode, 'reacquiring')
    assert.ok(!result.events.some((event) => event.kind === 'recovered'))
  }
  const recovered = tracker.update([fix(64, 220, 5)])
  assert.equal(recovered.mode, 'gnss')
  const correction = recovered.events.find((event) => event.kind === 'recovered')
  assert.equal(correction.time_s, 64)
  assert.ok(correction.corrections.filtered.delta_m < -500)
  assert.ok(Math.abs(recovered.estimates.filtered.s_m - 220) < 2)
  assert.ok(recovered.estimates.filtered.position_std_m < degraded.estimates.filtered.position_std_m)
})

test('requires consecutive returning fixes after a missing fix', () => {
  const tracker = new PositionTracker(route, angles, SAMPLE_RATE_HZ)
  tracker.update([status(0, 'good'), fix(0, 0, 10)])
  tracker.update([status(1, 'unavailable')])
  tracker.update([status(2, 'returned'), fix(2, 20, 10)])
  assert.equal(tracker.update([fix(4, 40, 10)]).mode, 'reacquiring')
  assert.equal(tracker.update([fix(5, 50, 10)]).mode, 'gnss')
})

test('interpolates a one-shot alert and scores early, physically late, and missed alerts', () => {
  const guidance = new ExitGuidance(40)
  assert.equal(guidance.observe({ time_s: 0, s_m: 25 }), undefined)
  assert.deepEqual(guidance.observe({ time_s: 2, s_m: 45 }), {
    trigger_time_s: 1.5, emitted_time_s: 2, estimated_s_m: 45,
  })
  assert.equal(guidance.observe({ time_s: 3, s_m: 35 }), undefined)
  assert.equal(guidance.observe({ time_s: 4, s_m: 45 }), undefined)

  const evaluation = new RunEvaluator(100)
  for (let time = 0; time <= 15; time++) {
    const s_m = 20 + 10 * time
    const events = []
    if (time === 1) events.push({ kind: 'outage_started', time_s: time })
    if (time === 2 || time === 8) {
      events.push({
        kind: 'exit_alert',
        method: time === 2 ? 'filtered' : 'unfiltered',
        alert: { trigger_time_s: time - 0.5, emitted_time_s: time, estimated_s_m: 45 },
      })
    }
    if (time === 10) {
      const correction = { s_before_m: s_m + 10, s_after_m: s_m + 5, delta_m: -5 }
      events.push({ kind: 'recovered', time_s: time, corrections: {
        map_aided: correction, filtered: correction, unfiltered: correction, constant_speed: correction,
      } })
    }
    const estimate = { s_m: s_m + 5, speed_mps: 11, position_std_m: 1 }
    const truth = { time_s: time, ego: { s_m, speed_mps: 10 }, motion_mps2: [0, 0, 0] }
    evaluation.record({ truth, events: time === 10 ? [{ kind: 'far_portal', time_s: 9.5 }] : [] }, {
      estimates: { map_aided: estimate, filtered: estimate, unfiltered: estimate, constant_speed: estimate }, events, motion: null,
    })
  }
  const result = evaluation.summarize()
  close(result.true_exit_trigger_s, 2)
  assert.equal(result.methods.filtered.exit.outcome, 'before_exit')
  close(result.methods.filtered.exit.timing_error_s, -0.5)
  close(result.methods.filtered.exit.alert.true_distance_remaining_m, 60)
  assert.equal(result.methods.unfiltered.exit.outcome, 'too_late')
  close(result.methods.unfiltered.exit.timing_error_s, 5.5)
  assert.equal(result.methods.constant_speed.exit.outcome, 'missed')
  assert.equal(result.methods.constant_speed.exit.timing_error_s, null)
  for (const method of TRACKING_METHODS) {
    const { outage, recovery } = result.methods[method]
    assert.equal(outage.samples, 9)
    for (const field of ['position_mae_m', 'position_rmse_m', 'position_p95_m', 'position_peak_m']) {
      close(outage[field], 5)
    }
    close(outage.speed_mae_mps, 1)
    close(outage.position_95_coverage, 0)
    assert.deepEqual(recovery, {
      portal_to_fix_s: 0.5, pre_fix_abs_error_m: 10, correction_m: -5, abs_error_five_seconds_later_m: 5,
    })
  }
})

test('scores matched roughness runs with a shared outage interval and no estimator truth input', () => {
  const run = (road_roughness) => {
    const sim = new Simulation({ ...preset, road_roughness })
    const tracker = new PositionTracker(sim.route, sim.config.sensors.mount_euler_deg, SAMPLE_RATE_HZ)
    const evaluator = new RunEvaluator(sim.route.exit_m)
    const alerts = new Set()
    for (let frame = sim.initial; frame; frame = sim.step()) {
      const tracked = tracker.update(frame.packets)
      assert.equal(tracked.rejected_packets, 0)
      evaluator.record(frame, tracked)
      for (const event of tracked.events) {
        if (event.kind === 'exit_alert') {
          assert.ok(!alerts.has(event.method))
          alerts.add(event.method)
        }
      }
    }
    return evaluator.summarize()
  }
  const smooth = run(1)
  const rough = run(10)
  assert.deepEqual(rough.recovery_fix_s, smooth.recovery_fix_s)
  assert.deepEqual(rough.true_exit_trigger_s, smooth.true_exit_trigger_s)
  assert.ok(rough.acceleration.raw_error_rms_mps2[2] > 4 * smooth.acceleration.raw_error_rms_mps2[2])
  assert.ok(rough.acceleration.filtered_error_rms_mps2[2] < 0.25 * rough.acceleration.raw_error_rms_mps2[2])
  for (const method of TRACKING_METHODS) {
    assert.equal(rough.methods[method].outage.samples, rough.acceleration.samples)
    assert.ok(rough.methods[method].recovery.abs_error_five_seconds_later_m < 15)
  }
})
