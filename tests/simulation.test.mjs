import assert from 'node:assert/strict'
import test from 'node:test'
import { defaultScenario, snapshotScenario } from '../dist-core/scenarios/config.js'
import { LATERAL_ACCEL_TARGET_MPS2, MAX_BRAKING_MPS2 } from '../dist-core/scenarios/route.js'
import { SimulatedAccelerometer } from '../dist-core/sensors/accelerometer.js'
import { GRAVITY_MPS2, MountRotation } from '../dist-core/sensors/mount.js'
import { SAMPLE_RATE_HZ, Simulation, STEP_S } from '../dist-core/simulation/simulation.js'
import { followingGap, MIN_GAP_M } from '../dist-core/simulation/vehicles.js'

const preset = { ...defaultScenario(314159), tunnel_length_m: 500 }
const tightBends = {
  ...preset, initial_speed_kmh: 120, curve_count: 3, bend_angles_deg: [80, -80, 80],
}
const densestBends = {
  ...tightBends, curve_count: 7, bend_angles_deg: [80, -80, 80, -80, 80, -80, 80],
}

function close(actual, expected, tolerance = 1e-9) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `Expected ${actual} to be within ${tolerance} of ${expected}`)
}

function* frames(simulation) {
  yield simulation.initial
  for (let frame = simulation.step(); frame; frame = simulation.step()) yield frame
}

test('validates settings and preserves reproducible defaults and snapshots', () => {
  assert.deepEqual(defaultScenario(17), defaultScenario(17))
  assert.equal(defaultScenario(17).initial_speed_kmh, 60)
  assert.equal(defaultScenario(17).curve_count, 3)
  assert.equal(defaultScenario(17).traffic_count, 3)
  const startingLengths = new Set(Array.from({ length: 100 }, (_, seed) => defaultScenario(seed).tunnel_length_m))
  assert.deepEqual(startingLengths, new Set(Array.from({ length: 11 }, (_, index) => 1500 + 50 * index)))
  for (const settings of [
    { tunnel_length_m: 450 }, { tunnel_length_m: 501 }, { tunnel_length_m: 5050 },
    { initial_speed_kmh: 24 }, { initial_speed_kmh: 121 }, { traffic_count: 6 },
    { road_roughness: 0 }, { road_roughness: 11 }, { curve_count: 8 }, { seed: -1 },
    { bend_angles_deg: [82] }, { traffic_gaps_m: [5, 10] },
  ]) {
    assert.throws(() => new Simulation({ ...preset, ...settings }), RangeError)
  }
  const angles = [65]
  const simulation = new Simulation({ ...preset, curve_count: 1, bend_angles_deg: angles })
  angles[0] = -35
  assert.equal(simulation.config.bend_angles_deg[0], 65)
  assert.equal(simulation.route.bends[0].angle_deg, 65)
})

test('builds the requested seeded bends, with continuous pose and signed heading change', () => {
  const straight = new Simulation({ ...preset, curve_count: 0 }).route
  assert.deepEqual(straight.bends, [])
  close(straight.poseAt(400).x_m, 400)
  close(straight.poseAt(-100).x_m, -100)
  close(straight.poseAt(650).x_m, 650)

  const route = new Simulation(tightBends).route
  assert.deepEqual(route.bends.map((bend) => bend.angle_deg), [80, -80, 80])
  for (const bend of route.bends) {
    assert.ok(bend.start_m >= 10 - 1e-9 && bend.end_m <= 490 + 1e-9)
    assert.ok(bend.radius_m >= 100)
    close(route.poseAt(bend.end_m).heading_rad - route.poseAt(bend.start_m).heading_rad, bend.angle_deg * Math.PI / 180)
    close(route.poseAt(bend.start_m).curvature_per_m, 0)
    close(route.poseAt(bend.end_m).curvature_per_m, 0)
    close(route.poseAt((bend.start_m + bend.end_m) / 2).curvature_per_m, Math.sign(bend.angle_deg) / bend.radius_m)
    for (const distance of [bend.start_m, bend.start_m + 10, bend.end_m - 10, bend.end_m]) {
      const before = route.poseAt(distance - 0.001)
      const after = route.poseAt(distance + 0.001)
      close(Math.hypot(after.x_m - before.x_m, after.z_m - before.z_m), 0.002, 1e-7)
      close(before.curvature_per_m, after.curvature_per_m, 1e-7)
    }
  }

  for (let count = 1; count <= 7; count++) {
    const config = { ...preset, curve_count: count, seed: 57082 }
    const generated = new Simulation(config).route
    assert.equal(generated.bends.length, count)
    assert.deepEqual(generated.bends, new Simulation(config).route.bends)
    assert.notDeepEqual(generated.bends, new Simulation({ ...config, seed: 1 }).route.bends)
    const headings = [0]
    for (const bend of generated.bends) {
      assert.ok(Math.abs(bend.angle_deg) >= 30 && Math.abs(bend.angle_deg) <= 80)
      headings.push(headings.at(-1) + bend.angle_deg)
    }
    assert.ok(Math.max(...headings) - Math.min(...headings) <= 150)
  }
})

test('starts at the selected speed and respects bend speed and spacing limits at the boundaries', () => {
  const scenarios = [
    { ...tightBends, traffic_count: 3 },
    { ...tightBends, traffic_count: 0 },
    { ...densestBends, traffic_count: 5 },
    { ...densestBends, traffic_count: 0 },
    { ...preset, traffic_count: 1, initial_speed_kmh: 25 },
    { ...preset, tunnel_length_m: 5000, road_roughness: 10, traffic_count: 2, initial_speed_kmh: 25 },
  ]
  for (const config of scenarios) {
    const simulation = new Simulation(config)
    const start = simulation.initial.truth
    assert.equal(start.ego.s_m, -100)
    close(start.ego.speed_mps, config.initial_speed_kmh / 3.6)
    let previous = start
    let sawBraking = false
    let sawCorner = false
    let finished = false
    for (const frame of frames(simulation)) {
      const { ego, traffic, motion_mps2: [forward, lateral] } = frame.truth
      assert.equal(traffic.length, config.traffic_count)
      assert.ok(ego.s_m >= previous.ego.s_m && ego.speed_mps >= 0)
      assert.ok(forward >= -MAX_BRAKING_MPS2 - 1e-8, `Braking was ${forward} m/s²`)
      assert.ok(Math.abs(lateral) <= LATERAL_ACCEL_TARGET_MPS2 + 1e-10, `Lateral acceleration was ${lateral} m/s²`)
      assert.ok(!frame.events.some((event) => event.kind === 'collision_guard'))
      sawBraking ||= forward < -0.1
      sawCorner ||= Math.abs(lateral) > 0.1
      finished ||= frame.events.some((event) => event.kind === 'finished')
      if (frame.truth.time_s > 0) close(ego.speed_mps - previous.ego.speed_mps, forward * STEP_S)
      for (let index = 0; index < traffic.length; index++) {
        const car = traffic[index]
        assert.equal(car.speed_mps, start.traffic[index].speed_mps)
        assert.ok(car.speed_mps < start.ego.speed_mps)
        const follower = index ? traffic[index - 1] : ego
        assert.ok(followingGap(follower, car) >= MIN_GAP_M - 1e-9)
      }
      previous = frame.truth
    }
    assert.ok(sawBraking && sawCorner && finished)
    assert.equal(simulation.step(), null)
  }
})

test('publishes a dated GNSS fade, a gap and an ordered return while acceleration continues', () => {
  const log = Array.from(frames(new Simulation(preset)))
  const events = log.flatMap((frame) => frame.events)
  assert.deepEqual(events.map((event) => event.kind), ['tunnel_entry', 'side_exit_pass', 'far_portal', 'finished'])
  const [entry, , portal, finished] = events.map((event) => event.time_s)
  const packets = log.flatMap((frame) => frame.packets)
  const statuses = packets.filter((packet) => packet.kind === 'gnss_status')
  assert.deepEqual(statuses.map((packet) => packet.mode), ['good', 'fading', 'unavailable', 'reacquiring', 'returned'])
  const [, fade, loss, returning, returned] = statuses
  for (const [status, expected] of [[fade, entry], [loss, entry + 3], [returning, portal + 2], [returned, portal + 4]]) {
    assert.ok(status.time_s >= expected && status.time_s - expected <= STEP_S + 1e-9)
  }
  assert.ok(finished - portal >= 15)
  const fixes = packets.filter((packet) => packet.kind === 'gnss_fix')
  for (const fix of fixes) {
    assert.ok(Number.isInteger(fix.time_s))
    assert.ok(fix.time_s < loss.time_s || fix.time_s >= returning.time_s)
    const degraded = (fix.time_s >= fade.time_s && fix.time_s < loss.time_s) ||
      (fix.time_s >= returning.time_s && fix.time_s < returned.time_s)
    assert.equal(fix.quality, degraded ? 'degraded' : 'good')
    assert.equal(fix.position_std_m, degraded ? 12 : 3)
  }
  assert.ok(fixes.some((fix) => fix.time_s >= returned.time_s))
  const samples = packets.filter((packet) => packet.kind === 'accel')
  assert.equal(samples.length, Math.round(finished * SAMPLE_RATE_HZ))
  assert.ok(samples.some((packet) => packet.time_s > loss.time_s && packet.time_s < returning.time_s))
})

test('simulates positive-up gravity in a rotated phone and signed vehicle acceleration', () => {
  const config = snapshotScenario({
    ...tightBends,
    sensors: { accel_white_noise_mps2: 0, accel_bias_std_mps2: 0, accel_bias_walk_mps2_per_sqrt_s: 0 },
  })
  const mount = new MountRotation(config.sensors.mount_euler_deg)
  const accelerometer = new SimulatedAccelerometer(config)
  const stationary = accelerometer.sample(-100, -100, STEP_S, STEP_S, [0, 0, 0])
  const [x, y, z] = mount.toVehicle(stationary.phone_mps2)
  close(x, 0)
  close(y, 0)
  close(z, GRAVITY_MPS2)
  const motion = [-2, 1, 0]
  const sample = accelerometer.sample(-100, -99.9, 2 * STEP_S, STEP_S, motion)
  const vehicle = mount.toVehicle(sample.phone_mps2)
  close(vehicle[0], motion[0])
  close(vehicle[1], motion[1])
  close(vehicle[2], motion[2] + GRAVITY_MPS2)

  const lateral = Array.from(frames(new Simulation({ ...tightBends, traffic_count: 0 })))
    .map((frame) => frame.truth.motion_mps2[1])
  assert.ok(lateral.some((value) => value > 1) && lateral.some((value) => value < -1))
})

test('replays truth and packets exactly and isolates roughness from driving and GNSS', () => {
  const config = { ...preset, road_roughness: 1 }
  const smooth = Array.from(frames(new Simulation(config)))
  assert.deepEqual(smooth, Array.from(frames(new Simulation(config))))
  const rough = Array.from(frames(new Simulation({ ...config, road_roughness: 10 })))
  assert.equal(smooth.length, rough.length)
  const mount = new MountRotation(snapshotScenario(config).sensors.mount_euler_deg)
  let smoothEnergy = 0
  let roughEnergy = 0
  for (let index = 0; index < smooth.length; index++) {
    assert.deepEqual(smooth[index].truth, rough[index].truth)
    assert.deepEqual(smooth[index].events, rough[index].events)
    assert.deepEqual(
      smooth[index].packets.filter((packet) => packet.kind !== 'accel'),
      rough[index].packets.filter((packet) => packet.kind !== 'accel'),
    )
    if (index > 0) {
      smoothEnergy += (mount.toVehicle(smooth[index].packets[0].phone_mps2)[2] - GRAVITY_MPS2) ** 2
      roughEnergy += (mount.toVehicle(rough[index].packets[0].phone_mps2)[2] - GRAVITY_MPS2) ** 2
    }
  }
  assert.ok(Math.sqrt(roughEnergy / smoothEnergy) > 4, 'Roughness should raise vibration RMS')
})

test('rough road vibration adds no net speed change when the bumps have settled', () => {
  const config = snapshotScenario({
    ...preset,
    road_roughness: 10,
    sensors: { accel_white_noise_mps2: 0, accel_bias_std_mps2: 0, accel_bias_walk_mps2_per_sqrt_s: 0 },
  })
  const mount = new MountRotation(config.sensors.mount_euler_deg)
  const accelerometer = new SimulatedAccelerometer(config)
  const velocityChange = [0, 0, 0]
  let peakUp = 0
  let distance = -100
  for (let tick = 1; tick <= 11 * SAMPLE_RATE_HZ; tick++) {
    const nextDistance = tick <= 10 * SAMPLE_RATE_HZ ? distance + 20 * STEP_S : distance
    const sample = accelerometer.sample(distance, nextDistance, tick * STEP_S, STEP_S, [0, 0, 0])
    const [forward, lateral, up] = mount.toVehicle(sample.phone_mps2)
    const vertical = up - GRAVITY_MPS2
    velocityChange[0] += forward * STEP_S
    velocityChange[1] += lateral * STEP_S
    velocityChange[2] += vertical * STEP_S
    peakUp = Math.max(peakUp, Math.abs(vertical))
    distance = nextDistance
  }
  assert.ok(peakUp > 0.5)
  for (const change of velocityChange) close(change, 0)
})
