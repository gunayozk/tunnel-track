import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { writeFileSync, mkdtempSync, rmSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import test from 'node:test'
import { RunPlayback } from '../dist-core/playback/run-playback.js'
import { defaultScenario } from '../dist-core/scenarios/config.js'

const clean = {
  ...defaultScenario(314159),
  tunnel_length_m: 500,
  initial_speed_kmh: 25,
  curve_count: 0,
  traffic_count: 0,
  road_roughness: 1,
}
const rough = {
  ...clean,
  tunnel_length_m: 5000,
  initial_speed_kmh: 120,
  curve_count: 7,
  traffic_count: 5,
  road_roughness: 10,
}

function cli(config) {
  const directory = mkdtempSync(join(tmpdir(), 'tunnel-playback-'))
  const scenario = join(directory, 'scenario.json')
  try {
    writeFileSync(scenario, JSON.stringify(config))
    const cliPath = new URL('../scripts/simulate.mjs', import.meta.url)
    const { stdout, stderr, status } = spawnSync(process.execPath, ['scripts/simulate.mjs', scenario], {
      cwd: new URL('../', cliPath), encoding: 'utf8',
    })
    assert.equal(status, 0, stderr)
    return JSON.parse(stdout)
  } finally {
    rmSync(directory, { recursive: true, force: true })
  }
}

function play(config, rate, intervals) {
  const timeline = []
  const trackingEvents = []
  const playback = new RunPlayback(config, rate, ({ simulation, tracking }) => {
    timeline.push(...simulation.events, ...simulation.packets.filter(({ kind }) => kind === 'gnss_status'))
    trackingEvents.push(...tracking.events)
  })
  let frames = 0
  while (playback.state !== 'finished' && frames < 120_000) {
    playback.advance(intervals[frames++ % intervals.length])
  }
  assert.equal(playback.state, 'finished')
  return { playback, timeline, trackingEvents }
}

test('both browser rates preserve CLI events, bend geometry and full-run metrics at the slider limits', () => {
  for (const config of [clean, rough]) {
    const reference = cli(config)
    for (const rate of [1, 4]) {
      const { playback, timeline, trackingEvents } = play(config, rate, [0.006, 0.021, 0.015, 0.48])
      assert.deepEqual(playback.simulation.route.bends, reference.bends)
      assert.deepEqual(timeline, reference.timeline)
      assert.deepEqual(trackingEvents, reference.tracking_events)
      assert.deepEqual(playback.metrics, reference.metrics)
    }
  }
})

test('pause preserves the accumulated fraction and a foreground frame has bounded work', () => {
  const frames = []
  const run = new RunPlayback(clean, 4, (frame) => frames.push(frame.simulation.truth.time_s))
  assert.deepEqual(frames, [0])
  run.advance(0.003)
  assert.equal(run.previous, run.current)
  assert.equal(run.fraction, 0.6)
  run.togglePause()
  run.advance(60)
  assert.equal(run.fraction, 0.6)
  assert.deepEqual(frames, [0])
  run.togglePause()
  run.advance(0.003)
  assert.deepEqual(frames, [0, 0.02])
  run.advance(60)
  assert.equal(frames.at(-1), 0.42)
  assert.equal(frames.length, 22)

  const replay = new RunPlayback(clean, 1, () => {})
  assert.deepEqual(replay.simulation.initial, run.simulation.initial)
  assert.equal(replay.current.simulation.truth.ego.s_m, -100)
  assert.equal(replay.current.simulation.truth.ego.speed_mps * 3.6, 25)
})
