import { readFileSync } from 'node:fs'
import { PositionTracker } from '../dist-core/estimation/position-tracker.js'
import { RunEvaluator } from '../dist-core/evaluation/run-evaluator.js'
import { defaultScenario } from '../dist-core/scenarios/config.js'
import { SAMPLE_RATE_HZ, Simulation } from '../dist-core/simulation/simulation.js'
import { followingGap } from '../dist-core/simulation/vehicles.js'

const configPath = process.argv[2]
const config = configPath
  ? JSON.parse(readFileSync(configPath, 'utf8'))
  : { ...defaultScenario(314159), tunnel_length_m: 2000 }
const simulation = new Simulation(config)
const tracker = new PositionTracker(simulation.route, simulation.config.sensors.mount_euler_deg, SAMPLE_RATE_HZ)
const evaluator = new RunEvaluator(simulation.route.exit_m)
const timeline = []
const trackingEvents = []
const packetCounts = { accel: 0, gnss_fix: 0, gnss_status: 0 }
let minimum_gap_m = Infinity

function record(frame) {
  const tracking = tracker.update(frame.packets)
  trackingEvents.push(...tracking.events)
  evaluator.record(frame, tracking)
  for (const event of frame.events) timeline.push(event)
  for (const packet of frame.packets) {
    packetCounts[packet.kind]++
    if (packet.kind === 'gnss_status') timeline.push(packet)
  }
  const vehicles = [frame.truth.ego, ...frame.truth.traffic]
  for (let index = 1; index < vehicles.length; index++) {
    minimum_gap_m = Math.min(minimum_gap_m, followingGap(vehicles[index - 1], vehicles[index]))
  }
}

record(simulation.initial)
for (let frame = simulation.step(); frame; frame = simulation.step()) record(frame)

console.log(JSON.stringify({
  config: simulation.config,
  bends: simulation.route.bends,
  minimum_gap_m: Number.isFinite(minimum_gap_m) ? minimum_gap_m : null,
  packet_counts: packetCounts,
  timeline,
  tracking_events: trackingEvents,
  metrics: evaluator.summarize(),
}, null, 2))
