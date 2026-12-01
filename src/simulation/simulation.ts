import { snapshotScenario, type Axes, type ResolvedScenarioConfig, type ScenarioConfig } from '../scenarios/config.js'
import { APPROACH_M, Route } from '../scenarios/route.js'
import { SimulatedAccelerometer } from '../sensors/accelerometer.js'
import { SimulatedGnss } from '../sensors/gnss.js'
import type { SensorPacket } from '../sensors/packets.js'
import { advanceEgo, createTraffic, type VehicleState } from './vehicles.js'

export const SAMPLE_RATE_HZ = 50
export const STEP_S = 1 / SAMPLE_RATE_HZ
const RECOVERY_TAIL_S = 15

export interface TruthFrame {
  readonly time_s: number
  readonly ego: VehicleState
  readonly traffic: readonly VehicleState[]
  readonly motion_mps2: Axes
}

export interface TimelineEvent {
  readonly kind: 'tunnel_entry' | 'side_exit_pass' | 'far_portal' | 'collision_guard' | 'finished'
  readonly time_s: number
}

export interface SimulationFrame {
  readonly truth: TruthFrame
  readonly packets: readonly SensorPacket[]
  readonly events: readonly TimelineEvent[]
}

export function truthCrossingTime(before: TruthFrame, after: TruthFrame, marker_m: number): number | null {
  if (before.ego.s_m >= marker_m || after.ego.s_m < marker_m) return null
  const distance = marker_m - before.ego.s_m
  const startSpeed = before.ego.speed_mps
  const crossingSpeed = Math.sqrt(Math.max(0, startSpeed ** 2 + 2 * after.motion_mps2[0] * distance))
  return before.time_s + 2 * distance / (startSpeed + crossingSpeed)
}

export class Simulation {
  readonly config: ResolvedScenarioConfig
  readonly route: Route
  readonly initial: SimulationFrame
  private tick = 0
  private readonly initialSpeed: number
  private readonly accelerometer: SimulatedAccelerometer
  private readonly gnss: SimulatedGnss
  private truth: TruthFrame
  private entryTime = Infinity
  private portalTime = Infinity
  private finished = false

  constructor(config: ScenarioConfig) {
    this.config = snapshotScenario(config)
    this.route = new Route(this.config)
    this.initialSpeed = this.config.initial_speed_kmh / 3.6
    this.accelerometer = new SimulatedAccelerometer(this.config)
    this.gnss = new SimulatedGnss(this.config)
    this.truth = {
      time_s: 0,
      ego: { id: 'ego', s_m: -APPROACH_M, speed_mps: this.initialSpeed },
      traffic: createTraffic(this.config, this.route),
      motion_mps2: [0, 0, 0],
    }
    this.initial = {
      truth: this.truth,
      packets: this.gnss.sample(0, true, this.truth.ego, this.entryTime, this.portalTime),
      events: [],
    }
  }

  step(): SimulationFrame | null {
    if (this.finished) return null

    const previous = this.truth
    const time = ++this.tick / SAMPLE_RATE_HZ
    const ego = advanceEgo(previous.ego, previous.traffic[0], this.initialSpeed, this.route, STEP_S)
    const traffic = previous.traffic.map((car) => ({ ...car, s_m: car.s_m + car.speed_mps * STEP_S }))
    const acceleration = (ego.vehicle.speed_mps - previous.ego.speed_mps) / STEP_S
    const midSpeed = (previous.ego.speed_mps + ego.vehicle.speed_mps) / 2
    const midDistance = previous.ego.s_m + (3 * previous.ego.speed_mps + ego.vehicle.speed_mps) * STEP_S / 8
    const curvature = this.route.orientationAt(midDistance).curvature_per_m
    const motion: Axes = [acceleration, midSpeed ** 2 * curvature, 0]
    const events: TimelineEvent[] = []
    const truth = { time_s: time, ego: ego.vehicle, traffic, motion_mps2: motion }

    const markCrossing = (kind: TimelineEvent['kind'], at_m: number): number | null => {
      const crossingTime = truthCrossingTime(previous, truth, at_m)
      if (crossingTime !== null) events.push({ kind, time_s: crossingTime })
      return crossingTime
    }

    this.entryTime = markCrossing('tunnel_entry', 0) ?? this.entryTime
    markCrossing('side_exit_pass', this.route.exit_m)
    this.portalTime = markCrossing('far_portal', this.route.length_m) ?? this.portalTime
    if (ego.guardActive) events.push({ kind: 'collision_guard', time_s: time })
    if (time >= this.portalTime + RECOVERY_TAIL_S) {
      this.finished = true
      events.push({ kind: 'finished', time_s: time })
    }

    this.truth = truth
    return {
      truth: this.truth,
      packets: [
        this.accelerometer.sample(previous.ego.s_m, ego.vehicle.s_m, time, STEP_S, motion),
        ...this.gnss.sample(time, this.tick % SAMPLE_RATE_HZ === 0, ego.vehicle, this.entryTime, this.portalTime),
      ],
      events,
    }
  }
}
