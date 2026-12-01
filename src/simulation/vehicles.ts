import type { ScenarioConfig } from '../scenarios/config.js'
import { scenarioRandom } from '../scenarios/random.js'
import { APPROACH_M, MAX_BRAKING_MPS2, type Route } from '../scenarios/route.js'

export const VEHICLE_LENGTH_M = 4.5
export const MIN_GAP_M = 5
const FOLLOW_TIME_S = 1.5
const NORMAL_BRAKING_MPS2 = 2.5
const MAX_ACCEL_MPS2 = 1.6

export interface VehicleState {
  readonly id: string
  readonly s_m: number
  readonly speed_mps: number
}

export function followingGap(follower: VehicleState, leader: VehicleState): number {
  return leader.s_m - follower.s_m - VEHICLE_LENGTH_M
}

export function createTraffic(config: ScenarioConfig, route: Route): readonly VehicleState[] {
  if (config.traffic_count === 0) return []

  const random = scenarioRandom(config.seed, 3)
  const egoSpeed = config.initial_speed_kmh / 3.6
  const routeSpeed = Math.min(egoSpeed, ...route.bends.map((bend) => bend.speed_limit_mps))
  const factors = config.traffic_speed_factors?.slice() ?? []
  while (factors.length < config.traffic_count) {
    const factor = random.between(0.65, 0.95)
    if (!factors.includes(factor)) factors.push(factor)
  }
  factors.sort((left, right) => left - right)
  const speeds = factors.map((factor) => factor * routeSpeed)
  const firstClosingSpeed = egoSpeed - speeds[0]
  const minimumFirstGap = MIN_GAP_M + firstClosingSpeed ** 2 / (2 * NORMAL_BRAKING_MPS2)
  let s_m = -APPROACH_M
  return speeds.map((speed_mps, index) => {
    const defaultGap = index === 0
      ? minimumFirstGap + FOLLOW_TIME_S * egoSpeed + random.between(20, 90)
      : MIN_GAP_M + FOLLOW_TIME_S * speeds[index - 1] + random.between(10, 50)
    const gap = config.traffic_gaps_m?.[index] ?? defaultGap
    if (index === 0 && gap < minimumFirstGap) {
      throw new RangeError(`First traffic gap must be at least ${minimumFirstGap.toFixed(2)} m`)
    }
    s_m += VEHICLE_LENGTH_M + gap
    return { id: `traffic-${index + 1}`, s_m, speed_mps }
  })
}

function freeRoadSpeed(ego: VehicleState, initialSpeed: number, routeLength: number): number {
  const distance = ego.s_m / routeLength
  const down = Math.max(0, Math.min(1, (distance - 0.25) / 0.08))
  const up = Math.max(0, Math.min(1, (distance - 0.5) / 0.08))
  return initialSpeed * (1 - 0.2 * (down - up))
}

function curveStepLimit(ego: VehicleState, route: Route, dt: number): number {
  const bend = route.bends.find((candidate) => ego.s_m < candidate.end_m)
  if (!bend) return Infinity
  const remaining = bend.start_m - ego.s_m
  if (remaining <= 0) return bend.speed_limit_mps

  // Solve the braking envelope at the end of this trapezoidal motion step.
  const brakingStep = MAX_BRAKING_MPS2 * dt
  const limitSquared = bend.speed_limit_mps ** 2 + 2 * MAX_BRAKING_MPS2 * remaining
  const speedLimit = Math.sqrt((brakingStep / 2) ** 2 + limitSquared - brakingStep * ego.speed_mps) -
    brakingStep / 2
  return Math.max(bend.speed_limit_mps, speedLimit)
}

export function advanceEgo(
  ego: VehicleState,
  leader: VehicleState | undefined,
  initialSpeed: number,
  route: Route,
  dt: number,
): { vehicle: VehicleState; guardActive: boolean } {
  let target = freeRoadSpeed(ego, initialSpeed, route.length_m)
  let safeFollowingSpeed = Infinity
  let spacingLimit = Infinity
  if (leader) {
    const gap = followingGap(ego, leader)
    const excess = gap - MIN_GAP_M - FOLLOW_TIME_S * leader.speed_mps
    target = Math.min(target, Math.max(0, leader.speed_mps + excess / 2.5))

    // Keep enough spacing for future braking as well as for this integration step.
    const closing = ego.speed_mps - leader.speed_mps
    const available = Math.max(0, gap - MIN_GAP_M - closing * dt / 2)
    const halfBrakingStep = NORMAL_BRAKING_MPS2 * dt / 2
    const safeClosing = Math.sqrt(halfBrakingStep ** 2 + 2 * NORMAL_BRAKING_MPS2 * available) -
      halfBrakingStep
    safeFollowingSpeed = leader.speed_mps + safeClosing
    spacingLimit = Math.max(0, 2 * (gap - MIN_GAP_M) / dt + 2 * leader.speed_mps - ego.speed_mps)
  }

  const acceleration = Math.max(-NORMAL_BRAKING_MPS2, Math.min(MAX_ACCEL_MPS2, (target - ego.speed_mps) / 0.65))
  const proposedSpeed = Math.max(0, Math.min(
    ego.speed_mps + acceleration * dt, curveStepLimit(ego, route, dt), safeFollowingSpeed,
  ))
  const speed_mps = Math.min(proposedSpeed, spacingLimit)
  return {
    vehicle: { ...ego, s_m: ego.s_m + (ego.speed_mps + speed_mps) * dt / 2, speed_mps },
    guardActive: speed_mps < proposedSpeed - 1e-9,
  }
}
