import type { ScenarioConfig } from './config.js'
import { scenarioRandom } from './random.js'

export const APPROACH_M = 100
export const MAX_BRAKING_MPS2 = 4.5
export const LATERAL_ACCEL_TARGET_MPS2 = 1.8
const MIN_RADIUS_M = 100
export const BEND_TRANSITION_M = 10
const MIN_STRAIGHT_M = 10
const MAX_HEADING_SPAN_DEG = 150
const DEG_TO_RAD = Math.PI / 180

export interface Bend {
  readonly start_m: number
  readonly end_m: number
  readonly angle_deg: number
  readonly radius_m: number
  readonly speed_limit_mps: number
  readonly heading_at_start_rad: number
}

export interface RoutePose {
  readonly x_m: number
  readonly z_m: number
  readonly heading_rad: number
  readonly tangent_x: number
  readonly tangent_z: number
  readonly curvature_per_m: number
}

function headingRange(angles: readonly number[]): number {
  let heading = 0
  let minimum = 0
  let maximum = 0
  for (const angle of angles) {
    heading += angle
    minimum = Math.min(minimum, heading)
    maximum = Math.max(maximum, heading)
  }
  return maximum - minimum
}

function bendAngles(config: ScenarioConfig): readonly number[] {
  if (config.bend_angles_deg) {
    if (headingRange(config.bend_angles_deg) > MAX_HEADING_SPAN_DEG) {
      throw new RangeError('bend_angles_deg must keep the cumulative heading span within 150°')
    }
    return config.bend_angles_deg
  }
  const random = scenarioRandom(config.seed, 2)
  const magnitudes = Array.from({ length: config.curve_count }, () => Math.floor(random.between(30, 81)))
  for (let attempt = 0; attempt < 8; attempt++) {
    const angles = magnitudes.map((angle) => random.uniform() < 0.5 ? -angle : angle)
    if (headingRange(angles) <= MAX_HEADING_SPAN_DEG) return angles
  }
  const firstSign = random.uniform() < 0.5 ? -1 : 1
  const alternating = magnitudes.map((angle, index) => firstSign * (-1) ** index * angle)
  if (headingRange(alternating) <= MAX_HEADING_SPAN_DEG) return alternating

  // Steer toward zero and cap each turn at half the span to keep the route within bounds.
  let heading = 0
  return magnitudes.map((magnitude) => {
    const direction = heading === 0 ? firstSign : -Math.sign(heading)
    const angle = direction * Math.min(magnitude, MAX_HEADING_SPAN_DEG / 2)
    heading += angle
    return angle
  })
}

function smoothstep(fraction: number): number {
  return fraction ** 2 * (3 - 2 * fraction)
}

function integratedRamp(fraction: number): number {
  return BEND_TRANSITION_M * fraction ** 3 * (1 - 0.5 * fraction)
}

export class Route {
  readonly length_m: number
  readonly exit_m: number
  readonly bends: readonly Bend[]
  private readonly x: Float64Array
  private readonly z: Float64Array

  constructor(config: ScenarioConfig) {
    this.length_m = config.tunnel_length_m
    this.exit_m = 0.65 * this.length_m
    const angles = bendAngles(config)
    const angleSum = angles.reduce((sum, angle) => sum + Math.abs(angle) * DEG_TO_RAD, 0)
    const radiusBudget = (this.length_m - BEND_TRANSITION_M * angles.length - MIN_STRAIGHT_M * (angles.length + 1)) / angleSum
    const cruiseSpeed = config.initial_speed_kmh / 3.6
    const preferredRadius = Math.max(MIN_RADIUS_M, cruiseSpeed ** 2 / LATERAL_ACCEL_TARGET_MPS2)
    let radius = Math.min(preferredRadius, radiusBudget)
    let straight = (this.length_m - radius * angleSum - BEND_TRANSITION_M * angles.length) / (angles.length + 1)
    let start = straight
    const brakingDistance = (cruiseSpeed ** 2 - radius * LATERAL_ACCEL_TARGET_MPS2) / (2 * MAX_BRAKING_MPS2)
    if (brakingDistance > APPROACH_M + start) {
      // Dense, fast routes can need a longer entrance straight to reach the first bend speed.
      start = cruiseSpeed ** 2 / (2 * MAX_BRAKING_MPS2) - APPROACH_M
      const remaining = this.length_m - start - BEND_TRANSITION_M * angles.length
      radius = Math.min(preferredRadius, (remaining - MIN_STRAIGHT_M * angles.length) / angleSum)
      straight = (remaining - radius * angleSum) / angles.length
    }
    let heading = 0
    this.bends = angles.map((angle) => {
      const length = radius * Math.abs(angle) * DEG_TO_RAD + BEND_TRANSITION_M
      const bend = {
        start_m: start,
        end_m: start + length,
        angle_deg: angle,
        radius_m: radius,
        speed_limit_mps: Math.sqrt(radius * LATERAL_ACCEL_TARGET_MPS2),
        heading_at_start_rad: heading,
      }
      start = bend.end_m + straight
      heading += angle * DEG_TO_RAD
      return bend
    })

    // Integrate the exact tangent along s. Cache integer metres for fast random access.
    this.x = new Float64Array(this.length_m + 1)
    this.z = new Float64Array(this.length_m + 1)
    for (let metre = 1; metre <= this.length_m; metre++) {
      const [dx, dz] = this.integratePosition(metre - 1, metre)
      this.x[metre] = this.x[metre - 1] + dx
      this.z[metre] = this.z[metre - 1] + dz
    }
  }

  orientationAt(s_m: number): { heading_rad: number; curvature_per_m: number } {
    let heading = 0
    for (const bend of this.bends) {
      if (s_m < bend.start_m) break
      heading = bend.heading_at_start_rad + bend.angle_deg * DEG_TO_RAD
      if (s_m >= bend.end_m) continue

      const curvature = Math.sign(bend.angle_deg) / bend.radius_m
      const fromStart = s_m - bend.start_m
      const toEnd = bend.end_m - s_m
      if (fromStart < BEND_TRANSITION_M) {
        const fraction = fromStart / BEND_TRANSITION_M
        return {
          heading_rad: bend.heading_at_start_rad + curvature * integratedRamp(fraction),
          curvature_per_m: curvature * smoothstep(fraction),
        }
      }
      if (toEnd < BEND_TRANSITION_M) {
        const fraction = toEnd / BEND_TRANSITION_M
        return {
          heading_rad: heading - curvature * integratedRamp(fraction),
          curvature_per_m: curvature * smoothstep(fraction),
        }
      }
      return {
        heading_rad: bend.heading_at_start_rad + curvature * (fromStart - BEND_TRANSITION_M / 2),
        curvature_per_m: curvature,
      }
    }
    return { heading_rad: heading, curvature_per_m: 0 }
  }

  poseAt(s_m: number): RoutePose {
    const orientation = this.orientationAt(s_m)
    const tangentX = Math.cos(orientation.heading_rad)
    const tangentZ = -Math.sin(orientation.heading_rad)
    const anchor = Math.min(this.length_m, Math.max(0, Math.floor(s_m)))
    const [dx, dz] = s_m < 0 || s_m > this.length_m
      ? [(s_m - anchor) * tangentX, (s_m - anchor) * tangentZ]
      : this.integratePosition(anchor, s_m)
    return {
      ...orientation,
      x_m: this.x[anchor] + dx,
      z_m: this.z[anchor] + dz,
      tangent_x: tangentX,
      tangent_z: tangentZ,
    }
  }

  private integratePosition(start: number, end: number): readonly [number, number] {
    const left = this.orientationAt(start).heading_rad
    const middle = this.orientationAt((start + end) / 2).heading_rad
    const right = this.orientationAt(end).heading_rad
    const weight = (end - start) / 6
    return [
      weight * (Math.cos(left) + 4 * Math.cos(middle) + Math.cos(right)),
      -weight * (Math.sin(left) + 4 * Math.sin(middle) + Math.sin(right)),
    ]
  }
}
