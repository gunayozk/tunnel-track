import { BEND_TRANSITION_M, type Bend } from '../scenarios/route.js'
import type { AlongTrackState } from './along-track.js'

export const ENTER_MPS2 = 0.15
export const LEAVE_MPS2 = 0.09
export const CONFIRM_S = 0.25
export const FILTER_DELAY_S = 0.28
export const BEND_LANDMARK_STD_M = 7
export const MIN_ASSOCIATION_M = 25
const REFERENCE_OFFSET_M = BEND_TRANSITION_M / 2
export const SPEED_UPDATE_S = 1.5

interface BendLandmark {
  readonly index: number
  readonly edge: 'entry' | 'exit'
  readonly position_m: number
}

interface BendObservation {
  readonly landmark?: BendLandmark
  readonly speed?: { readonly mps: number; readonly std_mps: number }
}

export class BendMatcher {
  private lateralBias = 0
  private calibrationSamples = 0
  private direction = 0
  private candidate: { direction: number; since_s: number } | undefined
  private activeBend: number | undefined
  private lastExitedBend = -1
  private lastSpeedUpdate = -Infinity

  constructor(private readonly bends: readonly Bend[]) {}

  observe(time_s: number, lateral_mps2: number, state: AlongTrackState, inOutage: boolean): BendObservation {
    if (this.bends.length === 0) return {}
    if (!inOutage && state.s_m < -10 && time_s > 0.5) {
      this.lateralBias += (lateral_mps2 - this.lateralBias) / ++this.calibrationSamples
    }

    const lateral = lateral_mps2 - this.lateralBias
    const magnitude = Math.abs(lateral)
    const direction = magnitude >= ENTER_MPS2 ? Math.sign(lateral) : magnitude <= LEAVE_MPS2 ? 0 : this.direction
    if (direction !== this.direction) {
      if (this.candidate?.direction !== direction) this.candidate = { direction, since_s: time_s }
      if (time_s - this.candidate.since_s < CONFIRM_S) return {}

      const elapsed = time_s - this.candidate.since_s + FILTER_DELAY_S
      this.candidate = undefined
      const previous = this.direction
      this.direction = direction
      if (previous === 0) {
        const landmark = this.matchEntry(direction, elapsed, state)
        this.activeBend = landmark?.index
        this.lastSpeedUpdate = time_s
        return inOutage ? { landmark } : {}
      }

      const active = this.activeBend
      this.activeBend = undefined
      if (active !== undefined && direction === 0) {
        this.lastExitedBend = active
        const position_m = this.bends[active].end_m - REFERENCE_OFFSET_M + elapsed * state.speed_mps
        return inOutage && this.inGate(position_m, state)
          ? { landmark: { index: active, edge: 'exit', position_m } }
          : {}
      }
      return {}
    }

    this.candidate = undefined
    if (!inOutage || this.activeBend === undefined || time_s - this.lastSpeedUpdate < SPEED_UPDATE_S) return {}
    const bend = this.bends[this.activeBend]
    // Use constant curvature away from both transitions, including the filter's response delay.
    const margin_m = BEND_TRANSITION_M + (FILTER_DELAY_S + CONFIRM_S) * state.speed_mps + 2 * state.position_std_m
    if (state.s_m < bend.start_m + margin_m || state.s_m > bend.end_m - margin_m) return {}

    const mps = Math.sqrt(magnitude * bend.radius_m)
    const std_mps = Math.hypot(0.45, 0.05 * bend.radius_m / (2 * mps))
    if (!Number.isFinite(std_mps)) return {}
    this.lastSpeedUpdate = time_s
    return { speed: { mps, std_mps } }
  }

  private matchEntry(direction: number, elapsed_s: number, state: AlongTrackState): BendLandmark | undefined {
    const candidates: BendLandmark[] = []
    for (let index = this.lastExitedBend + 1; index < this.bends.length; index++) {
      const bend = this.bends[index]
      const position_m = bend.start_m + REFERENCE_OFFSET_M + elapsed_s * state.speed_mps
      if (Math.sign(bend.angle_deg) === direction && this.inGate(position_m, state)) {
        candidates.push({ index, edge: 'entry', position_m })
      }
    }
    return candidates.length === 1 ? candidates[0] : undefined
  }

  private inGate(position_m: number, state: AlongTrackState): boolean {
    const gate_m = Math.max(MIN_ASSOCIATION_M, 3 * Math.hypot(state.position_std_m, BEND_LANDMARK_STD_M))
    return Math.abs(position_m - state.s_m) <= gate_m
  }
}

