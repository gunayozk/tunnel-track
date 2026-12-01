import type { Axes } from '../scenarios/config.js'
import type { Route } from '../scenarios/route.js'
import type { GnssFix, GnssMode, GnssStatus, SensorPacket } from '../sensors/packets.js'
import { AlongTrackFilter, type AlongTrackState } from './along-track.js'
import { BEND_LANDMARK_STD_M, BendMatcher } from './bend-matcher.js'
import { EXIT_LEAD_M, ExitGuidance, type ExitAlert } from './exit-guidance.js'
import { PhoneMotionFilter, type PhoneMotion } from './phone-motion.js'

export const TRACKING_METHODS = ['map_aided', 'filtered', 'unfiltered', 'constant_speed'] as const
export type TrackingMethod = typeof TRACKING_METHODS[number]
export const PRIMARY_TRACKING_METHOD = 'map_aided'
export type TrackerMode = 'waiting' | 'gnss' | 'fading' | 'dead_reckoning' | 'reacquiring'
type TrackMap<T> = Record<TrackingMethod, T>

export interface TrackEstimate extends AlongTrackState {
  readonly time_s: number
  readonly x_m: number
  readonly z_m: number
  readonly heading_rad: number
}

export interface RecoveryCorrection {
  readonly s_before_m: number | null
  readonly s_after_m: number
  readonly delta_m: number | null
}

export type TrackingEvent =
  | { readonly kind: 'outage_started'; readonly time_s: number }
  | { readonly kind: 'recovered'; readonly time_s: number; readonly corrections: TrackMap<RecoveryCorrection> }
  | { readonly kind: 'bend_matched'; readonly time_s: number; readonly bend_index: number; readonly edge: 'entry' | 'exit'; readonly delta_m: number }
  | { readonly kind: 'exit_alert'; readonly method: TrackingMethod; readonly alert: ExitAlert }

export interface TrackingFrame {
  readonly mode: TrackerMode
  readonly sensor_mode: GnssMode | null
  readonly estimates: TrackMap<TrackEstimate | null>
  readonly motion: PhoneMotion | null
  readonly events: readonly TrackingEvent[]
  readonly rejected_packets: number
}

const PACKET_ORDER: Record<SensorPacket['kind'], number> = { accel: 0, gnss_status: 1, gnss_fix: 2 }

export function mapTracks<T>(map: (method: TrackingMethod) => T): TrackMap<T> {
  return { map_aided: map('map_aided'), filtered: map('filtered'), unfiltered: map('unfiltered'), constant_speed: map('constant_speed') }
}

function fixesAgree(first: GnssFix, second: GnssFix): boolean {
  const dt = second.time_s - first.time_s
  if (dt <= 0 || dt > 1.5) return false
  const motion = dt * (first.speed_mps + second.speed_mps) / 2
  const uncertainty = Math.hypot(
    first.position_std_m, second.position_std_m, dt * first.speed_std_mps / 2, dt * second.speed_std_mps / 2,
  )
  return Math.abs(second.s_m - first.s_m - motion) <= Math.max(1, 3 * uncertainty)
}

export class PositionTracker {
  private readonly rateStep: number
  private readonly motionFilter: PhoneMotionFilter
  private readonly bendMatcher: BendMatcher
  private readonly guidance: TrackMap<ExitGuidance>
  private filters: TrackMap<AlongTrackFilter> | undefined
  private stateTime = 0
  private packetTime = -Infinity
  private packetOrder = -1
  private sensorMode: GnssMode | null = null
  private motion: PhoneMotion | null = null
  private inOutage = false
  private candidateFix: GnssFix | undefined

  constructor(
    private readonly route: Pick<Route, 'exit_m' | 'poseAt'> & Partial<Pick<Route, 'bends'>>,
    mount_euler_deg: Axes,
    sampleRateHz: number,
  ) {
    this.rateStep = 1 / sampleRateHz
    this.motionFilter = new PhoneMotionFilter(mount_euler_deg, sampleRateHz)
    this.bendMatcher = new BendMatcher(route.bends ?? [])
    this.guidance = mapTracks(() => new ExitGuidance(route.exit_m - EXIT_LEAD_M))
  }

  update(packets: readonly SensorPacket[]): TrackingFrame {
    const events: TrackingEvent[] = []
    let rejected = 0
    for (const packet of packets) {
      if (!this.acceptPacket(packet)) {
        rejected++
        continue
      }
      if (packet.kind === 'accel') {
        this.predictTo(packet.time_s - packet.dt_s)
        this.motion = this.motionFilter.update(packet)
        this.predictTo(packet.time_s, this.motion)
        const bend = this.matchBend(this.motion)
        if (bend) events.push(bend)
      } else {
        this.predictTo(packet.time_s)
        const event = packet.kind === 'gnss_status' ? this.status(packet) : this.fix(packet)
        if (event) events.push(event)
      }
      if (this.filters) {
        for (const method of TRACKING_METHODS) {
          const alert = this.guidance[method].observe({ time_s: packet.time_s, s_m: this.filters[method].value.s_m })
          if (alert) events.push({ kind: 'exit_alert', method, alert })
        }
      }
    }

    const filters = this.filters
    return {
      mode: this.mode(),
      sensor_mode: this.sensorMode,
      estimates: mapTracks((method) => {
        if (!filters) return null
        const value = filters[method].value
        const pose = this.route.poseAt(value.s_m)
        return { ...value, time_s: this.stateTime, x_m: pose.x_m, z_m: pose.z_m, heading_rad: pose.heading_rad }
      }),
      motion: this.motion,
      events,
      rejected_packets: rejected,
    }
  }

  private mode(): TrackerMode {
    if (this.inOutage) return this.sensorMode === 'unavailable' ? 'dead_reckoning' : 'reacquiring'
    if (!this.filters) return 'waiting'
    return this.sensorMode === 'fading' ? 'fading' : 'gnss'
  }

  private acceptPacket(packet: SensorPacket): boolean {
    const order = PACKET_ORDER[packet.kind]
    if (!Number.isFinite(packet.time_s) || packet.time_s < 0 || packet.time_s < this.packetTime ||
      (packet.time_s === this.packetTime && order <= this.packetOrder)) return false
    if (packet.kind === 'accel' && (!packet.phone_mps2.every(Number.isFinite) ||
      !Number.isFinite(packet.dt_s) || Math.abs(packet.dt_s - this.rateStep) > 1e-9)) return false
    if (packet.kind === 'gnss_fix' &&
      (!Number.isFinite(packet.s_m) || ![packet.speed_mps, packet.position_std_m, packet.speed_std_mps]
        .every((value) => Number.isFinite(value) && value >= 0))) return false

    this.packetTime = packet.time_s
    this.packetOrder = order
    return true
  }

  private predictTo(time: number, motion?: PhoneMotion): void {
    const dt = time - this.stateTime
    if (!this.filters || dt < 1e-9) return
    const { map_aided: mapAided, filtered, unfiltered, constant_speed: constantSpeed } = this.filters
    filtered.predict(dt, motion?.filtered_mps2[0])
    if (mapAided !== filtered) mapAided.predict(dt, motion?.filtered_mps2[0])
    if (unfiltered !== filtered) unfiltered.predict(dt, motion?.vehicle_mps2[0])
    if (constantSpeed !== filtered) {
      constantSpeed.predict(dt, this.inOutage ? undefined : motion?.filtered_mps2[0])
    }
    this.stateTime = time
  }

  private matchBend(motion: PhoneMotion): TrackingEvent | undefined {
    const filter = this.filters?.map_aided
    if (!filter) return undefined
    const before = filter.value
    const { landmark, speed } = this.bendMatcher.observe(motion.time_s, motion.filtered_mps2[1], before, this.inOutage)
    if (speed) filter.correctSpeed(speed.mps, speed.std_mps)
    if (!landmark) return undefined
    filter.correctPosition(landmark.position_m, BEND_LANDMARK_STD_M)
    return {
      kind: 'bend_matched',
      time_s: motion.time_s,
      bend_index: landmark.index,
      edge: landmark.edge,
      delta_m: filter.value.s_m - before.s_m,
    }
  }

  private status(packet: GnssStatus): TrackingEvent | undefined {
    this.sensorMode = packet.mode
    if (packet.mode !== 'unavailable') return undefined
    this.candidateFix = undefined
    if (this.inOutage) return undefined

    this.inOutage = true
    if (this.filters) {
      const fused = this.filters.filtered
      this.filters = mapTracks((method) => method === 'filtered' ? fused : fused.copy())
    }
    return { kind: 'outage_started', time_s: packet.time_s }
  }

  private fix(packet: GnssFix): TrackingEvent | undefined {
    if (this.sensorMode === 'unavailable') return undefined
    const recovering = this.inOutage
    if (recovering) {
      const previous = this.candidateFix
      this.candidateFix = packet.quality === 'good' ? packet : undefined
      if (!previous || !this.candidateFix || !fixesAgree(previous, packet)) return undefined
      this.inOutage = false
      this.candidateFix = undefined
    }

    const before = this.filters
    if (before) {
      const distances = mapTracks((method) => before[method].value.s_m)
      for (const filter of new Set(Object.values(before))) filter.correct(packet)
      if (recovering) {
        const corrections = mapTracks((method) => {
          const after = before[method].value.s_m
          return { s_before_m: distances[method], s_after_m: after, delta_m: after - distances[method] }
        })
        return { kind: 'recovered', time_s: packet.time_s, corrections }
      }
    } else {
      const fused = AlongTrackFilter.fromFix(packet)
      this.filters = mapTracks(() => fused)
      this.stateTime = packet.time_s
      if (recovering) {
        const corrections = mapTracks(() => ({ s_before_m: null, s_after_m: fused.value.s_m, delta_m: null }))
        return { kind: 'recovered', time_s: packet.time_s, corrections }
      }
    }
  }
}
