import type { Axes } from '../scenarios/config.js'

export type GnssMode = 'good' | 'fading' | 'unavailable' | 'reacquiring' | 'returned'

export interface GnssStatus {
  readonly kind: 'gnss_status'
  readonly time_s: number
  readonly mode: GnssMode
}

export interface GnssFix {
  readonly kind: 'gnss_fix'
  readonly time_s: number
  readonly s_m: number
  readonly speed_mps: number
  readonly position_std_m: number
  readonly speed_std_mps: number
  readonly quality: 'good' | 'degraded'
}

export interface AccelerometerSample {
  readonly kind: 'accel'
  readonly time_s: number
  readonly dt_s: number
  readonly phone_mps2: Axes
}

export type SensorPacket = GnssStatus | GnssFix | AccelerometerSample
