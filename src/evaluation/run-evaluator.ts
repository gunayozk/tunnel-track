import { mapTracks, TRACKING_METHODS, type TrackingFrame, type TrackingMethod } from '../estimation/position-tracker.js'
import { EXIT_LEAD_M, type ExitAlert } from '../estimation/exit-guidance.js'
import type { Axes } from '../scenarios/config.js'
import { truthCrossingTime, type SimulationFrame, type TruthFrame } from '../simulation/simulation.js'

interface OutageMetrics {
  readonly samples: number
  readonly position_mae_m: number
  readonly position_rmse_m: number
  readonly position_p95_m: number
  readonly position_peak_m: number
  readonly speed_mae_mps: number
  readonly position_95_coverage: number
}

interface ScoredAlert extends ExitAlert {
  readonly true_s_m: number
  readonly true_distance_remaining_m: number
}

interface ExitMetrics {
  readonly outcome: 'before_exit' | 'too_late' | 'missed'
  readonly timing_error_s: number | null
  readonly alert: ScoredAlert | null
}

interface RecoveryMetrics {
  readonly portal_to_fix_s: number | null
  readonly pre_fix_abs_error_m: number | null
  readonly correction_m: number | null
  readonly abs_error_five_seconds_later_m: number | null
}

export interface MethodMetrics {
  readonly outage: OutageMetrics | null
  readonly exit: ExitMetrics
  readonly recovery: RecoveryMetrics | null
}

export interface RunMetrics {
  readonly outage_started_s: number | null
  readonly true_exit_trigger_s: number | null
  readonly far_portal_s: number | null
  readonly recovery_fix_s: number | null
  readonly acceleration: {
    readonly samples: number
    readonly raw_error_rms_mps2: Axes
    readonly filtered_error_rms_mps2: Axes
  } | null
  readonly methods: Readonly<Record<TrackingMethod, MethodMetrics>>
}

class OutageErrors {
  private readonly absolute: number[] = []
  private sum = 0
  private squares = 0
  private speedErrors = 0
  private within95 = 0

  record(error: number, speedError: number, positionStd: number): void {
    const absolute = Math.abs(error)
    this.absolute.push(absolute)
    this.sum += absolute
    this.squares += error ** 2
    this.speedErrors += Math.abs(speedError)
    if (absolute <= 1.96 * positionStd) this.within95++
  }

  summarize(): OutageMetrics | null {
    const samples = this.absolute.length
    if (samples === 0) return null
    const ranked = this.absolute.slice().sort((left, right) => left - right)
    return {
      samples,
      position_mae_m: this.sum / samples,
      position_rmse_m: Math.sqrt(this.squares / samples),
      position_p95_m: ranked[Math.ceil(samples * 0.95) - 1],
      position_peak_m: ranked[samples - 1],
      speed_mae_mps: this.speedErrors / samples,
      position_95_coverage: this.within95 / samples,
    }
  }
}

export class RunEvaluator {
  private readonly outage = mapTracks(() => new OutageErrors())
  private readonly alerts = mapTracks<ScoredAlert | null>(() => null)
  private readonly recovery = mapTracks<RecoveryMetrics | null>(() => null)
  private readonly rawSquares: [number, number, number] = [0, 0, 0]
  private readonly filteredSquares: [number, number, number] = [0, 0, 0]
  private motionCount = 0
  private outageStart: number | null = null
  private farPortal: number | null = null
  private recoveryFix: number | null = null
  private referenceTrigger: number | null = null
  private previousTruth: TruthFrame | undefined

  constructor(private readonly exit_m: number) {}

  record(frame: SimulationFrame, tracking: TrackingFrame): void {
    const truth = frame.truth
    if (this.previousTruth && this.referenceTrigger === null) {
      this.referenceTrigger = truthCrossingTime(this.previousTruth, truth, this.exit_m - EXIT_LEAD_M)
    }
    this.previousTruth = truth
    for (const event of frame.events) {
      if (event.kind === 'far_portal') this.farPortal = event.time_s
    }
    for (const event of tracking.events) {
      if (event.kind === 'outage_started') this.outageStart ??= event.time_s
      if (event.kind === 'exit_alert' && this.alerts[event.method] === null) {
        this.alerts[event.method] = {
          ...event.alert,
          true_s_m: truth.ego.s_m,
          true_distance_remaining_m: this.exit_m - truth.ego.s_m,
        }
      }
      if (event.kind === 'recovered' && this.recoveryFix === null) {
        this.recoveryFix = event.time_s
        for (const method of TRACKING_METHODS) {
          const correction = event.corrections[method]
          this.recovery[method] = {
            portal_to_fix_s: this.farPortal === null ? null : event.time_s - this.farPortal,
            pre_fix_abs_error_m: correction.s_before_m === null ? null : Math.abs(correction.s_before_m - truth.ego.s_m),
            correction_m: correction.delta_m,
            abs_error_five_seconds_later_m: null,
          }
        }
      }
    }

    const inOutage = this.outageStart !== null && this.recoveryFix === null
    for (const method of TRACKING_METHODS) {
      const estimate = tracking.estimates[method]
      if (!estimate) continue
      const error = estimate.s_m - truth.ego.s_m
      if (inOutage) {
        this.outage[method].record(error, estimate.speed_mps - truth.ego.speed_mps, estimate.position_std_m)
      }
      const recovery = this.recovery[method]
      if (recovery && recovery.abs_error_five_seconds_later_m === null &&
        this.recoveryFix !== null && truth.time_s >= this.recoveryFix + 5) {
        this.recovery[method] = { ...recovery, abs_error_five_seconds_later_m: Math.abs(error) }
      }
    }
    const motion = tracking.motion
    if (inOutage && motion?.time_s === truth.time_s) {
      this.motionCount++
      for (let axis = 0; axis < 3; axis++) {
        this.rawSquares[axis] += (motion.vehicle_mps2[axis] - truth.motion_mps2[axis]) ** 2
        this.filteredSquares[axis] += (motion.filtered_mps2[axis] - truth.motion_mps2[axis]) ** 2
      }
    }
  }

  summarize(): RunMetrics {
    const method = (key: TrackingMethod): MethodMetrics => {
      const alert = this.alerts[key]
      return {
        outage: this.outage[key].summarize(),
        exit: {
          outcome: !alert ? 'missed' : alert.true_distance_remaining_m <= 0 ? 'too_late' : 'before_exit',
          timing_error_s: alert && this.referenceTrigger !== null ? alert.trigger_time_s - this.referenceTrigger : null,
          alert,
        },
        recovery: this.recovery[key],
      }
    }
    const rms = ([x, y, z]: Axes): Axes => [
      Math.sqrt(x / this.motionCount), Math.sqrt(y / this.motionCount), Math.sqrt(z / this.motionCount),
    ]
    return {
      outage_started_s: this.outageStart,
      true_exit_trigger_s: this.referenceTrigger,
      far_portal_s: this.farPortal,
      recovery_fix_s: this.recoveryFix,
      acceleration: this.motionCount === 0 ? null : {
        samples: this.motionCount,
        raw_error_rms_mps2: rms(this.rawSquares),
        filtered_error_rms_mps2: rms(this.filteredSquares),
      },
      methods: mapTracks(method),
    }
  }
}
