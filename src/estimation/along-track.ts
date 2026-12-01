import type { Axes } from '../scenarios/config.js'
import type { GnssFix } from '../sensors/packets.js'

type Matrix3 = readonly [Axes, Axes, Axes]
export const ACCEL_STD_MPS2 = 0.08
export const BIAS_INITIAL_STD_MPS2 = 0.04
export const BIAS_WALK_MPS2_PER_SQRT_S = 0.0005
const MIN_MEASUREMENT_VARIANCE = 1e-12

function matrix(entry: (row: number, column: number) => number): Matrix3 {
  const row = (i: number): Axes => [entry(i, 0), entry(i, 1), entry(i, 2)]
  return [row(0), row(1), row(2)]
}

function transformCovariance(
  covariance: Matrix3,
  transform: Matrix3,
  extra: (row: number, column: number) => number,
): Matrix3 {
  const left = matrix((i, j) =>
    transform[i][0] * covariance[0][j] + transform[i][1] * covariance[1][j] + transform[i][2] * covariance[2][j])
  const result = matrix((i, j) =>
    left[i][0] * transform[j][0] + left[i][1] * transform[j][1] + left[i][2] * transform[j][2] + extra(i, j))
  return matrix((i, j) => (result[i][j] + result[j][i]) / 2)
}

function measurementVariance(std: number): number {
  return Math.max(MIN_MEASUREMENT_VARIANCE, std ** 2)
}

export interface AlongTrackState {
  readonly s_m: number
  readonly speed_mps: number
  readonly accel_bias_mps2: number
  readonly position_std_m: number
}

export class AlongTrackFilter {
  private constructor(private mean: Axes, private covariance: Matrix3) {}

  static fromFix(fix: GnssFix): AlongTrackFilter {
    return new AlongTrackFilter([fix.s_m, fix.speed_mps, 0], [
      [measurementVariance(fix.position_std_m), 0, 0],
      [0, measurementVariance(fix.speed_std_mps), 0],
      [0, 0, BIAS_INITIAL_STD_MPS2 ** 2],
    ])
  }

  copy(): AlongTrackFilter {
    // Arrays are immutable and replaced after every update.
    return new AlongTrackFilter(this.mean, this.covariance)
  }

  get value(): AlongTrackState {
    return {
      s_m: this.mean[0],
      speed_mps: this.mean[1],
      accel_bias_mps2: this.mean[2],
      position_std_m: Math.sqrt(Math.max(0, this.covariance[0][0])),
    }
  }

  predict(dt: number, measured_accel_mps2?: number): void {
    const [distance, speed, bias] = this.mean
    const usesAcceleration = measured_accel_mps2 !== undefined
    const acceleration = usesAcceleration ? measured_accel_mps2 - bias : 0
    const stopped = acceleration < 0 && speed + acceleration * dt < 0
    const movingTime = stopped ? -speed / acceleration : dt
    const halfTimeSquared = movingTime ** 2 / 2
    const speedDerivative = stopped ? 0 : 1
    const velocityNoise = stopped ? 0 : dt
    this.mean = [
      distance + speed * movingTime + acceleration * halfTimeSquared,
      stopped ? 0 : speed + acceleration * dt,
      bias,
    ]
    const dynamics: Matrix3 = [
      [1, movingTime, usesAcceleration ? -halfTimeSquared : 0],
      [0, speedDerivative, usesAcceleration ? -velocityNoise : 0],
      [0, 0, 1],
    ]
    const accelNoise: Axes = [halfTimeSquared, velocityNoise, 0]
    this.covariance = transformCovariance(this.covariance, dynamics, (i, j) =>
      accelNoise[i] * accelNoise[j] * ACCEL_STD_MPS2 ** 2 +
      (i === 2 && j === 2 ? BIAS_WALK_MPS2_PER_SQRT_S ** 2 * dt : 0))
  }

  correct(fix: GnssFix): void {
    this.observe(0, fix.s_m, measurementVariance(fix.position_std_m))
    this.observe(1, fix.speed_mps, measurementVariance(fix.speed_std_mps))
    this.clampSpeed()
  }

  correctPosition(s_m: number, std_m: number): void {
    this.observe(0, s_m, measurementVariance(std_m))
    this.clampSpeed()
  }

  correctSpeed(speed_mps: number, std_mps: number): void {
    this.observe(1, speed_mps, measurementVariance(std_mps))
    this.clampSpeed()
  }

  private clampSpeed(): void {
    if (this.mean[1] < 0) this.mean = [this.mean[0], 0, this.mean[2]]
  }

  private observe(index: 0 | 1, observed: number, variance: number): void {
    const denominator = this.covariance[index][index] + variance
    const gain: Axes = [
      this.covariance[0][index] / denominator,
      this.covariance[1][index] / denominator,
      this.covariance[2][index] / denominator,
    ]
    const residual = observed - this.mean[index]
    this.mean = [
      this.mean[0] + gain[0] * residual,
      this.mean[1] + gain[1] * residual,
      this.mean[2] + gain[2] * residual,
    ]
    // Joseph covariance update keeps variances stable when GNSS is much more precise than prediction.
    const adjustment = matrix((i, j) => Number(i === j) - (j === index ? gain[i] : 0))
    this.covariance = transformCovariance(this.covariance, adjustment, (i, j) => gain[i] * variance * gain[j])
  }
}
