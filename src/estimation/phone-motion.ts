import type { Axes } from '../scenarios/config.js'
import { GRAVITY_MPS2, MountRotation } from '../sensors/mount.js'
import type { AccelerometerSample } from '../sensors/packets.js'

export const MOTION_CUTOFF_HZ = 0.8

interface Coefficients {
  readonly numerator: Axes
  readonly denominator: readonly [number, number]
}

function butterworth(sampleRateHz: number, cutoffHz: number): Coefficients {
  if (!Number.isFinite(cutoffHz) || !Number.isFinite(sampleRateHz) || cutoffHz <= 0 || cutoffHz >= sampleRateHz / 2) {
    throw new RangeError('Cutoff must lie between zero and the Nyquist frequency')
  }
  const k = Math.tan(Math.PI * cutoffHz / sampleRateHz)
  const scale = 1 / (1 + Math.SQRT2 * k + k * k)
  const b0 = k * k * scale
  return {
    numerator: [b0, 2 * b0, b0],
    denominator: [2 * (k * k - 1) * scale, (1 - Math.SQRT2 * k + k * k) * scale],
  }
}

class LowPassAxis {
  private previous: number | undefined
  private older = 0
  private previousFiltered = 0
  private olderFiltered = 0

  constructor(private readonly coefficients: Coefficients) {}

  push(input: number): number {
    const [b0, b1, b2] = this.coefficients.numerator
    const [a1, a2] = this.coefficients.denominator
    const output = this.previous === undefined
      ? input
      : b0 * input + b1 * this.previous + b2 * this.older - a1 * this.previousFiltered - a2 * this.olderFiltered
    this.older = this.previous ?? input
    this.olderFiltered = this.previous === undefined ? input : this.previousFiltered
    this.previous = input
    this.previousFiltered = output
    return output
  }
}

export interface PhoneMotion {
  readonly time_s: number
  readonly phone_mps2: Axes
  readonly vehicle_mps2: Axes
  readonly filtered_mps2: Axes
}

export class PhoneMotionFilter {
  private readonly mount: MountRotation
  private readonly axes: readonly [LowPassAxis, LowPassAxis, LowPassAxis]
  private readonly forwardDelaySamples: number
  private previousForward: number | undefined

  constructor(mount_euler_deg: Axes, sampleRateHz: number, cutoffHz = MOTION_CUTOFF_HZ) {
    this.mount = new MountRotation(mount_euler_deg)
    const coefficients = butterworth(sampleRateHz, cutoffHz)
    this.axes = [new LowPassAxis(coefficients), new LowPassAxis(coefficients), new LowPassAxis(coefficients)]
    this.forwardDelaySamples = Math.SQRT1_2 / Math.tan(Math.PI * cutoffHz / sampleRateHz)
  }

  update(sample: AccelerometerSample): PhoneMotion {
    const [forward, left, up] = this.mount.toVehicle(sample.phone_mps2)
    const vehicle: Axes = [forward, left, up - GRAVITY_MPS2]
    const smoothedForward = this.axes[0].push(forward)
    // A lead term derived from the Butterworth group delay helps preserve the timing of braking.
    const forwardChange = smoothedForward - (this.previousForward ?? smoothedForward)
    this.previousForward = smoothedForward
    return {
      time_s: sample.time_s,
      phone_mps2: sample.phone_mps2,
      vehicle_mps2: vehicle,
      filtered_mps2: [
        smoothedForward + this.forwardDelaySamples * forwardChange,
        this.axes[1].push(vehicle[1]),
        this.axes[2].push(vehicle[2]),
      ],
    }
  }
}
