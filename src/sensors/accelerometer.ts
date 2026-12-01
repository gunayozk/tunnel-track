import type { Axes, ResolvedScenarioConfig, SensorSettings } from '../scenarios/config.js'
import { scenarioRandom, type Random } from '../scenarios/random.js'
import { APPROACH_M } from '../scenarios/route.js'
import { GRAVITY_MPS2, MountRotation } from './mount.js'
import type { AccelerometerSample } from './packets.js'

interface Bump {
  readonly time_s: number
  readonly amplitude_mps2: number
  readonly frequency_hz: number
}

const BUMP_DURATION_S = 0.8

class RoadVibration {
  private readonly random: Random
  private readonly scale: number
  private next_bump_m: number
  private active: Bump[] = []
  private previousVelocityMps: Axes = [0, 0, 0]

  constructor(seed: number, roughness: number) {
    this.random = scenarioRandom(seed, 4)
    this.scale = (roughness - 1) / 9
    this.next_bump_m = -APPROACH_M + this.spacing()
  }

  private spacing(): number {
    return this.random.between(0.55, 1.45) * (40 - 34 * this.scale)
  }

  sample(start_m: number, end_m: number, time_s: number, dt_s: number): Axes {
    while (this.next_bump_m <= end_m) {
      const crossing = (this.next_bump_m - start_m) / (end_m - start_m)
      this.active.push({
        time_s: time_s - dt_s * (1 - crossing),
        amplitude_mps2: this.random.between(0.55, 1.45) * (0.15 + 2.2 * this.scale),
        frequency_hz: this.random.between(3, 10),
      })
      this.next_bump_m += this.spacing()
    }
    this.active = this.active.filter((bump) => time_s - bump.time_s < BUMP_DURATION_S)
    let forward = 0
    let lateral = 0
    let vertical = 0
    for (const bump of this.active) {
      const elapsed = time_s - bump.time_s
      const angularFrequency = 2 * Math.PI * bump.frequency_hz
      const phase = angularFrequency * elapsed
      const rise = (1 - Math.exp(-60 * elapsed)) ** 2
      const fade = (1 - elapsed / BUMP_DURATION_S) * Math.exp(-8 * elapsed)
      const velocityAmplitude = bump.amplitude_mps2 * rise * fade / angularFrequency
      forward -= 0.22 * velocityAmplitude * Math.cos(phase + 0.4)
      lateral -= 0.14 * velocityAmplitude * Math.cos(phase - 0.6)
      vertical -= velocityAmplitude * Math.cos(phase)
    }
    // Each bump returns to zero vibration velocity, so it cannot add a lasting speed change.
    const [previousForward, previousLateral, previousVertical] = this.previousVelocityMps
    this.previousVelocityMps = [forward, lateral, vertical]
    return [
      (forward - previousForward) / dt_s,
      (lateral - previousLateral) / dt_s,
      (vertical - previousVertical) / dt_s,
    ]
  }
}

export class SimulatedAccelerometer {
  private readonly random: Random
  private readonly vibration: RoadVibration
  private readonly mount: MountRotation
  private readonly settings: SensorSettings
  private readonly bias: [number, number, number]

  constructor(config: ResolvedScenarioConfig) {
    this.settings = config.sensors
    this.random = scenarioRandom(config.seed, 5)
    this.vibration = new RoadVibration(config.seed, config.road_roughness)
    this.mount = new MountRotation(this.settings.mount_euler_deg)
    const initialBias = (axis: number) =>
      this.settings.extra_phone_bias_mps2[axis] + this.random.normal() * this.settings.accel_bias_std_mps2
    this.bias = [initialBias(0), initialBias(1), initialBias(2)]
  }

  sample(start_m: number, end_m: number, time_s: number, dt_s: number, motion: Axes): AccelerometerSample {
    const [bumpX, bumpY, bumpZ] = this.vibration.sample(start_m, end_m, time_s, dt_s)
    const pitch = this.settings.slow_pitch_amplitude_deg * Math.PI / 180 * Math.sin(2 * Math.PI * time_s / 45)
    const raw = this.mount.toPhone([
      motion[0] + bumpX + GRAVITY_MPS2 * Math.sin(pitch),
      motion[1] + bumpY,
      motion[2] + bumpZ + GRAVITY_MPS2 * Math.cos(pitch),
    ])
    const biasStep = this.settings.accel_bias_walk_mps2_per_sqrt_s * Math.sqrt(dt_s)
    const noisyAxis = (axis: number) => {
      this.bias[axis] += this.random.normal() * biasStep
      return raw[axis] + this.bias[axis] + this.random.normal() * this.settings.accel_white_noise_mps2
    }
    return {
      kind: 'accel',
      time_s,
      dt_s,
      phone_mps2: [noisyAxis(0), noisyAxis(1), noisyAxis(2)],
    }
  }
}
