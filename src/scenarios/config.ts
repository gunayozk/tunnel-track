import { scenarioRandom } from './random.js'

export type Axes = readonly [number, number, number]

export interface SensorSettings {
  readonly mount_euler_deg: Axes
  readonly accel_white_noise_mps2: number
  readonly accel_bias_std_mps2: number
  readonly accel_bias_walk_mps2_per_sqrt_s: number
  readonly extra_phone_bias_mps2: Axes
  readonly slow_pitch_amplitude_deg: number
  readonly gnss_noise_scale: number
}

export interface ScenarioConfig {
  readonly tunnel_length_m: number
  readonly road_roughness: number
  readonly traffic_count: number
  readonly initial_speed_kmh: number
  readonly curve_count: number
  readonly seed: number
  readonly sensors?: Partial<SensorSettings>
  readonly bend_angles_deg?: readonly number[]
  readonly traffic_speed_factors?: readonly number[]
  readonly traffic_gaps_m?: readonly number[]
}

export type ResolvedScenarioConfig = ScenarioConfig & { readonly sensors: SensorSettings }

export const DEFAULT_SENSOR_SETTINGS: SensorSettings = {
  mount_euler_deg: [8, -12, 25],
  accel_white_noise_mps2: 0.06,
  accel_bias_std_mps2: 0.02,
  accel_bias_walk_mps2_per_sqrt_s: 0.0005,
  extra_phone_bias_mps2: [0, 0, 0],
  slow_pitch_amplitude_deg: 0,
  gnss_noise_scale: 1,
}

export function defaultScenario(seed = Math.floor(Math.random() * 0x100000000)): ScenarioConfig {
  integerInRange('seed', seed, 0, 0xffffffff)
  return {
    seed,
    tunnel_length_m: 1500 + 50 * Math.floor(scenarioRandom(seed, 1).uniform() * 11),
    road_roughness: 4,
    traffic_count: 3,
    initial_speed_kmh: 60,
    curve_count: 3,
  }
}

function integerInRange(name: string, value: number, minimum: number, maximum: number): void {
  if (!Number.isInteger(value) || value < minimum || value > maximum) {
    throw new RangeError(`${name} must be an integer from ${minimum} to ${maximum}`)
  }
}

function checkOverrides(
  name: string,
  values: readonly number[] | undefined,
  count: number,
  valid: (value: number) => boolean,
): void {
  if (values && (values.length !== count || !values.every(valid))) {
    throw new RangeError(`${name} must contain ${count} valid values`)
  }
}

export function snapshotScenario(config: ScenarioConfig): ResolvedScenarioConfig {
  integerInRange('tunnel_length_m', config.tunnel_length_m, 500, 5000)
  if (config.tunnel_length_m % 50 !== 0) {
    throw new RangeError('tunnel_length_m must use a 50 m step')
  }
  integerInRange('road_roughness', config.road_roughness, 1, 10)
  integerInRange('traffic_count', config.traffic_count, 0, 5)
  integerInRange('initial_speed_kmh', config.initial_speed_kmh, 25, 120)
  integerInRange('curve_count', config.curve_count, 0, 7)
  integerInRange('seed', config.seed, 0, 0xffffffff)
  checkOverrides('bend_angles_deg', config.bend_angles_deg, config.curve_count,
    (angle) => Number.isInteger(angle) && Math.abs(angle) >= 30 && Math.abs(angle) <= 80)
  checkOverrides('traffic_speed_factors', config.traffic_speed_factors, config.traffic_count,
    (factor) => factor >= 0.65 && factor <= 0.95)
  if (config.traffic_speed_factors && new Set(config.traffic_speed_factors).size !== config.traffic_count) {
    throw new RangeError('traffic_speed_factors must be distinct')
  }
  checkOverrides('traffic_gaps_m', config.traffic_gaps_m, config.traffic_count,
    (gap) => Number.isFinite(gap) && gap >= 5)

  const sensors = { ...DEFAULT_SENSOR_SETTINGS, ...config.sensors }
  for (const [name, values] of Object.entries({
    mount_euler_deg: sensors.mount_euler_deg,
    extra_phone_bias_mps2: sensors.extra_phone_bias_mps2,
  })) {
    if (values.length !== 3 || !values.every(Number.isFinite)) {
      throw new RangeError(`${name} must have three finite axes`)
    }
  }
  for (const [name, value] of Object.entries({
    accel_white_noise_mps2: sensors.accel_white_noise_mps2,
    accel_bias_std_mps2: sensors.accel_bias_std_mps2,
    accel_bias_walk_mps2_per_sqrt_s: sensors.accel_bias_walk_mps2_per_sqrt_s,
    slow_pitch_amplitude_deg: sensors.slow_pitch_amplitude_deg,
    gnss_noise_scale: sensors.gnss_noise_scale,
  })) {
    if (!Number.isFinite(value) || value < 0) {
      throw new RangeError(`${name} must be finite and nonnegative`)
    }
  }
  return {
    ...config,
    sensors: {
      ...sensors,
      mount_euler_deg: [...sensors.mount_euler_deg],
      extra_phone_bias_mps2: [...sensors.extra_phone_bias_mps2],
    },
    bend_angles_deg: config.bend_angles_deg?.slice(),
    traffic_speed_factors: config.traffic_speed_factors?.slice(),
    traffic_gaps_m: config.traffic_gaps_m?.slice(),
  }
}
