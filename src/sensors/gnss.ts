import type { ResolvedScenarioConfig } from '../scenarios/config.js'
import { scenarioRandom, type Random } from '../scenarios/random.js'
import type { VehicleState } from '../simulation/vehicles.js'
import type { GnssFix, GnssMode, GnssStatus } from './packets.js'

const FADE_S = 3
const POST_PORTAL_OUTAGE_S = 2
const DEGRADED_RETURN_S = 2

export class SimulatedGnss {
  private readonly random: Random
  private readonly noiseScale: number
  private mode: GnssMode | undefined

  constructor(config: ResolvedScenarioConfig) {
    this.random = scenarioRandom(config.seed, 6)
    this.noiseScale = config.sensors.gnss_noise_scale
  }

  sample(
    time_s: number,
    fixDue: boolean,
    ego: VehicleState,
    entry_s: number,
    farPortal_s: number,
  ): (GnssStatus | GnssFix)[] {
    const mode = this.modeAt(time_s, entry_s, farPortal_s)
    const packets: (GnssStatus | GnssFix)[] = []
    if (mode !== this.mode) {
      packets.push({ kind: 'gnss_status', time_s, mode })
      this.mode = mode
    }
    if (fixDue && mode !== 'unavailable') {
      const degraded = mode === 'fading' || mode === 'reacquiring'
      const positionStd = (degraded ? 12 : 3) * this.noiseScale
      const speedStd = (degraded ? 0.8 : 0.2) * this.noiseScale
      packets.push({
        kind: 'gnss_fix',
        time_s,
        s_m: ego.s_m + this.random.normal() * positionStd,
        speed_mps: Math.max(0, ego.speed_mps + this.random.normal() * speedStd),
        position_std_m: positionStd,
        speed_std_mps: speedStd,
        quality: degraded ? 'degraded' : 'good',
      })
    }
    return packets
  }

  private modeAt(time: number, entry: number, portal: number): GnssMode {
    if (time < entry) return 'good'
    if (time < entry + FADE_S) return 'fading'
    if (time < portal + POST_PORTAL_OUTAGE_S) return 'unavailable'
    if (time < portal + POST_PORTAL_OUTAGE_S + DEGRADED_RETURN_S) return 'reacquiring'
    return 'returned'
  }
}
