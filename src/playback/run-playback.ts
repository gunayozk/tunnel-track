import { PositionTracker, type TrackingFrame } from '../estimation/position-tracker.js'
import { RunEvaluator, type RunMetrics } from '../evaluation/run-evaluator.js'
import type { ScenarioConfig } from '../scenarios/config.js'
import { SAMPLE_RATE_HZ, Simulation, STEP_S, type SimulationFrame } from '../simulation/simulation.js'

export interface PlaybackFrame {
  readonly simulation: SimulationFrame
  readonly tracking: TrackingFrame
}

export const MAX_WALL_STEP_S = 0.1

export class RunPlayback {
  readonly simulation: Simulation
  previous: PlaybackFrame
  current: PlaybackFrame
  state: 'running' | 'paused' | 'finished' = 'running'
  rate: 1 | 4
  metrics: RunMetrics | null = null

  private pending_s = 0
  private readonly tracker: PositionTracker
  private readonly evaluator: RunEvaluator

  constructor(
    config: ScenarioConfig,
    rate: 1 | 4,
    private readonly onFrame: (frame: PlaybackFrame) => void,
  ) {
    this.simulation = new Simulation(config)
    this.tracker = new PositionTracker(this.simulation.route, this.simulation.config.sensors.mount_euler_deg, SAMPLE_RATE_HZ)
    this.evaluator = new RunEvaluator(this.simulation.route.exit_m)
    this.rate = rate
    this.previous = this.current = this.ingest(this.simulation.initial)
  }

  get fraction(): number {
    return this.state === 'finished' ? 1 : Math.min(1, this.pending_s / STEP_S)
  }

  togglePause(): void {
    if (this.state !== 'finished') this.state = this.state === 'running' ? 'paused' : 'running'
  }

  advance(wall_s: number): void {
    if (this.state !== 'running' || !Number.isFinite(wall_s) || wall_s <= 0) return

    this.pending_s += Math.min(wall_s, MAX_WALL_STEP_S) * this.rate
    while (this.pending_s >= STEP_S - 1e-9) {
      this.pending_s = Math.max(0, this.pending_s - STEP_S)
      const frame = this.simulation.step()
      if (!frame) return
      this.previous = this.current
      this.current = this.ingest(frame)
      if (frame.events.some((event) => event.kind === 'finished')) {
        this.state = 'finished'
        this.metrics = this.evaluator.summarize()
        return
      }
    }
  }

  private ingest(simulation: SimulationFrame): PlaybackFrame {
    const tracking = this.tracker.update(simulation.packets)
    this.evaluator.record(simulation, tracking)
    const frame = { simulation, tracking }
    this.onFrame(frame)
    return frame
  }
}
