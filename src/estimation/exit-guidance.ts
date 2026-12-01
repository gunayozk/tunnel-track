export const EXIT_LEAD_M = 60

interface Progress {
  readonly time_s: number
  readonly s_m: number
}

export interface ExitAlert {
  readonly trigger_time_s: number
  readonly emitted_time_s: number
  readonly estimated_s_m: number
}

export class ExitGuidance {
  private previous: Progress | undefined
  private issued = false

  constructor(private readonly trigger_m: number) {}

  observe(current: Progress): ExitAlert | undefined {
    const previous = this.previous
    this.previous = current
    if (this.issued || !previous || previous.s_m >= this.trigger_m || current.s_m < this.trigger_m) return undefined

    this.issued = true
    const fraction = (this.trigger_m - previous.s_m) / (current.s_m - previous.s_m)
    return {
      trigger_time_s: previous.time_s + fraction * (current.time_s - previous.time_s),
      emitted_time_s: current.time_s,
      estimated_s_m: current.s_m,
    }
  }
}
