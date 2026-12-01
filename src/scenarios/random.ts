export class Random {
  private state: number

  constructor(seed: number) {
    this.state = seed >>> 0
  }

  uniform(): number {
    this.state = (this.state + 0x6d2b79f5) >>> 0
    let mixed = Math.imul(this.state ^ (this.state >>> 15), this.state | 1)
    mixed ^= mixed + Math.imul(mixed ^ (mixed >>> 7), mixed | 61)
    return ((mixed ^ (mixed >>> 14)) >>> 0) / 0x100000000
  }

  between(minimum: number, maximum: number): number {
    return minimum + (maximum - minimum) * this.uniform()
  }

  normal(): number {
    const radius = Math.sqrt(-2 * Math.log(1 - this.uniform()))
    return radius * Math.cos(2 * Math.PI * this.uniform())
  }
}

export function scenarioRandom(seed: number, stream: number): Random {
  return new Random(seed ^ Math.imul(stream, 0x9e3779b9))
}
