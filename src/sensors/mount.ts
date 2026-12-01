import type { Axes } from '../scenarios/config.js'

export const GRAVITY_MPS2 = 9.80665

function dot(a: Axes, b: Axes): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

export class MountRotation {
  private readonly rows: readonly [Axes, Axes, Axes]

  constructor([roll, pitch, yaw]: Axes) {
    const angle = Math.PI / 180
    const sr = Math.sin(roll * angle)
    const cr = Math.cos(roll * angle)
    const sp = Math.sin(pitch * angle)
    const cp = Math.cos(pitch * angle)
    const sy = Math.sin(yaw * angle)
    const cy = Math.cos(yaw * angle)
    // Vehicle to phone, fixed rotations Rz(yaw) Ry(pitch) Rx(roll).
    this.rows = [
      [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
      [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
      [-sp, cp * sr, cp * cr],
    ]
  }

  toPhone(axes: Axes): Axes {
    return [dot(this.rows[0], axes), dot(this.rows[1], axes), dot(this.rows[2], axes)]
  }

  toVehicle([x, y, z]: Axes): Axes {
    const [a, b, c] = this.rows
    return [
      a[0] * x + b[0] * y + c[0] * z,
      a[1] * x + b[1] * y + c[1] * z,
      a[2] * x + b[2] * y + c[2] * z,
    ]
  }
}
