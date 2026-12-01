import { APPROACH_M } from './core/scenarios/route.js'
import { PRIMARY_TRACKING_METHOD } from './core/estimation/position-tracker.js'

const MINT = '#6ce5bb'
const AMBER = '#ffcd76'
const BLUE = '#9cafff'
const PINK = '#f0a5be'
const WHITE = '#d4dde5'
const GRID = '#354553'
const MUTED = '#a9b8c7'
const CHART_FONT = '12px ui-monospace, SFMono-Regular, Consolas, monospace'
const WINDOW_S = 12
export const OVERVIEW_TAIL_M = 100

function prepare(canvas) {
  const width = canvas.clientWidth
  const height = canvas.clientHeight
  if (!width || !height) return null
  const scale = Math.min(window.devicePixelRatio || 1, 2)
  if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
    canvas.width = Math.round(width * scale)
    canvas.height = Math.round(height * scale)
  }
  const ctx = canvas.getContext('2d')
  if (!ctx) return null
  ctx.setTransform(scale, 0, 0, scale, 0, 0)
  ctx.clearRect(0, 0, width, height)
  return { ctx, width, height }
}

function polyline(ctx, points, color, width) {
  ctx.strokeStyle = color
  ctx.lineWidth = width
  ctx.lineCap = 'round'
  ctx.lineJoin = 'round'
  ctx.beginPath()
  for (let index = 0; index < points.length; index++) {
    if (index === 0) ctx.moveTo(...points[index])
    else ctx.lineTo(...points[index])
  }
  ctx.stroke()
}

function circle(ctx, [x, y], radius, color, hollow = false) {
  ctx.beginPath()
  ctx.arc(x, y, radius, 0, 2 * Math.PI)
  if (hollow) {
    ctx.strokeStyle = color
    ctx.lineWidth = 1.5
    ctx.stroke()
  } else {
    ctx.fillStyle = color
    ctx.fill()
  }
}

function diamond(ctx, [x, y], radius, color) {
  polyline(ctx, [[x, y - radius], [x + radius, y], [x, y + radius], [x - radius, y], [x, y - radius]], color, 1.8)
}

function square(ctx, [x, y], radius, color) {
  ctx.fillStyle = color
  ctx.fillRect(x - radius, y - radius, radius * 2, radius * 2)
}

function sampleRoute(route, start, end) {
  const count = Math.max(2, Math.ceil((end - start) / 10))
  return Array.from({ length: count + 1 }, (_, index) => route.poseAt(start + (end - start) * index / count))
}

export class RouteMap {
  constructor(canvas) {
    this.canvas = canvas
  }

  setRoute(route) {
    this.route = route
    this.approach = sampleRoute(route, -APPROACH_M, 0)
    this.tunnel = sampleRoute(route, 0, route.length_m)
    this.tail = sampleRoute(route, route.length_m, route.length_m + OVERVIEW_TAIL_M)
    this.bounds = [...this.approach, ...this.tunnel, ...this.tail].reduce(
      ({ left, right, top, bottom }, { x_m, z_m }) => ({
        left: Math.min(left, x_m), right: Math.max(right, x_m),
        top: Math.min(top, z_m), bottom: Math.max(bottom, z_m),
      }),
      { left: Infinity, right: -Infinity, top: Infinity, bottom: -Infinity },
    )
  }

  draw({ ego, traffic, estimate }) {
    const view = prepare(this.canvas)
    if (!view) return
    const { ctx, width, height } = view
    const { left, right, top, bottom } = this.bounds
    const scale = Math.min((width - 25) / Math.max(1, right - left), (height - 25) / Math.max(1, bottom - top))
    if (scale <= 0) return
    const project = ({ x_m, z_m }) => [
      width / 2 + (x_m - (left + right) / 2) * scale,
      height / 2 + (z_m - (top + bottom) / 2) * scale,
    ]
    const at = (s) => project(this.route.poseAt(s))
    for (let y = 14; y < height; y += 14) {
      for (let x = 14; x < width; x += 14) circle(ctx, [x, y], 0.8, '#283846')
    }
    polyline(ctx, this.approach.map(project), '#657686', 1.5)
    polyline(ctx, this.tail.map(project), '#657686', 1.5)
    polyline(ctx, this.tunnel.map(project), '#526879', 3)
    const progress = Math.max(0, Math.min(this.route.length_m, ego))
    if (progress > 0) {
      const points = sampleRoute(this.route, 0, progress).map(project)
      polyline(ctx, points, MINT, 2)
    }
    circle(ctx, at(0), 4, WHITE, true)
    circle(ctx, at(this.route.length_m), 4, WHITE, true)
    square(ctx, at(this.route.exit_m), 2.8, AMBER)
    const visiblePosition = (s) => Math.min(this.route.length_m + OVERVIEW_TAIL_M, Math.max(-APPROACH_M, s))
    for (const s of traffic) {
      if (s === visiblePosition(s)) circle(ctx, at(s), 3, BLUE)
    }
    square(ctx, at(visiblePosition(ego)), 3.7, MINT)
    if (estimate !== null) diamond(ctx, at(visiblePosition(estimate)), 6.2, AMBER)

    const signs = this.route.bends.map(({ angle_deg }) => Math.abs(angle_deg) + ' degrees ' + (angle_deg > 0 ? 'left' : 'right'))
    const shape = signs.length ? signs.join(', ') : 'straight'
    const estimateBounds = estimate === null ? '' : estimate !== visiblePosition(estimate) ? ', estimate beyond map range' : ', estimated position shown'
    this.canvas.setAttribute('aria-label', 'Tunnel route, ' + shape + ', ' + Math.round(progress) + ' metres travelled inside' + estimateBounds)
  }
}

export class FollowingMap {
  constructor(canvas) {
    this.canvas = canvas
  }

  setRoute(route) {
    this.route = route
  }

  draw({ ego, traffic, estimate }) {
    const view = prepare(this.canvas)
    if (!view) return false
    const { ctx, width, height } = view
    const pose = this.route.poseAt(ego)
    const scale = height / 184
    const project = ({ x_m, z_m }) => {
      const dx = x_m - pose.x_m
      const dz = z_m - pose.z_m
      return [
        width * 0.5 + (dz * pose.tangent_x - dx * pose.tangent_z) * scale,
        height * 0.76 - (dx * pose.tangent_x + dz * pose.tangent_z) * scale,
      ]
    }
    const at = (s) => project(this.route.poseAt(s))
    const road = sampleRoute(this.route, ego - 70, ego + 220).map(project)
    for (let x = 0; x < width; x += 20) polyline(ctx, [[x, 0], [x, height]], '#283947', 1)
    for (let y = 0; y < height; y += 20) polyline(ctx, [[0, y], [width, y]], '#283947', 1)
    polyline(ctx, road, '#9aa9b4', 13)
    polyline(ctx, road, '#2c3740', 10)
    const start = Math.max(0, ego - 70)
    const end = Math.min(this.route.length_m, ego + 220)
    if (start < end) polyline(ctx, sampleRoute(this.route, start, end).map(project), '#718695', 2)
    ctx.font = CHART_FONT
    for (const [s, label] of [[0, 'Tunnel entry'], [this.route.exit_m, 'Side exit'], [this.route.length_m, 'Far portal']]) {
      const [x, y] = at(s)
      circle(ctx, [x, y], 5, WHITE, true)
      ctx.fillStyle = WHITE
      ctx.fillText(label, x + 12, y + 4)
    }
    for (const s of traffic) circle(ctx, at(s), 5, BLUE)
    square(ctx, at(ego), 6, MINT)
    ctx.fillStyle = MINT
    const [trueX, trueY] = at(ego)
    ctx.fillText('True car', trueX + 13, trueY + 4)
    if (estimate === null) return false
    const [x, y] = at(estimate)
    const visible = x > 10 && y > 35 && x < width - 10 && y < height - 10
    if (visible) {
      diamond(ctx, [x, y], 9, AMBER)
      ctx.fillStyle = AMBER
      ctx.textAlign = 'right'
      ctx.fillText('Estimate', x - 13, y - 3)
      ctx.textAlign = 'start'
    }
    return visible
  }
}

export class TraceData {
  constructor() {
    this.motion = new Array(601)
    this.motionCount = 0
    this.errors = []
    this.errorStep = 5
    this.ticks = 0
    this.latestError = undefined
  }

  record({ simulation, tracking }) {
    const time = simulation.truth.time_s
    if (tracking.motion) {
      this.motion[this.motionCount++ % this.motion.length] = {
        time,
        raw: tracking.motion.vehicle_mps2,
        filtered: tracking.motion.filtered_mps2,
        reference: simulation.truth.motion_mps2,
        phone: tracking.motion.phone_mps2,
      }
    }
    const methods = tracking.estimates
    const trueDistance = simulation.truth.ego.s_m
    const error = (method) => methods[method] ? methods[method].s_m - trueDistance : null
    const values = [error(PRIMARY_TRACKING_METHOD), error('filtered'), error('unfiltered'), error('constant_speed')]
    const sample = { time, values }
    this.latestError = sample
    if (this.ticks++ % this.errorStep !== 0) return
    this.errors.push(sample)
    if (this.errors.length > 2048) {
      this.errors = this.errors.filter((_, index) => index % 2 === 0)
      this.errorStep *= 2
    }
  }

  recentMotion() {
    const start = Math.max(0, this.motionCount - this.motion.length)
    return Array.from({ length: this.motionCount - start }, (_, index) => this.motion[(start + index) % this.motion.length])
  }

  errorTrace() {
    const last = this.errors.at(-1)
    if (this.latestError && last !== this.latestError) return [...this.errors, this.latestError]
    return this.errors
  }
}

export function motionSeries(axis) {
  if (axis >= 3) return [{ label: 'Original phone reading', color: BLUE, read: (sample) => sample.phone[axis - 3] }]
  return [
    { label: 'Raw · gravity corrected', color: BLUE, read: (sample) => sample.raw[axis] },
    { label: 'Reference motion', color: WHITE, dash: [4, 4], read: (sample) => sample.reference[axis] },
    { label: 'Filtered', color: MINT, read: (sample) => sample.filtered[axis] },
  ]
}

export function errorSeries(lowPass, unfiltered, constant) {
  return [
    { label: 'Map-aided', color: AMBER, read: (sample) => sample.values[0] },
    ...(lowPass ? [{ label: 'Low-pass only', color: MINT, dash: [6, 3], read: (sample) => sample.values[1] }] : []),
    ...(unfiltered ? [{ label: 'Unfiltered', color: BLUE, read: (sample) => sample.values[2] }] : []),
    ...(constant ? [{ label: 'Constant speed', color: PINK, dash: [3, 4], read: (sample) => sample.values[3] }] : []),
  ]
}

function drawChart(canvas, samples, series, left, right, markers = [], minimumExtent = 0) {
  const view = prepare(canvas)
  if (!view) return
  const { ctx, width, height } = view
  const top = 14
  const bottom = height - 25
  let minimum = -minimumExtent
  let maximum = minimumExtent
  for (const sample of samples) {
    for (const line of series) {
      const value = line.read(sample)
      if (value === null) continue
      minimum = Math.min(minimum, value)
      maximum = Math.max(maximum, value)
    }
  }
  const span = Math.max(maximum - minimum, 0.2)
  const above = maximum + span * 0.10
  const below = minimum - span * 0.10
  const tick = (value) => {
    if (Math.abs(value) >= 1000) return (value / 1000).toFixed(1) + 'k'
    return value.toFixed(span >= 8 ? 0 : 1)
  }
  ctx.font = CHART_FONT
  const xStart = Math.max(38, Math.ceil(Math.max(ctx.measureText(tick(above)).width, ctx.measureText(tick(below)).width)) + 8)
  const xEnd = width - 14
  if (xEnd <= xStart) return
  const timeX = (time) => xStart + (xEnd - xStart) * (time - left) / (right - left)
  const valueY = (value) => top + (bottom - top) * (above - value) / (above - below)
  ctx.fillStyle = MUTED
  ctx.textAlign = 'right'
  ctx.textBaseline = 'middle'
  for (let step = 0; step <= 4; step++) {
    const y = top + (bottom - top) * step / 4
    ctx.fillText(tick(above - (above - below) * step / 4), xStart - 7, y)
    polyline(ctx, [[xStart, y], [xEnd, y]], GRID, 1)
  }
  const columns = width < 285 ? 2 : 4
  for (let step = 0; step <= columns; step++) {
    const time = left + (right - left) * step / columns
    const x = timeX(time)
    ctx.textAlign = step === columns ? 'right' : 'center'
    ctx.fillText(time.toFixed(right - left >= 8 ? 0 : 1) + 's', x, height - 10)
    polyline(ctx, [[x, top], [x, bottom]], GRID, 1)
  }
  ctx.save()
  ctx.beginPath()
  ctx.rect(xStart, top, xEnd - xStart, bottom - top)
  ctx.clip()
  if (minimum < 0) polyline(ctx, [[xStart, valueY(0)], [xEnd, valueY(0)]], '#657585', 1)
  for (const marker of markers) {
    const x = timeX(marker.time)
    ctx.setLineDash([2, 4])
    polyline(ctx, [[x, top], [x, bottom]], marker.color, 1)
  }
  for (const line of series) {
    ctx.strokeStyle = line.color
    ctx.lineWidth = 1.6
    ctx.setLineDash(line.dash ?? [])
    ctx.beginPath()
    let connected = false
    for (const sample of samples) {
      const value = line.read(sample)
      if (value === null) {
        connected = false
        continue
      }
      const x = timeX(sample.time)
      const y = valueY(value)
      if (connected) ctx.lineTo(x, y)
      else ctx.moveTo(x, y)
      connected = true
    }
    ctx.stroke()
  }
  ctx.restore()
  if (!samples.length) {
    ctx.textAlign = 'center'
    ctx.fillStyle = MUTED
    ctx.fillText('Waiting for samples', (xStart + xEnd) / 2, (top + bottom) / 2)
  }
}

export function drawMotion(canvas, data, axis, time) {
  const end = Math.max(time, WINDOW_S)
  // A shared scale makes smooth and rough runs directly comparable on the Up axis.
  const verticalExtent = axis === 2 ? 3 : 0
  drawChart(canvas, data, motionSeries(axis), end - WINDOW_S, end, [], verticalExtent)
}

export function drawErrors(canvas, data, series, time, loss, recovery) {
  const markers = [
    ...(loss === undefined ? [] : [{ time: loss, color: AMBER }]),
    ...(recovery === undefined ? [] : [{ time: recovery, color: MINT }]),
  ]
  drawChart(canvas, data, series, 0, Math.max(time, 10), markers)
}
