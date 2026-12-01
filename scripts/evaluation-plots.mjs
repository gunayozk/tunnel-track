import { writeFile } from 'node:fs/promises'
import { resolve } from 'node:path'

const WIDTH = 940
const LEFT = 84
const RIGHT = 32
const COLORS = ['#087a78', '#a33e17', '#6351ab', '#343d49']
const font = 'system-ui, sans-serif'

function label(x, y, value, options = '') {
  return `<text x="${x}" y="${y}" ${options}>${value}</text>`
}

function rectangle(x, y, width, height, attrs) {
  return `<rect x="${x}" y="${y}" width="${width}" height="${height}" ${attrs}/>`
}

function line(x1, y1, x2, y2, color, attrs = '') {
  return `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${color}" ${attrs}/>`
}

function plot({ top, height, xRange, yRange, yLabel, series, shade, markers = [], yDigits = 0, yDivisions = 4 }) {
  const width = WIDTH - LEFT - RIGHT
  const x = (value) => LEFT + width * (value - xRange[0]) / (xRange[1] - xRange[0])
  const y = (value) => top + height * (yRange[1] - value) / (yRange[1] - yRange[0])
  const bottom = top + height
  const right = WIDTH - RIGHT
  const ticks = []
  for (let index = 0; index <= yDivisions; index++) {
    const value = yRange[0] + (yRange[1] - yRange[0]) * index / yDivisions
    ticks.push(line(LEFT, y(value), right, y(value), value === 0 ? '#9caab4' : '#dce3e8'))
    ticks.push(label(LEFT - 10, y(value) + 4, value.toFixed(yDigits), 'text-anchor="end"'))
  }
  for (let index = 0; index <= 6; index++) {
    const value = xRange[0] + (xRange[1] - xRange[0]) * index / 6
    ticks.push(line(x(value), bottom, x(value), bottom + 5, '#637684'))
    ticks.push(label(x(value), bottom + 22, Number(value.toFixed(1)), 'text-anchor="middle"'))
  }
  const paths = series.map(({ color, dash, values }) => {
    const data = values.map(([xValue, yValue], index) =>
      `${index === 0 ? 'M' : 'L'}${x(xValue).toFixed(2)} ${y(yValue).toFixed(2)}`).join(' ')
    return `<path d="${data}" fill="none" stroke="${color}" stroke-width="1.8" stroke-dasharray="${dash ?? 'none'}"/>`
  })
  return [
    shade && rectangle(x(shade[0]), top, x(shade[1]) - x(shade[0]), height, 'fill="#e5eef5"'),
    ...ticks,
    line(LEFT, bottom, right, bottom, '#637684'),
    ...markers.map((mark) => line(x(mark), top, x(mark), bottom, '#356381', 'stroke-dasharray="4 3"')),
    ...paths,
    label(LEFT, top - 13, yLabel, 'font-weight="600"'),
    label(right, bottom + 42, 'Simulated time (s)', 'text-anchor="end"'),
  ].filter(Boolean).join('\n')
}

function legend(series, y) {
  return series.map(({ name, color, dash }, index) => {
    const x = LEFT + 201 * index
    return line(x, y - 4, x + 23, y - 4, color, `stroke-width="2" stroke-dasharray="${dash ?? 'none'}"`) +
      label(x + 30, y, name)
  }).join('\n')
}

function svg(title, subtitle, height, content) {
  return `<svg xmlns="http://www.w3.org/2000/svg" width="${WIDTH}" height="${height}" viewBox="0 0 ${WIDTH} ${height}" role="img" aria-label="${title}">
  <rect width="100%" height="100%" fill="#fcfdfe"/>
  <g font-family="${font}" font-size="13" fill="#1f3444">
    ${label(LEFT, 32, title, 'font-size="23" font-weight="700"')}
    ${label(LEFT, 56, subtitle)}
    ${content}
  </g>
</svg>
`
}

export async function writeEvaluationPlots(destination, run, trace, braking) {
  const { outage_started_s, far_portal_s, recovery_fix_s } = run.metrics
  const positionSeries = [
    ['map_aided', 'Map-aided', 'none'],
    ['filtered', 'Low-pass only', '5 3'],
    ['unfiltered', 'Unfiltered', '2 3'],
    ['constant_speed', 'Constant speed', 'none'],
  ].map(([method, name, dash], index) => ({
    name, color: COLORS[index], dash,
    values: trace.map((row) => [row.time_s, row.estimates[method].error_m]),
  }))
  const positionErrors = positionSeries.flatMap(({ values }) => values.map(([, value]) => value))
  const yMin = Math.min(0, ...positionErrors)
  const yMax = Math.max(0, ...positionErrors)
  const step = Math.max(50, Math.ceil((yMax - yMin) / 300) * 50)
  const yStart = Math.floor(yMin / step) * step
  const yEnd = Math.max(yStart + step, Math.ceil(yMax / step) * step)
  const timeEnd = Math.ceil(trace.at(-1).time_s / 30) * 30
  const positionPlot = svg('Position error through the tunnel',
    '2 km braking fixture · roughness 10 · seed ' + run.seed + ' · estimate minus truth', 508,
    legend(positionSeries, 89) + plot({
      top: 134, height: 298, xRange: [0, timeEnd], yRange: [yStart, yEnd],
      yLabel: 'Along-track position error (m)', series: positionSeries, yDivisions: (yEnd - yStart) / step,
      shade: [outage_started_s, recovery_fix_s], markers: [outage_started_s, far_portal_s, recovery_fix_s],
    }) + label(LEFT, 490, `Scored outage ${outage_started_s.toFixed(2)}–${recovery_fix_s.toFixed(2)} s · far portal ${far_portal_s.toFixed(2)} s · recovery ends the shaded window`))

  const rough = braking.get('mid-braking-rough')
  const smooth = braking.get('mid-braking-smooth')
  const start_s = run.first_braking_in_outage_s
  const windowStart = Math.round(start_s) - 3
  const windowEnd = windowStart + 12
  const withinWindow = ([time_s]) => time_s >= windowStart && time_s <= windowEnd
  const seriesFor = (axis) => [
    { name: 'Raw, rough', color: '#b36d52', values: rough.filter(withinWindow).map((row) => [row[0], row[4 + axis]]) },
    { name: 'Raw, smooth', color: '#7062ab', dash: '3 2', values: smooth.filter(withinWindow).map((row) => [row[0], row[4 + axis]]) },
    { name: 'Filtered, rough', color: COLORS[0], values: rough.filter(withinWindow).map((row) => [row[0], row[7 + axis]]) },
    { name: 'Driving reference', color: COLORS[3], dash: '6 3', values: rough.filter(withinWindow).map((row) => [row[0], row[1 + axis]]) },
  ]
  const motionPlot = svg('Filtering road vibration during braking',
    'Same trajectory, seed and sensor draws · roughness 1 and 10 · 50 Hz vehicle-frame samples', 627,
    legend(seriesFor(0), 89) + ['Forward', 'Up'].map((axis, index) => {
      const series = seriesFor(index === 0 ? 0 : 2)
      const magnitude = Math.max(...series.flatMap(({ values }) => values.map(([, value]) => Math.abs(value))))
      const range = Math.ceil(magnitude * 4) / 4
      return plot({
        top: 134 + index * 250, height: 165, xRange: [windowStart, windowEnd], yRange: [-range, range],
        yLabel: axis + ' acceleration (m/s²)', series, markers: [start_s], yDigits: 2,
      })
    }).join('\n') + label(LEFT, 610, 'Dotted line marks the first forward reference sample at or below −0.2 m/s² during signal loss.'))

  await Promise.all([
    writeFile(resolve(destination, 'position-error.svg'), positionPlot),
    writeFile(resolve(destination, 'acceleration.svg'), motionPlot),
  ])
}
