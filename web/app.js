import { RunPlayback } from './core/playback/run-playback.js'
import { PRIMARY_TRACKING_METHOD } from './core/estimation/position-tracker.js'
import { defaultScenario } from './core/scenarios/config.js'
import { APPROACH_M } from './core/scenarios/route.js'
import { Simulation } from './core/simulation/simulation.js'
import { drawErrors, drawMotion, errorSeries, FollowingMap, motionSeries, OVERVIEW_TAIL_M, RouteMap, TraceData } from './telemetry.js'

const byId = (id) => document.getElementById(id)
const number = new Intl.NumberFormat('en', { maximumFractionDigits: 1, minimumFractionDigits: 1 })
const distance = (value) => value === null || value === undefined ? '—' : number.format(value) + ' m'
const speed = (value) => value === null || value === undefined ? '—' : number.format(value * 3.6) + ' km/h'
const signed = (value) => Math.abs(value) < 0.05 ? '0.0' : (value > 0 ? '+' : '−') + number.format(Math.abs(value))
const seconds = (value) => value === null || value === undefined ? 'Unavailable' : number.format(value) + ' s'
const countLabel = (value, noun) => value + ' ' + noun + (value === 1 ? '' : 's')
const initialSettings = defaultScenario()
const setup = byId('setup')
const controls = {
  length: ['tunnel_length_m', (value) => value.toLocaleString('en') + ' m'],
  roughness: ['road_roughness', (value) => value + ' / 10'],
  bends: ['curve_count', (value) => countLabel(value, 'bend')],
  traffic: ['traffic_count', (value) => countLabel(value, 'car')],
  speed: ['initial_speed_kmh', (value) => value + ' km/h'],
}
const eventLabels = {
  tunnel_entry: 'Tunnel entry',
  outage_started: 'GNSS lost',
  bend_matched: 'Latest bend match',
  exit_alert: 'Exit alert',
  side_exit_pass: 'Side exit passed',
  far_portal: 'Far portal',
  recovered: 'GNSS recovery',
}
const methodLabels = {
  map_aided: 'Map-aided',
  filtered: 'Low-pass only',
  unfiltered: 'Unfiltered',
  constant_speed: 'Constant speed',
}

function setText(id, value) {
  const element = byId(id)
  if (element.textContent !== value) element.textContent = value
}

function clock(time) {
  const hundredths = Math.round(time * 100)
  const minutes = Math.floor(hundredths / 6000)
  const rest = Math.floor(hundredths / 100) % 60
  const pad = (value) => String(value).padStart(2, '0')
  return pad(minutes) + ':' + pad(rest) + '.' + pad(hundredths % 100)
}

function readSettings() {
  return {
    ...Object.fromEntries(Object.entries(controls).map(([id, [key]]) => [key, byId(id).valueAsNumber])),
    seed: byId('seed').valueAsNumber,
  }
}

function writeSettings(settings) {
  for (const [id, [key]] of Object.entries(controls)) byId(id).value = String(settings[key])
  byId('seed').value = String(settings.seed)
  syncSettings()
}

function configText(config) {
  return [
    controls.length[1](config.tunnel_length_m),
    'Roughness ' + config.road_roughness + '/10',
    countLabel(config.curve_count, 'bend'),
    countLabel(config.traffic_count, 'car'),
    config.initial_speed_kmh + ' km/h start',
    'Seed ' + config.seed,
  ].join(' · ')
}

function syncSettings() {
  for (const [id, [, format]] of Object.entries(controls)) {
    const input = byId(id)
    const value = input.valueAsNumber
    const formatted = format(value)
    input.style.setProperty('--fill', ((value - Number(input.min)) / (Number(input.max) - Number(input.min)) * 100) + '%')
    input.setAttribute('aria-valuetext', formatted)
    setText(id + '-value', formatted)
  }
  const active = run?.simulation.config
  const edited = active && Object.entries(readSettings()).some(([key, value]) => value !== active[key])
  setText('setup-note', edited ? 'Settings changed. Start to apply them.' : 'Edits apply on the next Start.')
}

const map = new RouteMap(byId('map'))
const fallback = new FollowingMap(byId('scene-fallback'))
let view3d
let route
let initialTruth
let run
let lastSettings
let traces = new TraceData()
let events = new Map()
let exitAlert
let previousWall
let panelTime = -Infinity
let redraw = true
const initialRate = () => Number(document.querySelector('input[name=rate]:checked').value)

function setRoute(simulation) {
  route = simulation.route
  initialTruth = simulation.initial.truth
  const count = simulation.config.traffic_count
  view3d?.setRoute(route, count)
  fallback.setRoute(route)
  map.setRoute(route)
  setText('scene-config', configText(simulation.config))
  setText('bend-count', countLabel(route.bends.length, 'bend'))
  setText('bend-angles', route.bends.length
    ? route.bends.map(({ angle_deg }) => Math.abs(angle_deg) + '° ' + (angle_deg > 0 ? 'left' : 'right')).join(' · ')
    : 'Straight tunnel')
  redraw = true
}

function trackFrame(frame) {
  traces.record(frame)
  for (const event of frame.simulation.events) {
    if (Object.hasOwn(eventLabels, event.kind)) events.set(event.kind, event.time_s)
  }
  for (const event of frame.tracking.events) {
    if (event.kind !== 'exit_alert') events.set(event.kind, event.time_s)
    else if (event.method === PRIMARY_TRACKING_METHOD) {
      exitAlert = event.alert
      events.set(event.kind, event.alert.emitted_time_s)
    }
  }
}

function clearRun() {
  traces = new TraceData()
  events = new Map()
  exitAlert = undefined
  previousWall = undefined
  byId('results').hidden = true
  renderTimeline()
  redraw = true
}

function start(settings) {
  clearRun()
  run = new RunPlayback(settings, initialRate(), trackFrame)
  lastSettings = settings
  setRoute(run.simulation)
  syncSettings()
  setPlaybackButtons()
}

function reset() {
  if (!setup.reportValidity()) return
  clearRun()
  run = undefined
  setRoute(new Simulation(readSettings()))
  syncSettings()
  setPlaybackButtons()
}

function setPlaybackButtons() {
  byId('pause').disabled = !run || run.state === 'finished'
  byId('replay').disabled = !lastSettings
  setText('pause', run?.state === 'paused' ? 'Resume' : 'Pause')
}

function renderTimeline() {
  const timeline = byId('timeline')
  const keys = Object.keys(eventLabels).sort((first, second) =>
    (events.get(first) ?? Infinity) - (events.get(second) ?? Infinity))
  const key = keys.map((name) => name + (events.get(name) ?? '')).join(',')
  if (timeline.dataset.key !== key) {
    timeline.dataset.key = key
    timeline.replaceChildren(...keys.map((name) => {
      const li = document.createElement('li')
      const label = document.createElement('span')
      label.textContent = eventLabels[name]
      const timestamp = document.createElement('time')
      const at = events.get(name)
      li.dataset.active = String(at !== undefined)
      timestamp.textContent = at === undefined ? '—' : clock(at)
      if (at !== undefined) timestamp.dateTime = 'PT' + at.toFixed(3) + 'S'
      li.append(label, timestamp)
      return li
    }))
  }

  const missed = run?.state === 'finished' && !exitAlert
  byId('exit-message').dataset.alert = String(Boolean(exitAlert) || missed)
  setText('exit-message', exitAlert
    ? (events.has('side_exit_pass') ? 'Side exit guidance issued at ' : 'Side exit ahead · ') + clock(exitAlert.emitted_time_s)
    : missed ? 'Exit alert missed' : 'Waiting for an exit alert')
}

function renderReadout(truth, tracking) {
  const ego = truth.ego
  const estimate = tracking?.estimates[PRIMARY_TRACKING_METHOD]
  const mode = tracking?.mode ?? 'preview'
  const modeLabel = {
    preview: 'Ready to start',
    waiting: 'Waiting for GNSS',
    gnss: events.has('recovered') ? 'GNSS recovered' : 'GNSS active',
    fading: 'GNSS fading',
    dead_reckoning: 'Dead reckoning',
    reacquiring: 'GNSS reacquiring',
  }
  byId('gnss').dataset.mode = mode
  setText('gnss', modeLabel[mode])
  setText('run-time', clock(truth.time_s))
  setText('truth-position', distance(ego.s_m))
  setText('truth-speed', speed(ego.speed_mps))
  setText('track-position', distance(estimate?.s_m))
  setText('track-speed', speed(estimate?.speed_mps))
  setText('position-error', estimate ? signed(estimate.s_m - ego.s_m) + ' m' : '—')
  setText('uncertainty', distance(estimate?.position_std_m))
  setText('scene-stage', run?.state === 'finished' ? 'Finished' :
    run?.state === 'paused' ? 'Paused' : ego.s_m < 0 ? 'Approach' :
      ego.s_m < route.length_m ? 'In tunnel' : 'Beyond tunnel')
  const progress = Math.min(1, Math.max(0, ego.s_m / route.length_m))
  byId('progress').value = progress
  setText('route-progress', ego.s_m < 0 ? 'Approach' : Math.floor(progress * 100) + '% traversed')
  renderTimeline()
}

function renderCharts(time) {
  const axis = Number(byId('axis').value)
  const series = motionSeries(axis)
  const legend = byId('motion-key')
  if (legend.dataset.axis !== String(axis)) {
    legend.dataset.axis = String(axis)
    legend.replaceChildren(...series.map(({ label, color }) => {
      const swatch = document.createElement('i')
      swatch.style.background = color
      const item = document.createElement('span')
      item.append(swatch, label)
      return item
    }))
  }
  const motion = traces.recentMotion()
  const latestMotion = motion.at(-1)
  drawMotion(byId('motion'), motion, axis, time)
  setText('motion-value', latestMotion ? series.map((line) => line.label + ' ' + signed(line.read(latestMotion))).join(' · ') : '')

  const errors = errorSeries(byId('low-pass').checked, byId('unfiltered').checked, byId('constant').checked)
  const history = traces.errorTrace()
  const latestError = history.at(-1)
  drawErrors(byId('errors'), history, errors, time, events.get('outage_started'), events.get('recovered'))
  setText('error-value', latestError
    ? errors.filter((line) => line.read(latestError) !== null)
      .map((line) => line.label + ' ' + signed(line.read(latestError)) + ' m').join(' · ')
    : '')
}

function renderResults(metrics, config) {
  setText('results-config', configText(config))
  const { outage_started_s: outage, recovery_fix_s: fix, far_portal_s: farPortal } = metrics
  setText('results-context', [
    'GNSS loss ' + seconds(outage),
    'Recovery ' + (fix === null ? 'unavailable' : seconds(fix) + (farPortal === null ? '' : ' (' + seconds(fix - farPortal) + ' after portal)')),
    'Exit timing measured relative to the true 60 m trigger',
  ].join(' · '))
  const rows = Object.entries(metrics.methods).map(([method, { outage, exit, recovery }]) => {
    const row = document.createElement('tr')
    const heading = document.createElement('th')
    heading.scope = 'row'
    heading.textContent = methodLabels[method]
    row.append(heading)
    const timing = exit.timing_error_s === null ? 'timing unavailable' :
      Math.abs(exit.timing_error_s) < 0.05 ? 'on time' :
        number.format(Math.abs(exit.timing_error_s)) + ' s ' + (exit.timing_error_s < 0 ? 'early' : 'late')
    const cells = [
      distance(outage?.position_p95_m),
      distance(outage?.position_rmse_m),
      distance(outage?.position_peak_m),
      exit.outcome === 'missed' ? 'Missed' : timing + (exit.outcome === 'too_late' ? ' · after exit' : ''),
      recovery?.correction_m == null ? 'Unavailable' : signed(recovery.correction_m) + ' m',
      recovery?.abs_error_five_seconds_later_m == null ? 'Unavailable' : distance(recovery.abs_error_five_seconds_later_m),
    ]
    for (const text of cells) {
      const cell = document.createElement('td')
      cell.textContent = text
      row.append(cell)
    }
    return row
  })
  byId('result-rows').replaceChildren(...rows)
  const sensor = metrics.acceleration
  setText('acceleration-results', sensor
    ? 'Outage acceleration RMS error (raw → filtered, m/s²) · ' + ['Forward', 'Lateral', 'Up']
      .map((axis, index) => axis + ' ' + sensor.raw_error_rms_mps2[index].toFixed(3) +
        ' → ' + sensor.filtered_error_rms_mps2[index].toFixed(3)).join(' · ')
    : 'Outage acceleration metrics unavailable')
  byId('results').hidden = false
}

function visualPositions() {
  if (!run) return { ego: initialTruth.ego.s_m, traffic: initialTruth.traffic.map((car) => car.s_m), estimate: null }
  const { previous, current, fraction } = run
  const before = previous.simulation.truth
  const after = current.simulation.truth
  const lerp = (start, end) => start + fraction * (end - start)
  const track = current.tracking.estimates[PRIMARY_TRACKING_METHOD]?.s_m ?? null
  const priorTrack = previous.tracking.estimates[PRIMARY_TRACKING_METHOD]?.s_m
  const corrected = current.tracking.events.some((event) => event.kind === 'recovered' || event.kind === 'bend_matched')
  return {
    ego: lerp(before.ego.s_m, after.ego.s_m),
    traffic: after.traffic.map((car, index) => lerp(before.traffic[index].s_m, car.s_m)),
    estimate: track === null || priorTrack === undefined || corrected ? track : lerp(priorTrack, track),
  }
}

function draw(wall) {
  const visible = !document.hidden
  const wasRunning = run?.state === 'running'
  if (wasRunning && visible && previousWall !== undefined) {
    run.advance((wall - previousWall) / 1000)
    if (run.metrics) {
      renderResults(run.metrics, run.simulation.config)
      setPlaybackButtons()
      redraw = true
    }
  }
  previousWall = visible && run?.state === 'running' ? wall : undefined

  if (visible && (redraw || wasRunning)) {
    const positions = visualPositions()
    const view = view3d ?? fallback
    const onScreen = view.draw(positions)
    const estimate = positions.estimate
    if (estimate === null) setText('range-note', '')
    else if (estimate < -APPROACH_M || estimate > route.length_m + OVERVIEW_TAIL_M) {
      setText('range-note', 'Estimate beyond overview range at ' + distance(estimate) + (onScreen ? '' : ' · outside camera view'))
    } else {
      setText('range-note', onScreen ? '' :
        'Estimate ' + (estimate >= positions.ego ? 'ahead' : 'behind') + ' of the car and outside camera view')
    }
    if (redraw || wall - panelTime >= 95) {
      const truth = run?.current.simulation.truth ?? initialTruth
      map.draw(positions)
      renderReadout(truth, run?.current.tracking)
      renderCharts(truth.time_s)
      panelTime = wall
    }
    redraw = false
  }
  requestAnimationFrame(draw)
}

function enableFallback(message) {
  view3d?.dispose()
  view3d = undefined
  for (const id of ['scene', 'true-tag', 'estimate-tag']) byId(id).hidden = true
  byId('scene-fallback').hidden = false
  byId('renderer-note').hidden = false
  setText('renderer-note', message)
  redraw = true
}

setup.addEventListener('submit', (event) => {
  event.preventDefault()
  start(readSettings())
})
setup.addEventListener('input', syncSettings)
byId('pause').addEventListener('click', () => {
  run?.togglePause()
  previousWall = undefined
  setPlaybackButtons()
  redraw = true
})
byId('reset').addEventListener('click', reset)
byId('replay').addEventListener('click', () => {
  if (!lastSettings) return
  writeSettings(lastSettings)
  start(lastSettings)
})
for (const radio of document.querySelectorAll('input[name=rate]')) {
  radio.addEventListener('change', () => {
    if (run) run.rate = initialRate()
    previousWall = undefined
  })
}
for (const id of ['axis', 'low-pass', 'unfiltered', 'constant']) {
  byId(id).addEventListener('change', () => { redraw = true })
}
document.addEventListener('visibilitychange', () => {
  previousWall = undefined
  redraw = true
})
const resize = new ResizeObserver(() => { redraw = true })
for (const element of [byId('scene').parentElement, byId('map'), byId('errors')]) resize.observe(element)
byId('scene').addEventListener('webglcontextlost', (event) => {
  event.preventDefault()
  enableFallback('3D context lost. Showing the following map.')
})

writeSettings(initialSettings)
setRoute(new Simulation(initialSettings))
setPlaybackButtons()
requestAnimationFrame(draw)
try {
  const { TunnelScene } = await import('./scene.js')
  view3d = new TunnelScene(byId('scene'), byId('true-tag'), byId('estimate-tag'))
  view3d.setRoute(route, (run?.simulation.initial.truth ?? initialTruth).traffic.length)
  redraw = true
} catch (error) {
  console.error('Unable to initialize the Three.js renderer', error)
  enableFallback('3D unavailable. Showing the following map.')
}
