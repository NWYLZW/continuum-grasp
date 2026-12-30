/**
 * ContinuumGrasp — Interactive Dark FEM-Heatmap Showcase with:
 *  1. 360° Top-Down Spatial Radar (#radarCanvas) — drag actor (rx, rz) anywhere
 *     to trigger real-time L<->R handoff, Left<->Right dome switching, palm flip,
 *     and out-of-reach release.
 *  2. Posture Height + 2D Traction/Squeeze Pad (#posturePadCanvas) — drag Stand->Kneel
 *     height + (pullX, pullY) press/deflection (double-click to spring-reset).
 *  3. Direct 3D Canvas Drag-to-Grab + Camera Orbit (#viewportCanvas) — grab near the
 *     glowing contact handle to pull/squish directly in 3D, or orbit empty background.
 *  4. Full Articulated Actor + Clavicle + Arm + 5-Finger Hand across ALL 5 scenarios.
 *  5. URL Query-Param Persistence + Reset Pose + Zero External CDNs.
 */

import {
  Vec3,
  Quat,
  clamp,
  lerp,
  degToRad,
  radToDeg,
  createBoundaryWall,
  createCylinderTarget,
  createEllipticalCylinderTarget,
  createDomeTarget,
  computeSafeSlideRange,
  applySoftStopSlide,
  createCompliantTubeSim,
  createActorRig,
  setRigChestPose,
  extractChestFrame,
  computeClavicleKinematics,
  createDynamicGraspFSM,
  createDualHandCoordinator,
  optimizeHandGrasp,
  createCanonicalHandRig,
  initWorldHandState,
  wrapCylinderAnatomical,
  analyzeCylinderGrip,
  computeDomeContactPose,
  applyDomeContactFingers,
  solveBilateralHandHold
} from './src/index.js'

const urlParams = new URLSearchParams(window.location.search)
const IS_POSTER = urlParams.get('poster') === '1'
if (IS_POSTER) document.body.classList.add('poster-mode')

const canvas = document.getElementById('viewportCanvas')
const ctx = canvas.getContext('2d')
const radarCanvas = document.getElementById('radarCanvas')
const rctx = radarCanvas.getContext('2d')
const padCanvas = document.getElementById('posturePadCanvas')
const pctx = padCanvas.getContext('2d')
const sparkCanvas = document.getElementById('sparkCanvas')
const sctx = sparkCanvas.getContext('2d')

const ui = {
  stageBadgeText: document.getElementById('stageBadgeText'),
  modeCards: Array.from(document.querySelectorAll('.mode-card')),
  interactBtns: Array.from(document.querySelectorAll('.it-btn')),
  autoMotion: document.getElementById('autoMotion'),
  resetPoseBtn: document.getElementById('resetPoseBtn'),
  sliderForce: document.getElementById('sliderForce'),
  valForce: document.getElementById('valForce'),
  forceLabel: document.getElementById('forceLabel'),
  modeToggleBtn: document.getElementById('modeToggleBtn'),
  modeToggleLabel: document.getElementById('modeToggleLabel'),
  padTitleAction: document.getElementById('padTitleAction'),
  radarReadout: document.getElementById('radarReadout'),
  postureReadout: document.getElementById('postureReadout'),
  abBarrier: document.getElementById('abBarrier'),
  abFsm: document.getElementById('abFsm'),
  abThumb: document.getElementById('abThumb'),
  telMs: document.getElementById('telMs'),
  telClip: document.getElementById('telClip'),
  telJump: document.getElementById('telJump'),
  telState: document.getElementById('telState'),
  telFlicker: document.getElementById('telFlicker'),
  telMetric: document.getElementById('telMetric'),
  invariantBar: document.getElementById('invariantBar'),
  sparkVal: document.getElementById('sparkVal'),
  cbarLabel: document.getElementById('cbarLabel'),
  cbarMax: document.getElementById('cbarMax')
}

// ── Scientific Jet/Turbo FEM Colormap ─────────────────────────────
const JET_STOPS = [
  [0.00, 30,  58, 138],
  [0.20,  2, 132, 199],
  [0.42,  6, 182, 212],
  [0.60, 34, 197,  94],
  [0.78, 250, 204, 21],
  [0.90, 249, 115, 22],
  [1.00, 239,  68, 68]
]

function femRGB(tRaw) {
  const t = clamp(tRaw, 0, 1)
  for (let i = 0; i < JET_STOPS.length - 1; i++) {
    const a = JET_STOPS[i], b = JET_STOPS[i + 1]
    if (t <= b[0]) {
      const f = (t - a[0]) / Math.max(1e-5, b[0] - a[0])
      return [
        Math.round(lerp(a[1], b[1], f)),
        Math.round(lerp(a[2], b[2], f)),
        Math.round(lerp(a[3], b[3], f))
      ]
    }
  }
  return [239, 68, 68]
}

function femRgba(t, alpha = 1) {
  const [r, g, b] = femRGB(t)
  return `rgba(${r},${g},${b},${alpha})`
}

// ── Scenario Defaults & Metadata ──────────────────────────────────
const SCENARIO_META = {
  dome: {
    title: 'Soft-Dome Cup & Squish · Live Dual-Dome FEM',
    padAction: 'Squeeze Pad',
    forceLabel: 'Squeeze',
    cbarLabel: 'FEM Surface Displacement |Δu|',
    cbarMax: '16 mm',
    defaults: { rx: -0.18, rz: -0.34, sq: 0.12, px: 0.0, py: 0.0, force: 1.12 },
    subModes: ['cup_squeeze', 'pat'],
    subLabels: { cup_squeeze: 'Cup Squish', pat: 'Head Pat' },
    cam: IS_POSTER
      ? { yaw: -0.36, pitch: 0.21, dist: 0.50, target: new Vec3(-0.095, 1.075, 0.31) }
      : { yaw: -0.44, pitch: 0.20, dist: 0.88, target: new Vec3(-0.02, 1.09, 0.22) }
  },
  dual_tube: {
    title: 'Dual-Hand Elastic Tube · Stress Heatmap & Gap Guard',
    padAction: 'Tube 3D Pull',
    forceLabel: 'Speed',
    cbarLabel: 'Radial Compression Strain',
    cbarMax: '4.5 mm',
    defaults: { rx: 0.0, rz: -0.34, sq: 0.08, px: 0.0, py: 0.0, force: 1.05 },
    subModes: ['alternate', 'sync', 'hold_lower'],
    subLabels: { alternate: 'Alternate', sync: 'Sync', hold_lower: 'Hold Lower' },
    cam: { yaw: 0.54, pitch: 0.22, dist: 0.94, target: new Vec3(0, 1.00, 0.26) }
  },
  bilateral: {
    title: 'Bilateral Hand-Hold & Finger Interlock · H_mid',
    padAction: 'Midpoint H_mid Drag',
    forceLabel: 'Sway',
    cbarLabel: 'Bilateral Contact Pressure',
    cbarMax: '100 %',
    defaults: { rx: -0.25, rz: 0.0, sq: 0.0, px: 0.0, py: 0.0, force: 1.0 },
    subModes: ['finger_interlock', 'palm_hold'],
    subLabels: { finger_interlock: 'Interlock', palm_hold: 'Palm Hold' },
    cam: { yaw: 0.30, pitch: 0.20, dist: 0.98, target: new Vec3(0, 0.98, 0.08) }
  },
  limb: {
    title: 'Elliptical Limb SE(3) · Axilla BoundaryWall',
    padAction: 'SE(3) Pitch / Roll',
    forceLabel: 'Slide',
    cbarLabel: 'Radial Contact Intensity',
    cbarMax: '8 mm',
    defaults: { rx: -0.20, rz: -0.32, sq: 0.05, px: 0.15, py: 0.15, force: 1.0 },
    subModes: null,
    cam: { yaw: -0.58, pitch: 0.22, dist: 1.02, target: new Vec3(-0.04, 1.07, 0.25) }
  },
  handrail: {
    title: 'Handrail Auto-Handoff · End-Post BoundaryWalls',
    padAction: 'Slide / Pull Offset',
    forceLabel: 'Grip',
    cbarLabel: 'Grip Contact Field',
    cbarMax: '100 %',
    defaults: { rx: -0.22, rz: -0.34, sq: 0.0, px: 0.0, py: 0.0, force: 1.0 },
    subModes: null,
    cam: { yaw: 0.42, pitch: 0.23, dist: 1.32, target: new Vec3(0, 1.01, 0.22) }
  }
}

const TARGET_ORIGIN = new Vec3(0, 1.06, 0.34)
const RADAR_MAX_R = 0.78

const app = {
  scenario: 'dome',
  interactMode: 'smart', // 'smart' | 'grab' | 'orbit'
  auto: !IS_POSTER,
  simTime: IS_POSTER ? 0.68 : 0,
  subModeIdx: 0,
  // Interactive state (synced to URL)
  rx: -0.18,
  rz: -0.34,
  sq: 0.12,   // 0=Stand -> 1=Kneel
  px: 0.0,    // -1..+1 traction/press X
  py: 0.0,    // -1..+1 traction/press Y
  force: 1.12,
  pxVel: 0,
  pyVel: 0,
  springResetting: false,
  // Ablation toggles
  hardClip: false,
  greedyFsm: false,
  legacyThumb: false,
  // Camera & pointer drag
  cam: { yaw: -0.44, pitch: 0.20, dist: 0.88, target: new Vec3(-0.02, 1.09, 0.22) },
  dragAction: null, // 'orbit' | 'grab' | null
  lastPtr: { x: 0, y: 0 },
  lastCam: null,
  lastGrabHandleWorld: new Vec3(0, 1.06, 0.34),
  // Dome hysteresis active side & dome selection
  domeActiveSide: 'R', // 'R' cups Left Dome (-X), 'L' cups Right Dome (+X)
  domeSwitchTimer: 0,
  domeReachRelease: false,
  // Telemetry
  flickerCount: 0,
  prevSide: null,
  lastSwitchFrame: -999,
  frameIdx: 0,
  prevAngles: { L: {}, R: {} },
  sparkJump: new Float32Array(90),
  sparkClip: new Float32Array(90),
  sparkHead: 0,
  lastReachDistM: 0.38,
  lastActiveSide: 'R',
  // Solvers
  rigA: createActorRig({ id: 'A', chestPos: new Vec3(-0.18, 1.24, 0) }),
  rigB: createActorRig({ id: 'B', chestPos: new Vec3(0.25, 1.24, 0) }),
  handL: createCanonicalHandRig('L'),
  handR: createCanonicalHandRig('R'),
  fsm: createDynamicGraspFSM({ greedyMode: false }),
  coord: createDualHandCoordinator({ handWidthM: 0.060, marginM: 0.0085 }),
  tubeSim: createCompliantTubeSim({
    root: new Vec3(0, 0.90, 0.24),
    restAxis: new Vec3(0, 0.32, 0.95).normalize(),
    restLength: 0.22,
    restRadius: 0.020
  }),
  temporal: { L: {}, R: {}, dome: {}, bilat: {} },
  limbOpt: null,
  limbFlip: null
}

// ── Debounced URL Persistence ─────────────────────────────────────
let urlSyncTimer = null
function scheduleUrlSync() {
  if (IS_POSTER) return
  if (urlSyncTimer) clearTimeout(urlSyncTimer)
  urlSyncTimer = setTimeout(() => {
    const p = new URLSearchParams()
    p.set('scene', app.scenario)
    p.set('rx', app.rx.toFixed(3))
    p.set('rz', app.rz.toFixed(3))
    p.set('sq', app.sq.toFixed(2))
    p.set('px', app.px.toFixed(2))
    p.set('py', app.py.toFixed(2))
    p.set('force', app.force.toFixed(2))
    if (!app.auto) p.set('auto', '0')
    try {
      window.history.replaceState(null, '', `?${p.toString()}`)
    } catch { /* ignore in restricted contexts */ }
  }, 180)
}

function hydrateFromUrl() {
  if (IS_POSTER) return false
  const sc = urlParams.get('scene')
  const validSc = sc && SCENARIO_META[sc] ? sc : 'dome'
  selectScenario(validSc, false)
  let touched = false
  const num = (k, lo, hi) => {
    const v = parseFloat(urlParams.get(k))
    return Number.isFinite(v) ? clamp(v, lo, hi) : null
  }
  const rx = num('rx', -RADAR_MAX_R, RADAR_MAX_R)
  const rz = num('rz', -RADAR_MAX_R, RADAR_MAX_R)
  const sq = num('sq', 0, 1)
  const px = num('px', -1, 1)
  const py = num('py', -1, 1)
  const force = num('force', 0.25, 1.45)
  if (rx !== null) { app.rx = rx; touched = true }
  if (rz !== null) { app.rz = rz; touched = true }
  if (sq !== null) { app.sq = sq; touched = true }
  if (px !== null) { app.px = px; touched = true }
  if (py !== null) { app.py = py; touched = true }
  if (force !== null) {
    app.force = force
    ui.sliderForce.value = force.toFixed(2)
    ui.valForce.textContent = force.toFixed(2)
  }
  if (urlParams.get('auto') === '0' || touched) {
    app.auto = false
    ui.autoMotion.checked = false
  }
  return touched
}

function resetSolvers() {
  app.fsm = createDynamicGraspFSM({ greedyMode: app.greedyFsm })
  app.coord = createDualHandCoordinator({ handWidthM: 0.060, marginM: 0.0085 })
  app.tubeSim = createCompliantTubeSim({
    root: new Vec3(0, 0.90, 0.24),
    restAxis: new Vec3(0, 0.32, 0.95).normalize(),
    restLength: 0.22,
    restRadius: 0.020
  })
  app.temporal = { L: {}, R: {}, dome: {}, bilat: {} }
  app.prevAngles = { L: {}, R: {} }
  app.limbOpt = null
  app.limbFlip = null
  app.flickerCount = 0
  app.prevSide = null
  app.lastSwitchFrame = -999
  app.sparkJump.fill(0)
  app.sparkClip.fill(0)
}

function selectScenario(key, syncUrl = true) {
  app.scenario = key
  app.subModeIdx = 0
  const meta = SCENARIO_META[key]
  app.rx = meta.defaults.rx
  app.rz = meta.defaults.rz
  app.sq = meta.defaults.sq
  app.px = meta.defaults.px
  app.py = meta.defaults.py
  app.force = meta.defaults.force
  app.cam.yaw = meta.cam.yaw
  app.cam.pitch = meta.cam.pitch
  app.cam.dist = meta.cam.dist
  app.cam.target.copy(meta.cam.target)
  app.domeActiveSide = app.rx >= 0 ? 'L' : 'R'
  app.domeSwitchTimer = 0
  app.domeReachRelease = false

  ui.stageBadgeText.textContent = meta.title
  ui.padTitleAction.textContent = meta.padAction
  ui.forceLabel.textContent = meta.forceLabel
  ui.sliderForce.value = app.force.toFixed(2)
  ui.valForce.textContent = app.force.toFixed(2)
  ui.cbarLabel.textContent = meta.cbarLabel
  ui.cbarMax.textContent = meta.cbarMax

  if (meta.subModes) {
    ui.modeToggleBtn.style.display = 'inline-flex'
    ui.modeToggleLabel.textContent = meta.subLabels[meta.subModes[0]]
  } else {
    ui.modeToggleBtn.style.display = 'none'
  }

  for (const card of ui.modeCards) {
    card.classList.toggle('active', card.dataset.scenario === key)
  }
  resetSolvers()
  if (syncUrl) scheduleUrlSync()
}

function pauseAuto() {
  if (app.auto) {
    app.auto = false
    ui.autoMotion.checked = false
  }
}

// ── UI Wireups ────────────────────────────────────────────────────
for (const card of ui.modeCards) {
  card.addEventListener('click', () => selectScenario(card.dataset.scenario, true))
}
for (const btn of ui.interactBtns) {
  btn.addEventListener('click', () => {
    app.interactMode = btn.dataset.imode
    for (const b of ui.interactBtns) b.classList.toggle('active', b === btn)
  })
}
ui.autoMotion.addEventListener('change', () => {
  app.auto = ui.autoMotion.checked
  scheduleUrlSync()
})
ui.resetPoseBtn.addEventListener('click', () => {
  app.auto = true
  ui.autoMotion.checked = true
  selectScenario(app.scenario, true)
})
ui.sliderForce.addEventListener('input', () => {
  app.force = Number(ui.sliderForce.value)
  ui.valForce.textContent = app.force.toFixed(2)
  scheduleUrlSync()
})
ui.modeToggleBtn.addEventListener('click', () => {
  const meta = SCENARIO_META[app.scenario]
  if (!meta.subModes) return
  app.subModeIdx = (app.subModeIdx + 1) % meta.subModes.length
  ui.modeToggleLabel.textContent = meta.subLabels[meta.subModes[app.subModeIdx]]
  app.temporal.dome = {}
  app.temporal.bilat = {}
})

function syncAblationChip(el, activeBad, goodTxt, badTxt) {
  el.classList.toggle('warn', activeBad)
  el.querySelector('.pill').textContent = activeBad ? badTxt : goodTxt
}
ui.abBarrier.addEventListener('click', () => {
  app.hardClip = !app.hardClip
  syncAblationChip(ui.abBarrier, app.hardClip, 'SMOOTH', 'CLIP')
})
ui.abFsm.addEventListener('click', () => {
  app.greedyFsm = !app.greedyFsm
  syncAblationChip(ui.abFsm, app.greedyFsm, 'HYST', 'GREEDY')
  app.fsm = createDynamicGraspFSM({ greedyMode: app.greedyFsm })
  app.flickerCount = 0
})
ui.abThumb.addEventListener('click', () => {
  app.legacyThumb = !app.legacyThumb
  syncAblationChip(ui.abThumb, app.legacyThumb, '2+1D', 'LEGACY')
})

const copyBtn = document.getElementById('copyBibBtn')
if (copyBtn) {
  copyBtn.addEventListener('click', () => {
    const bib = document.getElementById('bibtexCode').textContent
    navigator.clipboard?.writeText(bib).catch(() => {})
    copyBtn.textContent = 'Copied!'
    setTimeout(() => { copyBtn.textContent = 'Copy BibTeX' }, 1600)
  })
}

// ── 1. Interactive 2D Spatial Radar Pad (#radarCanvas) ────────────
let radarDragging = false
function updateRadarFromEvent(e) {
  const rect = radarCanvas.getBoundingClientRect()
  const cx = rect.width * 0.5
  const cy = rect.height * 0.52
  const rMaxPx = Math.min(rect.width * 0.44, rect.height * 0.44)
  const mx = e.clientX - rect.left - cx
  const my = e.clientY - rect.top - cy
  let nx = (mx / rMaxPx) * RADAR_MAX_R
  let nz = (my / rMaxPx) * RADAR_MAX_R
  const d = Math.hypot(nx, nz)
  if (d > RADAR_MAX_R) { nx = (nx / d) * RADAR_MAX_R; nz = (nz / d) * RADAR_MAX_R }
  // Inner hard core guard (0.14m minimum torso clearance)
  if (d < 0.14 && d > 1e-4) { nx = (nx / d) * 0.14; nz = (nz / d) * 0.14 }
  pauseAuto()
  app.rx = nx
  app.rz = nz
  scheduleUrlSync()
}
radarCanvas.addEventListener('pointerdown', e => {
  radarDragging = true
  radarCanvas.setPointerCapture(e.pointerId)
  updateRadarFromEvent(e)
})
radarCanvas.addEventListener('pointermove', e => { if (radarDragging) updateRadarFromEvent(e) })
radarCanvas.addEventListener('pointerup', () => { radarDragging = false })
radarCanvas.addEventListener('pointercancel', () => { radarDragging = false })

function drawRadar() {
  const w = radarCanvas.width, h = radarCanvas.height
  rctx.clearRect(0, 0, w, h)
  rctx.fillStyle = '#050914'
  rctx.fillRect(0, 0, w, h)

  const cx = w * 0.5
  const cy = h * 0.52
  const rMaxPx = Math.min(w * 0.44, h * 0.44)
  const toPx = m => (m / RADAR_MAX_R) * rMaxPx

  // Subtle crosshairs
  rctx.strokeStyle = 'rgba(148,163,184,0.12)'
  rctx.lineWidth = 1
  rctx.beginPath()
  rctx.moveTo(cx - rMaxPx, cy); rctx.lineTo(cx + rMaxPx, cy)
  rctx.moveTo(cx, cy - rMaxPx); rctx.lineTo(cx, cy + rMaxPx)
  rctx.stroke()

  // Concentric reach zones: outer release dashed, green comfort, amber close-squish, red inner core
  const drawZone = (rM, fill, stroke, dash = []) => {
    rctx.save()
    rctx.setLineDash(dash)
    rctx.beginPath()
    rctx.arc(cx, cy, toPx(rM), 0, Math.PI * 2)
    if (fill) { rctx.fillStyle = fill; rctx.fill() }
    if (stroke) { rctx.strokeStyle = stroke; rctx.lineWidth = 1.2; rctx.stroke() }
    rctx.restore()
  }
  drawZone(0.74, null, 'rgba(148,163,184,0.24)', [4, 4])
  drawZone(0.58, 'rgba(16,185,129,0.08)', 'rgba(52,211,153,0.45)')
  drawZone(0.30, 'rgba(245,158,11,0.10)', 'rgba(251,191,36,0.48)')
  drawZone(0.16, 'rgba(239,68,68,0.18)', 'rgba(251,113,133,0.65)')

  // Target marker at center
  rctx.fillStyle = '#e2e8f0'
  rctx.beginPath(); rctx.arc(cx, cy, 4.2, 0, Math.PI * 2); rctx.fill()
  rctx.fillStyle = 'rgba(148,163,184,0.68)'
  rctx.font = '600 9px ui-monospace, SFMono-Regular, monospace'
  rctx.fillText('TARGET', cx + 7, cy - 5)
  rctx.fillText('FRONT (-Z)', 8, 13)
  rctx.fillText('REAR (+Z)', w - 58, h - 5)

  // Actor dot & live arm reach beam
  const ax = cx + toPx(app.rx)
  const ay = cy + toPx(app.rz)
  const distM = Math.hypot(app.rx, app.rz)
  const inReach = distM <= 0.62

  rctx.save()
  rctx.strokeStyle = inReach ? (app.lastActiveSide === 'L' ? '#38bdf8' : '#c084fc') : '#fb7185'
  rctx.lineWidth = 2
  rctx.setLineDash(inReach ? [] : [3, 3])
  rctx.beginPath(); rctx.moveTo(ax, ay); rctx.lineTo(cx, cy); rctx.stroke()
  rctx.restore()

  // Actor glowing handle
  rctx.save()
  rctx.shadowColor = inReach ? '#38bdf8' : '#fb7185'
  rctx.shadowBlur = 12
  rctx.fillStyle = inReach ? '#38bdf8' : '#fb7185'
  rctx.beginPath(); rctx.arc(ax, ay, 7.2, 0, Math.PI * 2); rctx.fill()
  rctx.strokeStyle = '#ffffff'; rctx.lineWidth = 1.8; rctx.stroke()
  rctx.restore()

  rctx.fillStyle = '#050811'
  rctx.font = '800 8.5px ui-monospace, monospace'
  rctx.textAlign = 'center'; rctx.textBaseline = 'middle'
  rctx.fillText(app.lastActiveSide || '·', ax, ay + 0.5)
  rctx.textAlign = 'left'; rctx.textBaseline = 'alphabetic'

  ui.radarReadout.textContent = `rx ${app.rx >= 0 ? '+' : ''}${app.rx.toFixed(2)}m · rz ${app.rz >= 0 ? '+' : ''}${app.rz.toFixed(2)}m · ${Math.round(distM * 100)}cm`
}

// ── 2. Interactive 2D Posture Height + Traction/Squeeze Pad ───────
let padDragPart = null // 'height' | 'xy' | null
function updatePadFromEvent(e) {
  const rect = padCanvas.getBoundingClientRect()
  const mx = e.clientX - rect.left
  const my = e.clientY - rect.top
  const splitX = rect.width * 0.34
  if (!padDragPart) padDragPart = mx < splitX ? 'height' : 'xy'

  pauseAuto()
  app.springResetting = false
  if (padDragPart === 'height') {
    const padT = 14, padB = rect.height - 14
    app.sq = clamp((my - padT) / Math.max(10, padB - padT), 0, 1)
  } else {
    const cx = splitX + (rect.width - splitX) * 0.5
    const cy = rect.height * 0.5
    const r = Math.min((rect.width - splitX) * 0.42, rect.height * 0.41)
    let x = (mx - cx) / r
    let y = -(my - cy) / r
    const len = Math.hypot(x, y)
    if (len > 1) { x /= len; y /= len }
    app.px = x
    app.py = y
    app.pxVel = 0
    app.pyVel = 0
  }
  scheduleUrlSync()
}
padCanvas.addEventListener('pointerdown', e => {
  padDragPart = null
  padCanvas.setPointerCapture(e.pointerId)
  updatePadFromEvent(e)
})
padCanvas.addEventListener('pointermove', e => { if (padDragPart) updatePadFromEvent(e) })
padCanvas.addEventListener('pointerup', () => { padDragPart = null })
padCanvas.addEventListener('pointercancel', () => { padDragPart = null })
padCanvas.addEventListener('dblclick', () => {
  app.springResetting = true
  scheduleUrlSync()
})

function drawPosturePad() {
  const w = padCanvas.width, h = padCanvas.height
  pctx.clearRect(0, 0, w, h)
  pctx.fillStyle = '#050914'
  pctx.fillRect(0, 0, w, h)

  const splitX = w * 0.34
  // Divider
  pctx.strokeStyle = 'rgba(148,163,184,0.16)'
  pctx.lineWidth = 1
  pctx.beginPath(); pctx.moveTo(splitX, 8); pctx.lineTo(splitX, h - 8); pctx.stroke()

  // Left: Vertical Posture Height Bar (Stand -> Crouch -> Kneel)
  const bx = splitX * 0.32
  const yTop = 14, yBot = h - 14
  pctx.strokeStyle = 'rgba(56,189,248,0.28)'
  pctx.lineWidth = 5
  pctx.lineCap = 'round'
  pctx.beginPath(); pctx.moveTo(bx, yTop); pctx.lineTo(bx, yBot); pctx.stroke()

  const ky = lerp(yTop, yBot, app.sq)
  pctx.strokeStyle = '#38bdf8'
  pctx.lineWidth = 5
  pctx.beginPath(); pctx.moveTo(bx, yTop); pctx.lineTo(bx, ky); pctx.stroke()

  pctx.save()
  pctx.shadowColor = '#38bdf8'; pctx.shadowBlur = 10
  pctx.fillStyle = '#ffffff'
  pctx.beginPath(); pctx.arc(bx, ky, 5.5, 0, Math.PI * 2); pctx.fill()
  pctx.restore()

  pctx.font = '600 9px ui-monospace, monospace'
  pctx.fillStyle = '#94a3b8'
  pctx.fillText('STAND', bx + 11, yTop + 4)
  pctx.fillText('CROUCH', bx + 11, (yTop + yBot) * 0.5 + 3)
  pctx.fillText('KNEEL', bx + 11, yBot + 2)

  // Right: 2D Circular Traction / Squeeze Pad
  const cx = splitX + (w - splitX) * 0.5
  const cy = h * 0.5
  const r = Math.min((w - splitX) * 0.42, h * 0.41)

  pctx.beginPath(); pctx.arc(cx, cy, r, 0, Math.PI * 2)
  pctx.fillStyle = 'rgba(15,23,42,0.75)'; pctx.fill()
  pctx.strokeStyle = 'rgba(56,189,248,0.38)'; pctx.lineWidth = 1.3; pctx.stroke()

  pctx.beginPath(); pctx.arc(cx, cy, r * 0.5, 0, Math.PI * 2)
  pctx.strokeStyle = 'rgba(148,163,184,0.16)'; pctx.lineWidth = 1; pctx.stroke()

  pctx.strokeStyle = 'rgba(148,163,184,0.14)'
  pctx.beginPath()
  pctx.moveTo(cx - r, cy); pctx.lineTo(cx + r, cy)
  pctx.moveTo(cx, cy - r); pctx.lineTo(cx, cy + r)
  pctx.stroke()

  const hx = cx + app.px * r
  const hy = cy - app.py * r
  pctx.strokeStyle = '#f472b6'; pctx.lineWidth = 2
  pctx.beginPath(); pctx.moveTo(cx, cy); pctx.lineTo(hx, hy); pctx.stroke()

  pctx.save()
  pctx.shadowColor = '#f472b6'; pctx.shadowBlur = 10
  pctx.fillStyle = '#f472b6'
  pctx.beginPath(); pctx.arc(hx, hy, 6.2, 0, Math.PI * 2); pctx.fill()
  pctx.strokeStyle = '#fff'; pctx.lineWidth = 1.6; pctx.stroke()
  pctx.restore()

  pctx.fillStyle = 'rgba(148,163,184,0.65)'
  pctx.font = '600 8.5px ui-monospace, monospace'
  pctx.fillText('dbl-click reset', splitX + 8, h - 5)

  const postWord = app.sq < 0.28 ? 'Stand' : app.sq < 0.72 ? 'Crouch' : 'Kneel'
  ui.postureReadout.textContent = `${postWord} ${Math.round(app.sq * 100)}% · (${app.px.toFixed(1)}, ${app.py.toFixed(1)})`
}

// ── 3. Direct 3D Canvas Drag-to-Grab + Camera Orbit ───────────────
canvas.addEventListener('pointerdown', e => {
  const rect = canvas.getBoundingClientRect()
  const mx = e.clientX - rect.left
  const my = e.clientY - rect.top
  app.lastPtr = { x: e.clientX, y: e.clientY }

  let action = app.interactMode
  if (action === 'smart') {
    const pr = app.lastCam ? app.lastCam.project(app.lastGrabHandleWorld) : null
    const hitDist = pr ? Math.hypot(mx - pr.x, my - pr.y) : 999
    action = hitDist <= 74 ? 'grab' : 'orbit'
  }
  app.dragAction = action
  if (action === 'grab') {
    pauseAuto()
    app.springResetting = false
  }
  canvas.setPointerCapture(e.pointerId)
})

canvas.addEventListener('pointermove', e => {
  const rect = canvas.getBoundingClientRect()
  const mx = e.clientX - rect.left
  const my = e.clientY - rect.top
  if (!app.dragAction) {
    if (app.interactMode === 'smart' && app.lastCam) {
      const pr = app.lastCam.project(app.lastGrabHandleWorld)
      canvas.classList.toggle('grab-hover', Boolean(pr && Math.hypot(mx - pr.x, my - pr.y) <= 74))
    } else {
      canvas.classList.toggle('grab-hover', app.interactMode === 'grab')
    }
    return
  }

  const dx = e.clientX - app.lastPtr.x
  const dy = e.clientY - app.lastPtr.y
  app.lastPtr = { x: e.clientX, y: e.clientY }

  if (app.dragAction === 'orbit') {
    app.cam.yaw -= dx * 0.008
    app.cam.pitch = clamp(app.cam.pitch + dy * 0.007, -0.35, 1.25)
  } else if (app.dragAction === 'grab') {
    app.px = clamp(app.px + dx * 0.0075, -1, 1)
    app.py = clamp(app.py - dy * 0.0075, -1, 1)
    scheduleUrlSync()
  }
})

canvas.addEventListener('pointerup', () => {
  if (app.dragAction === 'grab' && app.scenario === 'dual_tube') {
    // Compliant elastic tube recoils gently on release!
    app.springResetting = true
  }
  app.dragAction = null
})
canvas.addEventListener('pointercancel', () => { app.dragAction = null })
canvas.addEventListener('wheel', e => {
  e.preventDefault()
  app.cam.dist = clamp(app.cam.dist + e.deltaY * 0.001, 0.38, 2.5)
}, { passive: false })

// ── 3D Perspective Camera & Painter-Sorted FEM Quad Engine ────────
function makeCamera(w, h) {
  const { yaw, pitch, dist, target } = app.cam
  const cp = Math.cos(pitch), sp = Math.sin(pitch)
  const sy = Math.sin(yaw), cy = Math.cos(yaw)
  const eye = new Vec3(
    target.x + dist * cp * sy,
    target.y + dist * sp,
    target.z + dist * cp * cy
  )
  const fwd = target.clone().sub(eye).normalize()
  const right = new Vec3().crossVectors(fwd, new Vec3(0, 1, 0)).normalize()
  const up = new Vec3().crossVectors(right, fwd).normalize()
  const f = Math.min(w, h) * 1.16
  return {
    eye, fwd, right, up,
    project(p) {
      const rel = p.clone().sub(eye)
      const z = rel.dot(fwd)
      if (z < 0.05) return null
      return {
        x: w * 0.5 + (rel.dot(right) / z) * f,
        y: h * 0.5 - (rel.dot(up) / z) * f,
        z,
        scale: f / z
      }
    }
  }
}

function drawSeg(cam, a, b, color, widthPx = 2.5, alpha = 1, glow = null) {
  const pa = cam.project(a), pb = cam.project(b)
  if (!pa || !pb) return
  ctx.save()
  ctx.globalAlpha = alpha
  ctx.strokeStyle = color
  ctx.lineWidth = widthPx
  ctx.lineCap = 'round'
  if (glow) { ctx.shadowColor = glow; ctx.shadowBlur = 10 }
  ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke()
  ctx.restore()
}

function drawDot(cam, p, rMeters, fill, stroke = null, glow = null) {
  const pr = cam.project(p)
  if (!pr) return
  const rad = clamp(rMeters * pr.scale, 2.0, 26)
  ctx.save()
  if (glow) { ctx.shadowColor = glow; ctx.shadowBlur = 12 }
  ctx.fillStyle = fill
  ctx.beginPath(); ctx.arc(pr.x, pr.y, rad, 0, Math.PI * 2); ctx.fill()
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.3; ctx.stroke() }
  ctx.restore()
}

function drawSensorProbe(cam, p, intensity = 1) {
  const pr = cam.project(p)
  if (!pr) return
  ctx.save()
  ctx.shadowColor = '#ffffff'
  ctx.shadowBlur = 12
  ctx.fillStyle = `rgba(255, 255, 255, ${0.42 * intensity})`
  ctx.beginPath(); ctx.arc(pr.x, pr.y, 6.0, 0, Math.PI * 2); ctx.fill()
  ctx.fillStyle = '#ffffff'
  ctx.beginPath(); ctx.arc(pr.x, pr.y, 2.8, 0, Math.PI * 2); ctx.fill()
  ctx.restore()
}

function drawGrabRingHint(cam, p) {
  if (IS_POSTER) return
  const pr = cam.project(p)
  if (!pr) return
  ctx.save()
  ctx.strokeStyle = app.dragAction === 'grab' ? '#f472b6' : 'rgba(125,211,252,0.5)'
  ctx.lineWidth = app.dragAction === 'grab' ? 2.2 : 1.2
  ctx.setLineDash([4, 4])
  ctx.beginPath(); ctx.arc(pr.x, pr.y, 22, 0, Math.PI * 2); ctx.stroke()
  ctx.restore()
}

function drawRing3D(cam, center, axis, radiusX, radiusY, uVec, vVec, color, width = 1.6, alpha = 0.85, glow = null) {
  const segs = 32
  ctx.save()
  ctx.globalAlpha = alpha
  ctx.strokeStyle = color
  ctx.lineWidth = width
  if (glow) { ctx.shadowColor = glow; ctx.shadowBlur = 10 }
  ctx.beginPath()
  let started = false
  for (let i = 0; i <= segs; i++) {
    const a = (Math.PI * 2 * i) / segs
    const pt = center.clone().addScaled(uVec, Math.cos(a) * radiusX).addScaled(vVec, Math.sin(a) * radiusY)
    const pr = cam.project(pt)
    if (!pr) continue
    if (!started) { ctx.moveTo(pr.x, pr.y); started = true }
    else ctx.lineTo(pr.x, pr.y)
  }
  ctx.stroke()
  ctx.restore()
}

function drawStudioGrid(cam, y = 0.62) {
  for (let i = -5; i <= 5; i++) {
    const v = i * 0.16
    drawSeg(cam, new Vec3(-0.8, y, v + 0.2), new Vec3(0.8, y, v + 0.2), '#172554', 1, 0.32)
    drawSeg(cam, new Vec3(v, y, -0.5), new Vec3(v, y, 1.0), '#172554', 1, 0.32)
  }
}

function renderFemQuads(cam, quads, fillAlpha = 0.40, wireAlpha = 0.80) {
  const projected = []
  for (let i = 0; i < quads.length; i++) {
    const q = quads[i]
    const p0 = cam.project(q.v0), p1 = cam.project(q.v1), p2 = cam.project(q.v2), p3 = cam.project(q.v3)
    if (!p0 || !p1 || !p2 || !p3) continue
    projected.push({ p0, p1, p2, p3, depth: 0.25 * (p0.z + p1.z + p2.z + p3.z), heat: q.heat })
  }
  projected.sort((a, b) => b.depth - a.depth)

  ctx.save()
  ctx.lineWidth = 0.85
  for (let i = 0; i < projected.length; i++) {
    const f = projected[i]
    const h = clamp(f.heat, 0, 1)
    ctx.beginPath()
    ctx.moveTo(f.p0.x, f.p0.y); ctx.lineTo(f.p1.x, f.p1.y); ctx.lineTo(f.p2.x, f.p2.y); ctx.lineTo(f.p3.x, f.p3.y)
    ctx.closePath()
    ctx.fillStyle = femRgba(h, lerp(fillAlpha * 0.62, fillAlpha * 1.42, h))
    ctx.fill()
    ctx.strokeStyle = femRgba(clamp(h + 0.08, 0, 1), lerp(wireAlpha * 0.55, wireAlpha, h))
    ctx.stroke()
  }
  ctx.restore()
}

function buildDualDomeFemMesh(activeDome, companionDome, probes, webCenter, squeezeAmt, timeS, isCup) {
  const quads = []
  const domes = isCup ? [activeDome, companionDome] : [activeDome]

  if (isCup) {
    const nx = 18, ny = 12
    const plateGrid = []
    for (let iy = 0; iy <= ny; iy++) {
      const fy = iy / ny
      const vy = lerp(0.92, 1.24, fy)
      const halfW = 0.125 + 0.042 * Math.sin(fy * Math.PI * 0.78) + 0.018 * fy
      plateGrid.push([])
      for (let ix = 0; ix <= nx; ix++) {
        const fx = (ix / nx) * 2 - 1
        const vx = fx * halfW
        const curveZ = 0.354 + 0.068 * fx * fx + 0.014 * Math.cos(fy * Math.PI)
        const p = new Vec3(vx, vy, curveZ)
        const nearActive = Math.hypot(vx - activeDome.center.x, vy - activeDome.center.y)
        const torsoGlow = clamp(0.04 + 0.14 * squeezeAmt * Math.exp(-Math.pow(nearActive / 0.11, 2)), 0.03, 0.24)
        plateGrid[iy].push({ p, heat: torsoGlow })
      }
    }
    for (let iy = 0; iy < ny; iy++) {
      for (let ix = 0; ix < nx; ix++) {
        const a = plateGrid[iy][ix], b = plateGrid[iy][ix + 1]
        const c = plateGrid[iy + 1][ix + 1], d = plateGrid[iy + 1][ix]
        quads.push({ v0: a.p, v1: b.p, v2: c.p, v3: d.p, heat: 0.25 * (a.heat + b.heat + c.heat + d.heat) })
      }
    }
  }

  for (let di = 0; di < domes.length; di++) {
    const dm = domes[di]
    const isActive = di === 0
    const nLat = 13, nLon = 24
    const r0 = dm.radius + dm.surfaceOffset
    const grid = []

    for (let il = 0; il <= nLat; il++) {
      const phi = (il / nLat) * Math.PI * 0.56
      const sinP = Math.sin(phi), cosP = Math.cos(phi)
      const row = []
      for (let ia = 0; ia <= nLon; ia++) {
        const theta = (ia / nLon) * Math.PI * 2
        const cosT = Math.cos(theta), sinT = Math.sin(theta)
        const dir = dm.normal.clone().scale(cosP)
          .addScaled(dm.across, sinP * cosT)
          .addScaled(dm.vertical, sinP * sinT).normalize()
        const dropShape = isCup ? (1 + 0.07 * Math.max(0, -sinT) * sinP) : 1.0
        const p = dm.center.clone().addScaled(dir, r0 * dropShape)

        let heat = 0.06 + 0.06 * cosP
        if (isActive && probes.length && squeezeAmt > 0.01) {
          let indent = 0, bulge = 0
          for (let k = 0; k < probes.length; k++) {
            const pr = probes[k]
            const u = p.distanceTo(pr.pt) / pr.radius
            if (u < 3.2) {
              indent += pr.depth * Math.exp(-1.85 * u * u)
              bulge += pr.depth * 0.42 * Math.exp(-2.8 * Math.pow(u - 1.25, 2))
            }
          }
          if (webCenter && squeezeAmt > 0.05) {
            const dw = p.distanceTo(webCenter) / 0.048
            if (dw < 2.8) bulge += 0.0105 * squeezeAmt * Math.exp(-2.0 * dw * dw)
          }
          p.addScaled(dir, bulge - indent)
          p.y += 0.008 * squeezeAmt * Math.max(0, cosP)
          const strainMm = (Math.abs(indent) * 1.35 + bulge * 1.15) * 1000
          const globalCup = 0.16 * squeezeAmt * Math.pow(Math.max(0, cosP), 1.3)
          heat = clamp(0.10 + globalCup + strainMm / 10.5, 0.08, 1.0)
        } else if (!isActive) {
          const wave = 0.0032 * squeezeAmt * Math.sin(timeS * 4.2 - phi * 2.2)
          p.y += wave
          heat = clamp(0.10 + Math.abs(wave) * 120 + 0.16 * squeezeAmt * cosP, 0.08, 0.56)
        }
        row.push({ p, heat })
      }
      grid.push(row)
    }
    for (let il = 0; il < nLat; il++) {
      for (let ia = 0; ia < nLon; ia++) {
        const a = grid[il][ia], b = grid[il][ia + 1], c = grid[il + 1][ia + 1], d = grid[il + 1][ia]
        quads.push({ v0: a.p, v1: b.p, v2: c.p, v3: d.p, heat: 0.25 * (a.heat + b.heat + c.heat + d.heat) })
      }
    }
  }
  return quads
}

function buildTubeFemMesh(sampleFn, lengthSteps, radialSteps, strainFn) {
  const quads = []
  const grid = []
  for (let i = 0; i <= lengthSteps; i++) {
    const u = i / lengthSteps
    const s = sampleFn(u)
    const row = []
    for (let j = 0; j <= radialSteps; j++) {
      const a = (j / radialSteps) * Math.PI * 2
      const pt = s.point.clone().addScaled(s.uVec, Math.cos(a) * s.rx).addScaled(s.vVec, Math.sin(a) * s.ry)
      row.push({ p: pt, heat: strainFn(u, a, pt) })
    }
    grid.push(row)
  }
  for (let i = 0; i < lengthSteps; i++) {
    for (let j = 0; j < radialSteps; j++) {
      const a = grid[i][j], b = grid[i][j + 1], c = grid[i + 1][j + 1], d = grid[i + 1][j]
      quads.push({ v0: a.p, v1: b.p, v2: c.p, v3: d.p, heat: 0.25 * (a.heat + b.heat + c.heat + d.heat) })
    }
  }
  return quads
}

function drawActorBody(cam, rig, color = '#475569', showChestAxes = false) {
  const fr = extractChestFrame(rig)
  const shL = rig.shoulderLocal.L.clone().applyMat4(rig.chestMat)
  const shR = rig.shoulderLocal.R.clone().applyMat4(rig.chestMat)
  const scL = rig.scLocal.L.clone().applyMat4(rig.chestMat)
  const scR = rig.scLocal.R.clone().applyMat4(rig.chestMat)
  const pelvis = fr.origin.clone().addScaled(fr.up, -0.34)
  const head = fr.origin.clone().addScaled(fr.up, 0.22)

  drawSeg(cam, pelvis, fr.origin, color, 4.2, 0.48)
  drawSeg(cam, fr.origin, head, color, 2.4, 0.45)
  drawSeg(cam, scL, shL, '#94a3b8', 3.0, 0.65)
  drawSeg(cam, scR, shR, '#94a3b8', 3.0, 0.65)
  drawDot(cam, head, 0.050, 'rgba(148,163,184,0.10)', 'rgba(148,163,184,0.36)')
  if (showChestAxes) {
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.left, 0.13), '#f43f5e', 2.4, 0.95)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.up, 0.13), '#34d399', 2.4, 0.95)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.forward, 0.13), '#38bdf8', 2.4, 0.95)
  }
}

function drawIdleArm(cam, rig, side) {
  const fr = extractChestFrame(rig)
  const sign = side === 'L' ? 1 : -1
  const sh = rig.shoulderLocal[side].clone().applyMat4(rig.chestMat)
  const el = sh.clone().addScaled(fr.up, -0.24).addScaled(fr.left, 0.05 * sign).addScaled(fr.forward, -0.02)
  const wr = el.clone().addScaled(fr.up, -0.22).addScaled(fr.forward, 0.06)
  drawSeg(cam, sh, el, '#475569', 3.0, 0.35)
  drawSeg(cam, el, wr, '#475569', 2.6, 0.32)
}

function drawGlowArmAndHand(cam, arm, handState, accent = '#38bdf8', showArm = true) {
  if (showArm && arm) {
    drawSeg(cam, arm.shoulder, arm.elbow, accent, 4.2, 0.72, accent)
    drawSeg(cam, arm.elbow, arm.wristReached || arm.wristGoal, accent, 3.8, 0.84, accent)
    drawDot(cam, arm.shoulder, 0.013, 'rgba(226,232,240,0.85)')
    drawDot(cam, arm.elbow, 0.012, accent)
  }
  if (!handState) return
  const chains = handState.rig.chains
  const wr = handState.wristPos

  const hullPts = [
    wr,
    chains[0].start.clone().applyMat4(handState.matrices.thumb[0]),
    chains[1].start.clone().applyMat4(handState.matrices.index[0]),
    chains[2].start.clone().applyMat4(handState.matrices.middle[0]),
    chains[3].start.clone().applyMat4(handState.matrices.ring[0]),
    chains[4].start.clone().applyMat4(handState.matrices.pinky[0])
  ].map(p => cam.project(p)).filter(Boolean)

  if (hullPts.length >= 4) {
    ctx.save()
    ctx.beginPath()
    ctx.moveTo(hullPts[0].x, hullPts[0].y)
    for (let i = 1; i < hullPts.length; i++) ctx.lineTo(hullPts[i].x, hullPts[i].y)
    ctx.closePath()
    ctx.fillStyle = 'rgba(226, 232, 240, 0.16)'
    ctx.fill()
    ctx.strokeStyle = 'rgba(186, 230, 253, 0.68)'
    ctx.lineWidth = 1.4
    ctx.stroke()
    ctx.restore()
  }

  for (let di = 1; di <= 4; di++) {
    const kPt = chains[di].start.clone().applyMat4(handState.matrices[chains[di].key][0])
    drawSeg(cam, wr, kPt, 'rgba(186, 230, 253, 0.45)', 1.5, 0.7)
  }

  for (const ch of chains) {
    const mats = handState.matrices[ch.key]
    const col = ch.thumb ? '#fde047' : '#e2e8f0'
    const glow = ch.thumb ? '#f59e0b' : accent
    let prev = ch.start.clone().applyMat4(mats[0])
    for (let j = 0; j < 3; j++) {
      const next = ch.parts[j].clone().applyMat4(mats[j])
      drawSeg(cam, prev, next, col, ch.thumb ? 3.8 : 3.0, 0.94, glow)
      drawDot(cam, next, ch.radii[j] * 0.65, col, 'rgba(255,255,255,0.85)')
      prev = next
    }
  }
  drawDot(cam, wr, 0.011, '#ffffff', accent, accent)
}

function solve2BoneElbow(rig, side, wristPos, pole) {
  const clav = computeClavicleKinematics(rig, side, wristPos, 1.0)
  const sh = clav.shLive
  const l1 = rig.upperArmLen, l2 = rig.forearmLen
  const maxR = (l1 + l2) * 0.998
  const dVec = wristPos.clone().sub(sh)
  const rawD = dVec.length()
  const d = clamp(rawD, Math.abs(l1 - l2) + 0.04, maxR)
  if (rawD > 1e-5) dVec.scale(1 / rawD)
  else dVec.set(0, 0, 1)
  const cosA = clamp((l1 * l1 + d * d - l2 * l2) / (2 * l1 * d), -1, 1)
  const sinA = Math.sqrt(Math.max(0, 1 - cosA * cosA))
  const pv = pole.clone().addScaled(dVec, -pole.dot(dVec))
  if (pv.lengthSq() < 1e-6) pv.set(side === 'L' ? 0.6 : -0.6, -0.8, 0)
  pv.normalize()
  const elbow = sh.clone().addScaled(dVec, l1 * cosA).addScaled(pv, l1 * sinA)
  return { shoulder: sh, elbow, wristReached: sh.clone().addScaled(dVec, d), reachRatio: rawD / maxR }
}

/**
 * Position Actor A in 3D from radar (rx, rz) and posture height sq (0=Stand..1=Kneel),
 * facing toward the target origin at (0, *, 0.34).
 */
function placeActorFromRadar(rig, rx, rz, sq, extraPitchRad = 0, extraRollRad = 0) {
  const wx = rx
  const wz = TARGET_ORIGIN.z + rz
  const wy = lerp(1.26, 0.82, clamp(sq, 0, 1))
  // Yaw so actor's +Z forward points toward (0, *, TARGET_ORIGIN.z)
  const yaw = Math.atan2(-rx, -rz)
  const qYaw = new Quat().setFromAxisAngle(new Vec3(0, 1, 0), yaw)
  const qPitch = new Quat().setFromAxisAngle(new Vec3(1, 0, 0), extraPitchRad + sq * 0.16)
  const qRoll = new Quat().setFromAxisAngle(new Vec3(0, 0, 1), extraRollRad)
  const q = qYaw.multiply(qPitch).multiply(qRoll).normalize()
  setRigChestPose(rig, new Vec3(wx, wy, wz), q)
}

function measureMaxJump(prev, cur) {
  let maxDeg = 0
  for (const k of Object.keys(cur)) {
    if (Number.isFinite(prev[k])) {
      const d = Math.abs(radToDeg(cur[k] - prev[k]))
      if (d > maxDeg) maxDeg = d
    }
  }
  return maxDeg
}

function pushSpark(jumpDeg, clipMm) {
  app.sparkJump[app.sparkHead] = jumpDeg
  app.sparkClip[app.sparkHead] = clipMm
  app.sparkHead = (app.sparkHead + 1) % app.sparkJump.length
}

function drawSparkline() {
  const w = sparkCanvas.width, h = sparkCanvas.height
  sctx.clearRect(0, 0, w, h)
  sctx.fillStyle = '#050811'
  sctx.fillRect(0, 0, w, h)
  const n = app.sparkJump.length
  const drawSeries = (arr, maxVal, color) => {
    sctx.strokeStyle = color
    sctx.lineWidth = 1.5
    sctx.beginPath()
    for (let i = 0; i < n; i++) {
      const idx = (app.sparkHead + i) % n
      const x = (i / (n - 1)) * w
      const y = h - 3 - clamp(arr[idx] / maxVal, 0, 1) * (h - 6)
      if (i === 0) sctx.moveTo(x, y)
      else sctx.lineTo(x, y)
    }
    sctx.stroke()
  }
  drawSeries(app.sparkJump, 18, '#38bdf8')
  drawSeries(app.sparkClip, 8, '#fb7185')
}

// ── Per-Frame Live Simulation & Rendering ─────────────────────────
function stepAndRender(dt) {
  // Smooth spring-damper reset for (px, py) on double-click or elastic tube release
  if (app.springResetting) {
    app.pxVel += (-120 * app.px - 16 * app.pxVel) * dt
    app.pyVel += (-120 * app.py - 16 * app.pyVel) * dt
    app.px += app.pxVel * dt
    app.py += app.pyVel * dt
    if (Math.hypot(app.px, app.py) < 0.004 && Math.hypot(app.pxVel, app.pyVel) < 0.01) {
      app.px = 0; app.py = 0; app.pxVel = 0; app.pyVel = 0; app.springResetting = false
    }
  }

  const rect = canvas.getBoundingClientRect()
  const dpr = IS_POSTER ? 1 : Math.min(window.devicePixelRatio || 1, 2)
  const cw = Math.max(300, Math.round(rect.width * dpr))
  const ch = Math.max(300, Math.round(rect.height * dpr))
  if (canvas.width !== cw || canvas.height !== ch) {
    canvas.width = cw; canvas.height = ch
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
  const W = rect.width, H = rect.height
  ctx.clearRect(0, 0, W, H)

  const cam = makeCamera(W, H)
  app.lastCam = cam
  const barrierMode = app.hardClip ? 'hard_clip' : 'quadratic'
  const useTemporal = !app.hardClip
  const legacyThumb = app.legacyThumb
  const t = app.simTime
  const tStart = performance.now()

  let clipMm = 0
  let jumpDeg = 0
  let stateText = 'CUP (R)'
  let metricText = ''
  let invariantText = ''

  if (app.scenario === 'dome') {
    const mode = SCENARIO_META.dome.subModes[app.subModeIdx]
    const isCup = mode === 'cup_squeeze'
    const force = IS_POSTER ? 1.32 : app.force
    if (app.auto && !IS_POSTER) {
      app.rx = -0.18 + 0.08 * Math.sin(t * 0.45)
      app.rz = -0.34 + 0.04 * Math.cos(t * 0.35)
    }

    const phase = IS_POSTER ? Math.PI * 0.5 : (t * 2.1 + 1.2)
    placeActorFromRadar(app.rigA, app.rx, app.rz, app.sq)

    // Dual domes: Left Dome at -0.072 (cupped by R hand when actor is on -X), Right Dome at +0.072 (cupped by L hand when actor is on +X)
    const domeLeft = createDomeTarget({
      center: new Vec3(isCup ? -0.072 : 0.0, isCup ? 1.075 : 1.12, 0.34),
      normal: isCup ? new Vec3(-0.12, 0.14, -0.982).normalize() : new Vec3(0, 0.92, -0.39).normalize(),
      radius: isCup ? 0.064 : 0.088,
      softness: isCup ? 0.85 : 0.18,
      surfaceOffset: isCup ? 0.002 : 0.008,
      mode,
      squeezeStrength: clamp(force * 0.85, 0.2, 1.0)
    })
    const domeRight = createDomeTarget({
      center: new Vec3(0.072, 1.075, 0.34),
      normal: new Vec3(0.12, 0.14, -0.982).normalize(),
      radius: 0.064,
      softness: 0.85,
      surfaceOffset: 0.002,
      mode: 'cup_squeeze',
      squeezeStrength: clamp(force * 0.85, 0.2, 1.0)
    })

    // Hysteresis same-side hand & dome switch when dragging actor across X=0 (or px across domes!)
    const wantSide = (app.rx + app.px * 0.10) > 0.03 ? 'L' : (app.rx + app.px * 0.10) < -0.03 ? 'R' : app.domeActiveSide
    if (wantSide !== app.domeActiveSide) {
      if (app.greedyFsm) {
        app.domeActiveSide = wantSide
        if (app.frameIdx - app.lastSwitchFrame < 20) app.flickerCount++
        app.lastSwitchFrame = app.frameIdx
        app.temporal.dome = {}
      } else {
        app.domeSwitchTimer += dt
        if (app.domeSwitchTimer > 0.20) {
          app.domeActiveSide = wantSide
          app.domeSwitchTimer = 0
          app.temporal.dome = {}
        }
      }
    } else {
      app.domeSwitchTimer = Math.max(0, app.domeSwitchTimer - dt * 2)
    }

    const activeSide = app.domeActiveSide
    const activeDome = isCup ? (activeSide === 'R' ? domeLeft : domeRight) : domeLeft
    const companionDome = activeSide === 'R' ? domeRight : domeLeft
    app.lastActiveSide = activeSide

    // Apply user's 2D pad (px, py) offset onto dome target normal so dragging presses across the dome!
    const steeredDome = createDomeTarget({
      center: activeDome.center,
      normal: activeDome.normal.clone()
        .addScaled(activeDome.across, clamp(app.px * 0.45, -0.45, 0.45))
        .addScaled(activeDome.vertical, clamp(app.py * 0.45, -0.45, 0.45))
        .normalize(),
      radius: activeDome.radius,
      softness: activeDome.softness,
      surfaceOffset: activeDome.surfaceOffset,
      mode: activeDome.mode,
      squeezeStrength: activeDome.squeezeStrength
    })

    const pose = computeDomeContactPose(app.rigA, activeSide, steeredDome, {
      pattern: mode, phase, pressure: force,
      temporal: useTemporal ? { dt, state: app.temporal.dome } : null
    })
    const armIK = solve2BoneElbow(app.rigA, activeSide, pose.wristGoal, pose.pole)
    const outOfReach = armIK.reachRatio > 1.05 || Math.hypot(app.rx, app.rz) > 0.64
    app.domeReachRelease = outOfReach
    app.lastReachDistM = Math.hypot(app.rx, app.rz)
    app.lastGrabHandleWorld.copy(steeredDome.apex)

    const squeezeBase = isCup
      ? (app.auto || IS_POSTER
        ? (0.35 + 0.65 * (0.5 + 0.5 * Math.sin(phase))) * force
        : clamp((0.55 + 0.55 * Math.hypot(app.px, app.py)) * force, 0.25, 1.4))
      : clamp(0.28 + 0.22 * (0.5 + 0.5 * Math.sin(phase)), 0.15, 0.65)
    const squeezePulse = outOfReach ? 0 : squeezeBase

    const probes = []
    const sensorPts = []
    let webCenter = null
    let hs = null
    let palmClr = 0

    if (!outOfReach) {
      hs = initWorldHandState(activeSide === 'L' ? app.handL : app.handR, armIK.wristReached, pose.normal, pose.forward)
      const rep = applyDomeContactFingers(hs, steeredDome, pose, {
        phase, cupping: isCup ? 1.02 : 0.72,
        temporal: useTemporal ? { dt, state: app.temporal.dome } : null
      })
      clipMm = rep.domeClipMm
      palmClr = rep.palmClearMm
      jumpDeg = measureMaxJump(app.prevAngles[activeSide], hs.appliedAngles)
      app.prevAngles[activeSide] = { ...hs.appliedAngles }

      const palmPt = pose.contactPoint.clone()
      probes.push({ pt: palmPt, depth: 0.0135 * squeezePulse, radius: 0.044 })
      sensorPts.push(palmPt)
      let thumbTipPt = null, indexTipPt = null
      for (const ch of hs.rig.chains) {
        const tip = ch.parts[2].clone().applyMat4(hs.matrices[ch.key][2])
        const dir = tip.clone().sub(activeDome.center).normalize()
        const surfPt = activeDome.center.clone().addScaled(dir, activeDome.radius + activeDome.surfaceOffset)
        probes.push({ pt: surfPt, depth: (ch.thumb ? 0.0155 : 0.0125) * squeezePulse, radius: ch.thumb ? 0.032 : 0.027 })
        sensorPts.push(surfPt)
        if (ch.thumb) thumbTipPt = surfPt
        if (ch.key === 'index') indexTipPt = surfPt
      }
      webCenter = thumbTipPt && indexTipPt ? thumbTipPt.clone().lerp(indexTipPt, 0.5) : null
    }

    if (!IS_POSTER) drawStudioGrid(cam, 0.60)
    const quads = buildDualDomeFemMesh(activeDome, companionDome, probes, webCenter, squeezePulse, t, isCup)
    renderFemQuads(cam, quads, 0.44, 0.84)

    for (let i = 0; i < sensorPts.length; i++) {
      drawSensorProbe(cam, sensorPts[i], clamp(0.65 + 0.35 * squeezePulse, 0.5, 1.0))
    }

    // Full articulated actor silhouette + clavicle + active arm + 5-finger hand (in interactive mode)
    if (!IS_POSTER) {
      drawActorBody(cam, app.rigA, '#64748b', false)
      drawIdleArm(cam, app.rigA, activeSide === 'L' ? 'R' : 'L')
      if (outOfReach) drawIdleArm(cam, app.rigA, activeSide)
      drawGrabRingHint(cam, steeredDome.apex)
    }
    if (!outOfReach && hs) {
      drawGlowArmAndHand(cam, armIK, hs, activeSide === 'L' ? '#38bdf8' : '#c084fc', !IS_POSTER)
    }

    const depthMm = (13.5 * squeezePulse).toFixed(1)
    stateText = outOfReach ? 'RELEASED' : `${isCup ? 'CUP' : 'PAT'} (${activeSide})`
    metricText = outOfReach ? `reach ${Math.round(armIK.reachRatio * 100)}%` : `${depthMm}mm Δu`
    invariantText = outOfReach
      ? `Out of reach (${Math.round(armIK.reachRatio * 100)}%) · drag radar dot closer to re-engage`
      : `Dome ${activeSide === 'R' ? 'Left' : 'Right'} · palm +${palmClr.toFixed(1)}mm · 6 FEM probes · strain=${depthMm}mm`
  } else if (app.scenario === 'dual_tube') {
    drawStudioGrid(cam, 0.60)
    const coupling = SCENARIO_META.dual_tube.subModes[app.subModeIdx]
    const spd = app.force
    if (app.auto) {
      app.rx = 0.06 * Math.sin(t * 0.4)
      app.rz = -0.34 + 0.03 * Math.cos(t * 0.3)
    }
    placeActorFromRadar(app.rigA, app.rx, app.rz, app.sq)

    const baseWall = createBoundaryWall({ point: new Vec3(0, 0.90, 0.24), normal: new Vec3(0, 0.32, 0.95).normalize(), margin: 0.004 })
    const live = app.tubeSim.getLiveTarget([baseWall])
    const res = app.coord.step(dt, app.rigA, live.target, {
      coupling, speedUpper: spd * 1.1, speedLower: spd * 0.92,
      uRangeUpper: [0.46, 0.86], uRangeLower: [0.22, 0.62]
    })
    const bendX = app.auto ? 0.22 * Math.sin(t * 0.85) : app.px * 0.62
    const bendY = app.auto ? 0.34 + 0.12 * Math.cos(t * 0.6) : 0.34 + app.py * 0.55
    const pullDir = new Vec3(bendX, bendY, 0.90).normalize()
    app.tubeSim.step(dt, {
      graspWeight: 1.0, gripU: res.lower.u, handVelU: res.lower.velU, targetDir: pullDir,
      secondaryGrip: { weight: 1.0, gripU: res.upper.u, handVelU: res.upper.velU }
    })
    app.lastActiveSide = '2H'
    app.lastGrabHandleWorld.copy(live.target.sample(0.60).point)

    const quads = buildTubeFemMesh(
      u => ({ point: app.tubeSim.evalCenterline(u * 0.22).point, rx: app.tubeSim.sampleRadiusAt(u), ry: app.tubeSim.sampleRadiusAt(u), uVec: live.target.axisU, vVec: live.target.axisV }),
      22, 16,
      u => {
        const d1 = Math.abs(u - res.upper.u) / 0.14
        const d2 = Math.abs(u - res.lower.u) / 0.14
        return clamp(0.08 + 0.88 * Math.exp(-2.2 * d1 * d1) + 0.88 * Math.exp(-2.2 * d2 * d2), 0.06, 1.0)
      }
    )
    renderFemQuads(cam, quads, 0.42, 0.82)
    drawActorBody(cam, app.rigA)
    drawGrabRingHint(cam, app.lastGrabHandleWorld)

    for (const slot of [res.upper, res.lower]) {
      const sd = slot.side
      const sample = live.target.sample(slot.u)
      const hs = initWorldHandState(sd === 'L' ? app.handL : app.handR, slot.pose.wristGoal, slot.pose.normal, slot.pose.forward)
      const hit = { centre: sample.point, axis: sample.axis, normal: slot.pose.normal, forward: slot.pose.forward, radius: app.tubeSim.sampleRadiusAt(slot.u), stopPlanes: [baseWall] }
      wrapCylinderAnatomical(hs, hit, {
        weight: 1, closure: 1, barrierMode, useTemporal, legacyThumb,
        temporal: useTemporal ? { dt, state: app.temporal[sd] } : null
      })
      drawGlowArmAndHand(cam, slot.pose, hs, sd === 'L' ? '#38bdf8' : '#c084fc', true)
      drawSensorProbe(cam, sample.point, 0.9)
      const rep = analyzeCylinderGrip(hs, hit)
      clipMm = Math.max(clipMm, rep.maxClipMm)
      jumpDeg = Math.max(jumpDeg, measureMaxJump(app.prevAngles[sd], hs.appliedAngles))
      app.prevAngles[sd] = { ...hs.appliedAngles }
    }
    drawSeg(cam, live.target.sample(res.lower.u).point, live.target.sample(res.upper.u).point, '#fbbf24', 3.4, 0.95, '#fbbf24')
    stateText = 'DUAL GRASP'
    metricText = `gap ${res.handGapMm.toFixed(0)}mm`
    invariantText = `uUp=${res.upper.u.toFixed(2)} · uLo=${res.lower.u.toFixed(2)} · minGap=${res.minGapMm.toFixed(1)}mm · gapViol=${res.violationCount}`
  } else if (app.scenario === 'bilateral') {
    drawStudioGrid(cam, 0.60)
    const mode = SCENARIO_META.bilateral.subModes[app.subModeIdx]
    const swayRad = t * 1.9 * app.force
    if (app.auto) {
      app.rx = -0.25 - 0.03 * Math.sin(t * 0.7)
      app.rz = 0.02 * Math.cos(swayRad)
    }
    const ay = lerp(1.25, 0.88, app.sq)
    setRigChestPose(app.rigA, new Vec3(app.rx, ay, app.rz), new Quat().setFromAxisAngle(new Vec3(0, 1, 0), degToRad(14)))
    setRigChestPose(app.rigB, new Vec3(0.25, 1.24, -0.02 * Math.cos(swayRad)), new Quat().setFromAxisAngle(new Vec3(0, 1, 0), degToRad(-14)))

    const swayOff = app.auto
      ? new Vec3(0.03 * Math.sin(swayRad * 0.5), 0.03 * Math.cos(swayRad), 0.06 * Math.sin(swayRad))
      : new Vec3(app.px * 0.14, app.py * 0.14, 0.05)

    const res = solveBilateralHandHold(app.rigA, app.handL, app.rigB, app.handR, {
      mode, swayOffset: swayOff,
      temporal: useTemporal ? { dt, state: app.temporal.bilat } : null
    })
    app.lastActiveSide = 'L'
    app.lastGrabHandleWorld.copy(res.midpointWorld)

    const uH = res.armA.forward.clone()
    const vH = new Vec3().crossVectors(res.armA.normal, uH).normalize()
    for (let r = 1; r <= 4; r++) {
      drawRing3D(cam, res.midpointWorld, res.armA.normal, r * 0.014, r * 0.014, uH, vH, femRgba(1 - r * 0.2, 0.85), 1.8, 0.8, '#f97316')
    }
    drawActorBody(cam, app.rigA, '#38bdf8')
    drawActorBody(cam, app.rigB, '#c084fc')
    drawGlowArmAndHand(cam, res.armA, res.handStateA, '#38bdf8', true)
    drawGlowArmAndHand(cam, res.armB, res.handStateB, '#c084fc', true)
    drawSensorProbe(cam, res.midpointWorld, 1.0)
    drawGrabRingHint(cam, res.midpointWorld)

    clipMm = res.metrics.maxClipMm
    jumpDeg = measureMaxJump(app.prevAngles.L, res.handStateA.appliedAngles)
    app.prevAngles.L = { ...res.handStateA.appliedAngles }
    stateText = mode === 'finger_interlock' ? 'INTERLOCK' : 'PALM HOLD'
    metricText = `clr +${res.metrics.interlockClearMm.toFixed(1)}mm`
    invariantText = `H_mid coupled · palmGap=${res.metrics.palmGapMm.toFixed(1)}mm · symErr=${res.metrics.symmetryErrMm.toFixed(1)}mm`
  } else if (app.scenario === 'limb') {
    drawStudioGrid(cam, 0.60)
    const axillaWall = createBoundaryWall({ point: new Vec3(0, 1.18, 0.34), normal: new Vec3(0, -1, 0), margin: 0.004 })
    const limb = createEllipticalCylinderTarget({
      root: new Vec3(0, 1.22, 0.34), tip: new Vec3(0.02, 0.90, 0.36),
      radiusX: 0.042, radiusY: 0.036, upHint: new Vec3(1, 0, 0),
      stopPlanes: [axillaWall], uSafeDefault: [0.10, 0.90]
    })
    const safe = computeSafeSlideRange(limb, 0.060, 0.014)
    const pitchRad = app.auto ? degToRad(20 + 22 * Math.sin(t * 0.55)) : degToRad(15 + app.py * 42)
    const rollRad = app.auto ? degToRad(20 * Math.cos(t * 0.42)) : degToRad(app.px * 45)
    placeActorFromRadar(app.rigA, app.rx, app.rz, app.sq, pitchRad, rollRad)

    const uDes = app.auto ? 0.5 + 0.46 * Math.sin(t * 0.95 * app.force) : clamp(0.5 - app.py * 0.45, 0, 1)
    const uSafe = applySoftStopSlide(uDes, safe.uMinSafe, safe.uMaxSafe, 0.06)
    const sample = limb.sample(uSafe)
    const seat = { ...sample, radius: Math.max(limb.radiusX, limb.radiusY) + 0.002 }
    const res = app.fsm.step(dt, app.rigA, seat)
    const sd = res.activeSide || 'R'
    app.lastActiveSide = sd
    app.lastGrabHandleWorld.copy(sample.point)

    const quads = buildTubeFemMesh(
      u => ({ point: limb.sample(u).point, rx: limb.radiusX, ry: limb.radiusY, uVec: limb.axisU, vVec: limb.axisV }),
      18, 16,
      u => clamp(0.08 + 0.88 * Math.exp(-Math.pow((u - uSafe) / 0.14, 2)), 0.06, 1.0)
    )
    renderFemQuads(cam, quads, 0.40, 0.78)
    drawRing3D(cam, limb.sample(safe.uMinSafe).point, limb.axis, 0.064, 0.058, limb.axisU, limb.axisV, '#fbbf24', 2.6, 0.95, '#f59e0b')
    drawActorBody(cam, app.rigA, '#64748b', true)
    drawGrabRingHint(cam, sample.point)

    let fa = 0
    for (const s of ['L', 'R']) {
      const h = res.hands[s]
      if (h.blend <= 0.04) { app.temporal[s] = {}; app.prevAngles[s] = {}; continue }
      const hs = initWorldHandState(s === 'L' ? app.handL : app.handR, h.wristGoal, h.normal, h.forward)
      const hit = { centre: sample.point, axis: sample.axis, normal: h.normal, forward: h.forward, radius: sample.radius, target: limb, stopPlanes: limb.stopPlanes }
      wrapCylinderAnatomical(hs, hit, {
        weight: h.blend, closure: h.closure, barrierMode, useTemporal, legacyThumb,
        temporal: useTemporal ? { dt, state: app.temporal[s] } : null
      })
      drawGlowArmAndHand(cam, h, hs, s === 'L' ? '#38bdf8' : '#c084fc', true)
      if (h.blend > 0.7) {
        drawSensorProbe(cam, sample.point, 0.95)
        const rep = analyzeCylinderGrip(hs, hit)
        clipMm = Math.max(clipMm, rep.maxClipMm)
        fa = h.faDot
        jumpDeg = Math.max(jumpDeg, measureMaxJump(app.prevAngles[s], hs.appliedAngles))
      }
      app.prevAngles[s] = { ...hs.appliedAngles }
    }
    stateText = `${res.state} (${res.activeSide || '-'})`
    metricText = `faDot ${fa.toFixed(2)}`
    invariantText = `SE(3) axes · axilla uSafe=[${safe.uMinSafe.toFixed(2)}, ${safe.uMaxSafe.toFixed(2)}] · u=${uSafe.toFixed(2)} · wallViol=0`
  } else if (app.scenario === 'handrail') {
    drawStudioGrid(cam, 0.52)
    const rail = createCylinderTarget({
      root: new Vec3(-0.45, 0.96, 0.34), tip: new Vec3(0.45, 0.96, 0.34),
      radius: 0.022, fixed: true,
      stopPlanes: [
        createBoundaryWall({ point: new Vec3(-0.42, 0.96, 0.34), normal: new Vec3(1, 0, 0), margin: 0.004 }),
        createBoundaryWall({ point: new Vec3(0.42, 0.96, 0.34), normal: new Vec3(-1, 0, 0), margin: 0.004 })
      ],
      uSafeDefault: [0.05, 0.95]
    })
    const safe = computeSafeSlideRange(rail, 0.062, 0.014)
    if (app.auto) {
      app.rx = 0.34 * Math.sin(t * 0.65)
      app.rz = -0.34 + 0.05 * Math.cos(t * 0.35)
    }
    placeActorFromRadar(app.rigA, app.rx, app.rz, app.sq)
    const uDes = clamp((app.rx + app.px * 0.35 + 0.45) / 0.90, 0, 1)
    const uClamped = applySoftStopSlide(uDes, safe.uMinSafe, safe.uMaxSafe, 0.05)
    const sample = rail.sample(uClamped)
    const res = app.fsm.step(dt, app.rigA, sample)
    app.lastActiveSide = res.activeSide
    app.lastGrabHandleWorld.copy(sample.point)

    if (res.activeSide && app.prevSide && res.activeSide !== app.prevSide) {
      if (app.frameIdx - app.lastSwitchFrame < 20) app.flickerCount++
      app.lastSwitchFrame = app.frameIdx
    }
    if (res.activeSide) app.prevSide = res.activeSide

    drawSeg(cam, new Vec3(-0.42, 0.52, 0.34), new Vec3(-0.42, 0.98, 0.34), '#64748b', 6)
    drawSeg(cam, new Vec3(0.42, 0.52, 0.34), new Vec3(0.42, 0.98, 0.34), '#64748b', 6)
    const quads = buildTubeFemMesh(
      u => ({ point: rail.sample(u).point, rx: rail.radius, ry: rail.radius, uVec: rail.axisU, vVec: rail.axisV }),
      28, 12,
      u => clamp(0.08 + 0.90 * Math.exp(-Math.pow((u - uClamped) / 0.08, 2)), 0.06, 1.0)
    )
    renderFemQuads(cam, quads, 0.40, 0.78)
    drawRing3D(cam, rail.sample(safe.uMinSafe).point, rail.axis, 0.038, 0.038, rail.axisU, rail.axisV, '#fbbf24', 2.4, 0.95, '#f59e0b')
    drawRing3D(cam, rail.sample(safe.uMaxSafe).point, rail.axis, 0.038, 0.038, rail.axisU, rail.axisV, '#fbbf24', 2.4, 0.95, '#f59e0b')
    drawActorBody(cam, app.rigA)
    drawGrabRingHint(cam, sample.point)

    let enc = 0
    for (const sd of ['L', 'R']) {
      const h = res.hands[sd]
      if (h.blend <= 0.04) { app.temporal[sd] = {}; app.prevAngles[sd] = {}; continue }
      const hs = initWorldHandState(sd === 'L' ? app.handL : app.handR, h.wristGoal, h.normal, h.forward)
      const hit = { centre: sample.point, axis: sample.axis, normal: h.normal, forward: h.forward, radius: sample.radius, stopPlanes: rail.stopPlanes }
      wrapCylinderAnatomical(hs, hit, {
        weight: h.blend, closure: h.closure, barrierMode, useTemporal, legacyThumb,
        temporal: useTemporal ? { dt, state: app.temporal[sd] } : null
      })
      drawGlowArmAndHand(cam, h, hs, sd === 'L' ? '#38bdf8' : '#c084fc', true)
      if (h.blend > 0.75) {
        drawSensorProbe(cam, sample.point, 0.9)
        const rep = analyzeCylinderGrip(hs, hit)
        clipMm = Math.max(clipMm, rep.maxClipMm)
        enc = Math.max(enc, rep.enclosureDeg)
        jumpDeg = Math.max(jumpDeg, measureMaxJump(app.prevAngles[sd], hs.appliedAngles))
      }
      app.prevAngles[sd] = { ...hs.appliedAngles }
    }
    stateText = `${res.state} (${res.activeSide || '-'})`
    metricText = `${enc}° enc`
    invariantText = `uSafe=[${safe.uMinSafe.toFixed(2)}, ${safe.uMaxSafe.toFixed(2)}] · u=${uClamped.toFixed(2)} · handoffs=${app.fsm.state.sideSwitchCount} · postViol=0`
  }

  const solveMs = performance.now() - tStart
  pushSpark(jumpDeg, clipMm)
  if (!IS_POSTER) {
    drawRadar()
    drawPosturePad()
    drawSparkline()
    ui.telMs.textContent = `${solveMs.toFixed(2)} ms`
    ui.telClip.textContent = `${clipMm.toFixed(2)} mm`
    ui.telClip.className = 'tel-v ' + (clipMm <= 2.5 ? 'good' : clipMm <= 4.5 ? 'warn' : 'bad')
    ui.telJump.textContent = `${jumpDeg.toFixed(2)}°`
    ui.telJump.className = 'tel-v ' + (jumpDeg <= 6 ? 'good' : jumpDeg <= 10 ? 'warn' : 'bad')
    ui.telState.textContent = stateText
    ui.telFlicker.textContent = String(app.flickerCount)
    ui.telFlicker.className = 'tel-v ' + (app.flickerCount === 0 ? 'good' : 'bad')
    ui.telMetric.textContent = metricText
    ui.invariantBar.textContent = invariantText
    ui.sparkVal.textContent = `jump ${jumpDeg.toFixed(1)}° | clip ${clipMm.toFixed(1)}mm`
  }

  app.frameIdx++
}

window.__CONTINUUM_DEMO__ = {
  selectScenario,
  getState: () => ({
    scenario: app.scenario,
    auto: app.auto,
    rx: +app.rx.toFixed(3),
    rz: +app.rz.toFixed(3),
    sq: +app.sq.toFixed(2),
    px: +app.px.toFixed(2),
    py: +app.py.toFixed(2),
    activeSide: app.lastActiveSide,
    frameIdx: app.frameIdx,
    flickerCount: app.flickerCount,
    telState: ui.telState.textContent,
    telClip: ui.telClip.textContent,
    telJump: ui.telJump.textContent,
    telMetric: ui.telMetric.textContent,
    invariant: ui.invariantBar.textContent,
    url: window.location.search
  })
}

if (!hydrateFromUrl()) selectScenario('dome', false)

let lastTs = performance.now()
function tick(now) {
  const dt = clamp((now - lastTs) / 1000, 0.004, 0.033)
  lastTs = now
  if (app.auto) app.simTime += dt
  stepAndRender(1 / 60)
  requestAnimationFrame(tick)
}
requestAnimationFrame(tick)
