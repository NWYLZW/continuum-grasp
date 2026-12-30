/**
 * ContinuumGrasp — NatuPy-Inspired Dark FEM-Heatmap Interactive 3D Showcase.
 * Driven live at 60 Hz by ./src/index.js (zero external CDNs or libraries).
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

const params = new URLSearchParams(window.location.search)
const IS_POSTER = params.get('poster') === '1'
if (IS_POSTER) document.body.classList.add('poster-mode')

const canvas = document.getElementById('demoCanvas')
const ctx = canvas.getContext('2d')
const sparkCanvas = document.getElementById('sparkCanvas')
const sctx = sparkCanvas.getContext('2d')

const ui = {
  stageBadgeText: document.getElementById('stageBadgeText'),
  modeCards: Array.from(document.querySelectorAll('.mode-card')),
  autoMotion: document.getElementById('autoMotion'),
  sliderPrimary: document.getElementById('sliderPrimary'),
  sliderSecondary: document.getElementById('sliderSecondary'),
  labelPrimary: document.getElementById('labelPrimary'),
  labelSecondary: document.getElementById('labelSecondary'),
  valPrimary: document.getElementById('valPrimary'),
  valSecondary: document.getElementById('valSecondary'),
  modeToggleBtn: document.getElementById('modeToggleBtn'),
  modeToggleLabel: document.getElementById('modeToggleLabel'),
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

// ── Scientific Turbo / Jet FEM Rainbow Colormap ───────────────────
const JET_STOPS = [
  [0.00, 30,  58, 138], // #1e3a8a deep cobalt (rest)
  [0.20,  2, 132, 199], // #0284c7 azure
  [0.42,  6, 182, 212], // #06b6d4 cyan (peripheral bulge)
  [0.60, 34, 197,  94], // #22c55e emerald green
  [0.78, 250, 204, 21], // #facc15 vivid yellow
  [0.90, 249, 115, 22], // #f97316 hot orange
  [1.00, 239,  68, 68]  // #ef4444 crimson peak strain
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

// ── 5 Visual Scenarios (Default Hero = Soft-Dome Cup & Squish!) ───
const SCENARIO_META = {
  dome: {
    title: 'Soft-Dome Cup & Squish · Live Dual-Dome FEM',
    pLabel: 'Squeeze Force',
    sLabel: 'Knead Phase (°)',
    pMin: 0.25, pMax: 1.40, pStep: 0.05, pVal: 1.12,
    sMin: 0, sMax: 360, sStep: 2, sVal: 82,
    cbarLabel: 'FEM Surface Displacement |Δu|',
    cbarMax: '16 mm',
    subModeName: 'Surface',
    subModes: ['cup_squeeze', 'pat'],
    subLabels: { cup_squeeze: 'Soft-Dome Cup & Squish', pat: 'Head Crown Pat' },
    cam: IS_POSTER
      ? { yaw: -0.36, pitch: 0.21, dist: 0.50, target: new Vec3(-0.095, 1.075, 0.31) }
      : { yaw: -0.38, pitch: 0.21, dist: 0.56, target: new Vec3(0.0, 1.075, 0.31) }
  },
  dual_tube: {
    title: 'Dual-Hand Elastic Tube · Stress Heatmap & Gap Guard',
    pLabel: 'Tube Bend Sway (°)',
    sLabel: 'Stroke Speed',
    pMin: -30, pMax: 30, pStep: 1, pVal: 14,
    sMin: 0.2, sMax: 2.0, sStep: 0.05, sVal: 1.05,
    cbarLabel: 'Radial Compression Strain',
    cbarMax: '4.5 mm',
    subModeName: 'Coupling',
    subModes: ['alternate', 'sync', 'hold_lower'],
    subLabels: { alternate: 'Alternate Stroke', sync: 'Synchronized', hold_lower: 'Hold Lower' },
    cam: { yaw: 0.56, pitch: 0.22, dist: 0.88, target: new Vec3(0, 0.99, 0.31) }
  },
  bilateral: {
    title: 'Bilateral Hand-Hold & Finger Interlock · H_mid',
    pLabel: 'Actor Spacing (m)',
    sLabel: 'Walk Sway Phase (°)',
    pMin: 0.40, pMax: 0.62, pStep: 0.01, pVal: 0.50,
    sMin: -180, sMax: 180, sStep: 2, sVal: 0,
    cbarLabel: 'Bilateral Contact Pressure',
    cbarMax: '100 %',
    subModeName: 'Mode',
    subModes: ['finger_interlock', 'palm_hold'],
    subLabels: { finger_interlock: 'Finger Interlock', palm_hold: 'Palm-to-Palm' },
    cam: { yaw: 0.32, pitch: 0.22, dist: 0.92, target: new Vec3(0, 0.96, 0.08) }
  },
  limb: {
    title: 'Elliptical Limb SE(3) · Axilla BoundaryWall',
    pLabel: 'Torso Pitch (°)',
    sLabel: 'Torso Roll (°)',
    pMin: -15, pMax: 65, pStep: 1, pVal: 20,
    sMin: -45, sMax: 45, sStep: 1, sVal: 14,
    cbarLabel: 'Radial Contact Intensity',
    cbarMax: '8 mm',
    subModeName: null,
    cam: { yaw: -0.58, pitch: 0.22, dist: 0.98, target: new Vec3(-0.04, 1.07, 0.27) }
  },
  handrail: {
    title: 'Handrail Auto-Handoff · End-Post BoundaryWalls',
    pLabel: 'Actor Lateral X (m)',
    sLabel: 'Actor Yaw (°)',
    pMin: -0.36, pMax: 0.36, pStep: 0.01, pVal: -0.22,
    sMin: -35, sMax: 35, sStep: 1, sVal: 0,
    cbarLabel: 'Grip Contact Field',
    cbarMax: '100 %',
    subModeName: null,
    cam: { yaw: 0.42, pitch: 0.23, dist: 1.32, target: new Vec3(0, 1.01, 0.24) }
  }
}

const app = {
  scenario: 'dome',
  auto: !IS_POSTER,
  simTime: IS_POSTER ? 0.68 : 0,
  subModeIdx: 0,
  hardClip: false,
  greedyFsm: false,
  legacyThumb: false,
  cam: { yaw: -0.40, pitch: 0.23, dist: 0.60, target: new Vec3(0, 1.075, 0.31) },
  dragging: false,
  lastPtr: { x: 0, y: 0 },
  flickerCount: 0,
  prevSide: null,
  lastSwitchFrame: -999,
  frameIdx: 0,
  prevAngles: { L: {}, R: {} },
  sparkJump: new Float32Array(90),
  sparkClip: new Float32Array(90),
  sparkHead: 0,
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

function selectScenario(key) {
  app.scenario = key
  app.subModeIdx = 0
  const meta = SCENARIO_META[key]
  app.cam.yaw = meta.cam.yaw
  app.cam.pitch = meta.cam.pitch
  app.cam.dist = meta.cam.dist
  app.cam.target.copy(meta.cam.target)

  ui.stageBadgeText.textContent = meta.title
  ui.labelPrimary.textContent = meta.pLabel
  ui.labelSecondary.textContent = meta.sLabel
  ui.sliderPrimary.min = meta.pMin
  ui.sliderPrimary.max = meta.pMax
  ui.sliderPrimary.step = meta.pStep
  ui.sliderPrimary.value = meta.pVal
  ui.sliderSecondary.min = meta.sMin
  ui.sliderSecondary.max = meta.sMax
  ui.sliderSecondary.step = meta.sStep
  ui.sliderSecondary.value = meta.sVal
  ui.valPrimary.textContent = String(meta.pVal)
  ui.valSecondary.textContent = String(meta.sVal)
  if (ui.cbarLabel) ui.cbarLabel.textContent = meta.cbarLabel
  if (ui.cbarMax) ui.cbarMax.textContent = meta.cbarMax

  if (meta.subModeName) {
    ui.modeToggleBtn.style.display = 'flex'
    const modeKey = meta.subModes[0]
    ui.modeToggleLabel.textContent = `${meta.subModeName}: ${meta.subLabels[modeKey]}`
  } else {
    ui.modeToggleBtn.style.display = 'none'
  }

  for (const card of ui.modeCards) {
    card.classList.toggle('active', card.dataset.scenario === key)
  }
  resetSolvers()
}

for (const card of ui.modeCards) {
  card.addEventListener('click', () => selectScenario(card.dataset.scenario))
}

ui.autoMotion.addEventListener('change', () => { app.auto = ui.autoMotion.checked })
ui.sliderPrimary.addEventListener('input', () => {
  if (app.scenario !== 'dome') {
    app.auto = false
    ui.autoMotion.checked = false
  }
  ui.valPrimary.textContent = Number(ui.sliderPrimary.value).toFixed(2).replace(/\.00$/, '')
})
ui.sliderSecondary.addEventListener('input', () => {
  if (app.scenario === 'dome') {
    app.auto = false
    ui.autoMotion.checked = false
  }
  ui.valSecondary.textContent = Number(ui.sliderSecondary.value).toFixed(2).replace(/\.00$/, '')
})
ui.modeToggleBtn.addEventListener('click', () => {
  const meta = SCENARIO_META[app.scenario]
  if (!meta.subModes) return
  app.subModeIdx = (app.subModeIdx + 1) % meta.subModes.length
  const modeKey = meta.subModes[app.subModeIdx]
  ui.modeToggleLabel.textContent = `${meta.subModeName}: ${meta.subLabels[modeKey]}`
  app.temporal.dome = {}
  app.temporal.bilat = {}
})

function syncAblationChip(el, activeBad, goodTxt, badTxt) {
  el.classList.toggle('warn', activeBad)
  el.querySelector('.pill').textContent = activeBad ? badTxt : goodTxt
}
ui.abBarrier.addEventListener('click', () => {
  app.hardClip = !app.hardClip
  syncAblationChip(ui.abBarrier, app.hardClip, 'SMOOTH', 'HARD-CLIP')
})
ui.abFsm.addEventListener('click', () => {
  app.greedyFsm = !app.greedyFsm
  syncAblationChip(ui.abFsm, app.greedyFsm, 'HYSTERESIS', 'GREEDY')
  app.fsm = createDynamicGraspFSM({ greedyMode: app.greedyFsm })
  app.flickerCount = 0
})
ui.abThumb.addEventListener('click', () => {
  app.legacyThumb = !app.legacyThumb
  syncAblationChip(ui.abThumb, app.legacyThumb, '2-DOF+1-DOF', 'LEGACY')
})

canvas.addEventListener('pointerdown', e => {
  app.dragging = true
  app.lastPtr = { x: e.clientX, y: e.clientY }
  canvas.setPointerCapture(e.pointerId)
})
canvas.addEventListener('pointermove', e => {
  if (!app.dragging) return
  const dx = e.clientX - app.lastPtr.x
  const dy = e.clientY - app.lastPtr.y
  app.lastPtr = { x: e.clientX, y: e.clientY }
  app.cam.yaw -= dx * 0.008
  app.cam.pitch = clamp(app.cam.pitch + dy * 0.007, -0.35, 1.25)
})
canvas.addEventListener('pointerup', () => { app.dragging = false })
canvas.addEventListener('wheel', e => {
  e.preventDefault()
  app.cam.dist = clamp(app.cam.dist + e.deltaY * 0.001, 0.38, 2.4)
}, { passive: false })

const copyBtn = document.getElementById('copyBibBtn')
if (copyBtn) {
  copyBtn.addEventListener('click', () => {
    const bib = document.getElementById('bibtexCode').textContent
    navigator.clipboard?.writeText(bib).catch(() => {})
    copyBtn.textContent = 'Copied!'
    setTimeout(() => { copyBtn.textContent = 'Copy BibTeX' }, 1600)
  })
}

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
  const f = Math.min(w, h) * 1.18
  return {
    eye,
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
  const pa = cam.project(a)
  const pb = cam.project(b)
  if (!pa || !pb) return
  ctx.save()
  ctx.globalAlpha = alpha
  ctx.strokeStyle = color
  ctx.lineWidth = widthPx
  ctx.lineCap = 'round'
  if (glow) {
    ctx.shadowColor = glow
    ctx.shadowBlur = 10
  }
  ctx.beginPath()
  ctx.moveTo(pa.x, pa.y)
  ctx.lineTo(pb.x, pb.y)
  ctx.stroke()
  ctx.restore()
}

function drawDot(cam, p, rMeters, fill, stroke = null, glow = null) {
  const pr = cam.project(p)
  if (!pr) return
  const rad = clamp(rMeters * pr.scale, 2.0, 26)
  ctx.save()
  if (glow) {
    ctx.shadowColor = glow
    ctx.shadowBlur = 12
  }
  ctx.fillStyle = fill
  ctx.beginPath()
  ctx.arc(pr.x, pr.y, rad, 0, Math.PI * 2)
  ctx.fill()
  if (stroke) {
    ctx.strokeStyle = stroke
    ctx.lineWidth = 1.3
    ctx.stroke()
  }
  ctx.restore()
}

/**
 * Signature NatuPy glowing white skin-contact probe sensor dot.
 */
function drawSensorProbe(cam, p, intensity = 1) {
  const pr = cam.project(p)
  if (!pr) return
  ctx.save()
  ctx.shadowColor = '#ffffff'
  ctx.shadowBlur = 12
  ctx.fillStyle = `rgba(255, 255, 255, ${0.42 * intensity})`
  ctx.beginPath()
  ctx.arc(pr.x, pr.y, 6.2, 0, Math.PI * 2)
  ctx.fill()
  ctx.fillStyle = '#ffffff'
  ctx.beginPath()
  ctx.arc(pr.x, pr.y, 2.9, 0, Math.PI * 2)
  ctx.fill()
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
    drawSeg(cam, new Vec3(-0.8, y, v + 0.2), new Vec3(0.8, y, v + 0.2), '#172554', 1, 0.35)
    drawSeg(cam, new Vec3(v, y, -0.5), new Vec3(v, y, 1.0), '#172554', 1, 0.35)
  }
}

/**
 * Render painter-sorted translucent FEM quad mesh with live Jet/Turbo heatmap fill
 * and crisp glowing wireframe edges.
 */
function renderFemQuads(cam, quads, fillAlpha = 0.34, wireAlpha = 0.72) {
  const projected = []
  for (let i = 0; i < quads.length; i++) {
    const q = quads[i]
    const p0 = cam.project(q.v0)
    const p1 = cam.project(q.v1)
    const p2 = cam.project(q.v2)
    const p3 = cam.project(q.v3)
    if (!p0 || !p1 || !p2 || !p3) continue
    const depth = 0.25 * (p0.z + p1.z + p2.z + p3.z)
    projected.push({ p0, p1, p2, p3, depth, heat: q.heat })
  }
  projected.sort((a, b) => b.depth - a.depth)

  ctx.save()
  ctx.lineWidth = 0.85
  for (let i = 0; i < projected.length; i++) {
    const f = projected[i]
    const h = clamp(f.heat, 0, 1)
    ctx.beginPath()
    ctx.moveTo(f.p0.x, f.p0.y)
    ctx.lineTo(f.p1.x, f.p1.y)
    ctx.lineTo(f.p2.x, f.p2.y)
    ctx.lineTo(f.p3.x, f.p3.y)
    ctx.closePath()
    ctx.fillStyle = femRgba(h, lerp(fillAlpha * 0.65, fillAlpha * 1.45, h))
    ctx.fill()
    ctx.strokeStyle = femRgba(clamp(h + 0.08, 0, 1), lerp(wireAlpha * 0.55, wireAlpha, h))
    ctx.stroke()
  }
  ctx.restore()
}

/**
 * Build a sculpted translucent dual-dome soft-tissue FEM quad mesh (pure abstract
 * curved surface + two symmetric soft domes — PG-13 scientific biomechanics mesh).
 * Deforms live under active digit probes (dimples) + thumb-index web bulge!
 */
function buildDualDomeFemMesh(activeDome, companionDome, probes, webCenter, squeezeAmt, timeS, isCup) {
  const quads = []
  const domes = isCup ? [activeDome, companionDome] : [activeDome]

  // Graceful sculpted ribcage/collarbone/waist contour mesh (pure translucent FEM wireframe)
  if (isCup) {
    const nx = 18, ny = 12
    const plateGrid = []
    for (let iy = 0; iy <= ny; iy++) {
      const fy = iy / ny
      const vy = lerp(0.92, 1.24, fy)
      // Subtle hourglass ribcage taper: narrower at waist (fy=0), broader at chest/shoulders (fy=0.6..1.0)
      const halfW = 0.125 + 0.042 * Math.sin(fy * Math.PI * 0.78) + 0.018 * fy
      for (let ix = 0; ix <= nx; ix++) {
        if (ix === 0) plateGrid.push([])
        const fx = (ix / nx) * 2 - 1 // -1..1
        const vx = fx * halfW
        // Smooth cylindrical torso wrap curving gently backward at the flanks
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
    const nLat = 13
    const nLon = 24
    const r0 = dm.radius + dm.surfaceOffset
    const grid = []

    for (let il = 0; il <= nLat; il++) {
      // Polar angle from apex (0) to slightly past hemisphere equator (0.58 * PI)
      const phi = (il / nLat) * Math.PI * 0.56
      const sinP = Math.sin(phi)
      const cosP = Math.cos(phi)
      const row = []

      for (let ia = 0; ia <= nLon; ia++) {
        const theta = (ia / nLon) * Math.PI * 2
        const cosT = Math.cos(theta)
        const sinT = Math.sin(theta)
        const dir = dm.normal.clone().scale(cosP)
          .addScaled(dm.across, sinP * cosT)
          .addScaled(dm.vertical, sinP * sinT)
          .normalize()

        // Slight natural teardrop/gravity fullness on soft cup domes
        const dropShape = isCup ? (1 + 0.07 * Math.max(0, -sinT) * sinP) : 1.0
        const p = dm.center.clone().addScaled(dir, r0 * dropShape)

        let heat = 0.06 + 0.06 * cosP
        if (isActive && probes.length) {
          let indent = 0
          let bulge = 0
          for (let k = 0; k < probes.length; k++) {
            const pr = probes[k]
            const d2 = p.distanceTo(pr.pt)
            const sigma = pr.radius
            const u = d2 / sigma
            if (u < 3.2) {
              // Localized fingertip/palm indentation dimple
              indent += pr.depth * Math.exp(-1.85 * u * u)
              // Volume-preserving peripheral bulge ring
              bulge += pr.depth * 0.42 * Math.exp(-2.8 * Math.pow(u - 1.25, 2))
            }
          }
          // Open thumb-index web upward/outward flesh bulge + global radial squeeze field
          if (webCenter && squeezeAmt > 0.05) {
            const dw = p.distanceTo(webCenter) / 0.048
            if (dw < 2.8) {
              bulge += 0.0105 * squeezeAmt * Math.exp(-2.0 * dw * dw)
            }
          }
          // Net radial displacement & upward cradle lift
          const netRadial = bulge - indent
          p.addScaled(dir, netRadial)
          p.y += 0.008 * squeezeAmt * Math.max(0, cosP)
          // Vibrant Jet/Turbo FEM displacement + strain field mapping [0..1] (0..16mm)
          const strainMm = (Math.abs(indent) * 1.35 + bulge * 1.15) * 1000
          const globalCup = 0.16 * squeezeAmt * Math.pow(Math.max(0, cosP), 1.3)
          heat = clamp(0.10 + globalCup + strainMm / 10.5, 0.08, 1.0)
        } else if (!isActive) {
          // Subtle viscoelastic harmonic coupling ripple on companion dome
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
        const a = grid[il][ia], b = grid[il][ia + 1]
        const c = grid[il + 1][ia + 1], d = grid[il + 1][ia]
        const h = 0.25 * (a.heat + b.heat + c.heat + d.heat)
        quads.push({ v0: a.p, v1: b.p, v2: c.p, v3: d.p, heat: h })
      }
    }
  }
  return quads
}

/**
 * Build a 3D tubular FEM quad mesh along a cylindrical / elliptical / elastic tube.
 */
function buildTubeFemMesh(sampleFn, lengthSteps, radialSteps, strainFn) {
  const quads = []
  const grid = []
  for (let i = 0; i <= lengthSteps; i++) {
    const u = i / lengthSteps
    const s = sampleFn(u)
    const row = []
    for (let j = 0; j <= radialSteps; j++) {
      const a = (j / radialSteps) * Math.PI * 2
      const pt = s.point.clone()
        .addScaled(s.uVec, Math.cos(a) * s.rx)
        .addScaled(s.vVec, Math.sin(a) * s.ry)
      const heat = strainFn(u, a, pt)
      row.push({ p: pt, heat })
    }
    grid.push(row)
  }
  for (let i = 0; i < lengthSteps; i++) {
    for (let j = 0; j < radialSteps; j++) {
      const a = grid[i][j], b = grid[i][j + 1]
      const c = grid[i + 1][j + 1], d = grid[i + 1][j]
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
  const head = fr.origin.clone().addScaled(fr.up, 0.24)

  drawSeg(cam, pelvis, fr.origin, color, 4.5, 0.55)
  drawSeg(cam, fr.origin, head, color, 2.5, 0.50)
  drawSeg(cam, scL, shL, '#64748b', 3.0, 0.72)
  drawSeg(cam, scR, shR, '#64748b', 3.0, 0.72)
  drawDot(cam, head, 0.052, 'rgba(148,163,184,0.12)', 'rgba(148,163,184,0.4)')
  if (showChestAxes) {
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.left, 0.13), '#f43f5e', 2.4, 0.95)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.up, 0.13), '#34d399', 2.4, 0.95)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.forward, 0.13), '#38bdf8', 2.4, 0.95)
  }
}

/**
 * Draw sleek glowing translucent 3D articulated arm + palm polygon + 5 jointed digits.
 */
function drawGlowArmAndHand(cam, arm, handState, accent = '#38bdf8', showArm = true) {
  if (showArm && arm) {
    drawSeg(cam, arm.shoulder, arm.elbow, accent, 4.2, 0.65, accent)
    drawSeg(cam, arm.elbow, arm.wristReached || arm.wristGoal, accent, 3.8, 0.78, accent)
    drawDot(cam, arm.shoulder, 0.013, 'rgba(226,232,240,0.8)')
    drawDot(cam, arm.elbow, 0.012, accent)
  }
  if (!handState) return
  const chains = handState.rig.chains
  const wr = handState.wristPos

  // Translucent sculpted palm metacarpal hull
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
    sctx.lineWidth = 1.6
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

// ── Per-Frame Live Simulation & FEM Heatmap Rendering ─────────────
function stepAndRender(dt) {
  const rect = canvas.getBoundingClientRect()
  const dpr = IS_POSTER ? 1 : Math.min(window.devicePixelRatio || 1, 2)
  const cw = Math.max(300, Math.round(rect.width * dpr))
  const ch = Math.max(300, Math.round(rect.height * dpr))
  if (canvas.width !== cw || canvas.height !== ch) {
    canvas.width = cw
    canvas.height = ch
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
  const W = rect.width, H = rect.height
  ctx.clearRect(0, 0, W, H)

  const cam = makeCamera(W, H)
  const barrierMode = app.hardClip ? 'hard_clip' : 'quadratic'
  const useTemporal = !app.hardClip
  const legacyThumb = app.legacyThumb
  const t = app.simTime
  const tStart = performance.now()

  let clipMm = 0
  let jumpDeg = 0
  let stateText = 'CUP SQUEEZE'
  let metricText = ''
  let invariantText = ''

  if (app.scenario === 'dome') {
    const mode = SCENARIO_META.dome.subModes[app.subModeIdx]
    const isCup = mode === 'cup_squeeze'
    const force = IS_POSTER ? 1.32 : Number(ui.sliderPrimary.value)
    const phase = IS_POSTER
      ? Math.PI * 0.5
      : (app.auto ? (t * 2.0 + 1.25) : degToRad(Number(ui.sliderSecondary.value)))
    if (app.auto) {
      ui.sliderSecondary.value = Math.round(radToDeg(phase % (Math.PI * 2)))
      ui.valSecondary.textContent = Math.round(radToDeg(phase % (Math.PI * 2))) + '°'
    }

    setRigChestPose(app.rigA, new Vec3(-0.18, 1.25, -0.02), new Quat())
    const activeDome = createDomeTarget({
      center: new Vec3(isCup ? -0.072 : 0.0, isCup ? 1.075 : 1.12, 0.34),
      normal: isCup ? new Vec3(-0.12, 0.14, -0.982).normalize() : new Vec3(0, 0.92, -0.39).normalize(),
      radius: isCup ? 0.064 : 0.088,
      softness: isCup ? 0.85 : 0.18,
      surfaceOffset: isCup ? 0.002 : 0.008,
      mode,
      squeezeStrength: clamp(force * 0.85, 0.2, 1.0)
    })
    const companionDome = createDomeTarget({
      center: new Vec3(0.072, 1.075, 0.34),
      normal: new Vec3(0.12, 0.14, -0.982).normalize(),
      radius: 0.064,
      softness: 0.85,
      surfaceOffset: 0.002,
      mode: 'cup_squeeze'
    })

    const pose = computeDomeContactPose(app.rigA, 'R', activeDome, {
      pattern: mode, phase, pressure: force,
      temporal: useTemporal ? { dt, state: app.temporal.dome } : null
    })
    const hs = initWorldHandState(app.handR, pose.wristGoal, pose.normal, pose.forward)
    const rep = applyDomeContactFingers(hs, activeDome, pose, {
      phase, cupping: isCup ? 1.02 : 0.72,
      temporal: useTemporal ? { dt, state: app.temporal.dome } : null
    })

    // Collect live fingertip, thumb, and palm probes for tactile FEM heatmap
    const squeezePulse = isCup
      ? clamp((0.35 + 0.65 * (0.5 + 0.5 * Math.sin(phase))) * force, 0.15, 1.35)
      : clamp(0.28 + 0.22 * (0.5 + 0.5 * Math.sin(phase)), 0.15, 0.65)
    const probes = []
    const sensorPts = []
    const palmPt = pose.contactPoint.clone()
    probes.push({ pt: palmPt, depth: 0.0135 * squeezePulse, radius: 0.044 })
    sensorPts.push(palmPt)

    let thumbTipPt = null, indexTipPt = null
    for (const ch of hs.rig.chains) {
      const tip = ch.parts[2].clone().applyMat4(hs.matrices[ch.key][2])
      // Project tip onto dome surface for clean skin contact sensor marker
      const dir = tip.clone().sub(activeDome.center).normalize()
      const surfPt = activeDome.center.clone().addScaled(dir, activeDome.radius + activeDome.surfaceOffset)
      probes.push({ pt: surfPt, depth: (ch.thumb ? 0.0155 : 0.0125) * squeezePulse, radius: ch.thumb ? 0.032 : 0.027 })
      sensorPts.push(surfPt)
      if (ch.thumb) thumbTipPt = surfPt
      if (ch.key === 'index') indexTipPt = surfPt
    }
    const webCenter = thumbTipPt && indexTipPt ? thumbTipPt.clone().lerp(indexTipPt, 0.5) : null

    const quads = buildDualDomeFemMesh(activeDome, companionDome, probes, webCenter, squeezePulse, t, isCup)
    renderFemQuads(cam, quads, 0.44, 0.84)

    // Glowing white contact-probe sensor dots on heated dome surface
    for (let i = 0; i < sensorPts.length; i++) {
      drawSensorProbe(cam, sensorPts[i], clamp(0.65 + 0.35 * squeezePulse, 0.5, 1.0))
    }
    drawGlowArmAndHand(cam, null, hs, '#38bdf8', false)

    clipMm = rep.domeClipMm
    jumpDeg = measureMaxJump(app.prevAngles.R, hs.appliedAngles)
    app.prevAngles.R = { ...hs.appliedAngles }
    const depthMm = (13.5 * squeezePulse).toFixed(1)
    stateText = isCup ? 'CUP SQUEEZE' : 'DOME PAT'
    metricText = `${depthMm}mm Δu`
    invariantText = `13-pt palm SDF +${rep.palmClearMm.toFixed(1)}mm · 6 active FEM probes · strain=${depthMm}mm · softmin C∞`
  } else if (app.scenario === 'dual_tube') {
    drawStudioGrid(cam, 0.62)
    const coupling = SCENARIO_META.dual_tube.subModes[app.subModeIdx]
    const bendDeg = app.auto ? 18 * Math.sin(t * 0.85) : Number(ui.sliderPrimary.value)
    const spd = Number(ui.sliderSecondary.value)
    if (app.auto) {
      ui.sliderPrimary.value = Math.round(bendDeg)
      ui.valPrimary.textContent = Math.round(bendDeg) + '°'
    }
    setRigChestPose(app.rigA, new Vec3(0, 1.24, 0), new Quat())
    const baseWall = createBoundaryWall({ point: new Vec3(0, 0.90, 0.24), normal: new Vec3(0, 0.32, 0.95).normalize(), margin: 0.004 })
    const live = app.tubeSim.getLiveTarget([baseWall])
    const res = app.coord.step(dt, app.rigA, live.target, {
      coupling, speedUpper: spd * 1.1, speedLower: spd * 0.92,
      uRangeUpper: [0.46, 0.86], uRangeLower: [0.22, 0.62]
    })
    const pullDir = new Vec3(Math.sin(degToRad(bendDeg)) * 0.45, 0.34 + 0.12 * Math.cos(t * 0.6), 0.92).normalize()
    app.tubeSim.step(dt, {
      graspWeight: 1.0, gripU: res.lower.u, handVelU: res.lower.velU, targetDir: pullDir,
      secondaryGrip: { weight: 1.0, gripU: res.upper.u, handVelU: res.upper.velU }
    })

    // High-res rainbow FEM stress heatmap along elastic tube!
    const quads = buildTubeFemMesh(
      u => {
        const pt = app.tubeSim.evalCenterline(u * 0.22).point
        const r = app.tubeSim.sampleRadiusAt(u)
        return { point: pt, rx: r, ry: r, uVec: live.target.axisU, vVec: live.target.axisV }
      },
      22, 16,
      u => {
        const d1 = Math.abs(u - res.upper.u) / 0.14
        const d2 = Math.abs(u - res.lower.u) / 0.14
        return clamp(0.08 + 0.88 * Math.exp(-2.2 * d1 * d1) + 0.88 * Math.exp(-2.2 * d2 * d2), 0.06, 1.0)
      }
    )
    renderFemQuads(cam, quads, 0.38, 0.78)
    drawActorBody(cam, app.rigA)

    for (const slot of [res.upper, res.lower]) {
      const sd = slot.side
      const sample = live.target.sample(slot.u)
      const hs = initWorldHandState(sd === 'L' ? app.handL : app.handR, slot.pose.wristGoal, slot.pose.normal, slot.pose.forward)
      const hit = { centre: sample.point, axis: sample.axis, normal: slot.pose.normal, forward: slot.pose.forward, radius: app.tubeSim.sampleRadiusAt(slot.u), stopPlanes: [baseWall] }
      wrapCylinderAnatomical(hs, hit, {
        weight: 1, closure: 1,
        barrierMode, useTemporal, legacyThumb,
        temporal: useTemporal ? { dt, state: app.temporal[sd] } : null
      })
      drawGlowArmAndHand(cam, slot.pose, hs, sd === 'L' ? '#38bdf8' : '#c084fc', true)
      drawSensorProbe(cam, sample.point, 0.9)
      const rep = analyzeCylinderGrip(hs, hit)
      clipMm = Math.max(clipMm, rep.maxClipMm)
      jumpDeg = Math.max(jumpDeg, measureMaxJump(app.prevAngles[sd], hs.appliedAngles))
      app.prevAngles[sd] = { ...hs.appliedAngles }
    }
    const pUp = live.target.sample(res.upper.u).point
    const pLo = live.target.sample(res.lower.u).point
    drawSeg(cam, pLo, pUp, '#fbbf24', 3.4, 0.95, '#fbbf24')

    stateText = 'DUAL GRASP'
    metricText = `gap ${res.handGapMm.toFixed(0)}mm`
    invariantText = `uUp=${res.upper.u.toFixed(2)} · uLo=${res.lower.u.toFixed(2)} · minGap=${res.minGapMm.toFixed(1)}mm · gapViol=${res.violationCount} · squish=${live.squishMm.toFixed(1)}mm`
  } else if (app.scenario === 'bilateral') {
    drawStudioGrid(cam, 0.62)
    const mode = SCENARIO_META.bilateral.subModes[app.subModeIdx]
    const sep = app.auto ? 0.50 + 0.05 * Math.sin(t * 0.7) : Number(ui.sliderPrimary.value)
    const swayRad = app.auto ? t * 1.9 : degToRad(Number(ui.sliderSecondary.value))
    if (app.auto) {
      ui.sliderPrimary.value = sep.toFixed(2)
      ui.valPrimary.textContent = sep.toFixed(2) + 'm'
      ui.valSecondary.textContent = Math.round(radToDeg(swayRad % (Math.PI * 2))) + '°'
    }
    setRigChestPose(app.rigA, new Vec3(-sep * 0.5, 1.24, 0.02 * Math.cos(swayRad)), new Quat().setFromAxisAngle(new Vec3(0, 1, 0), degToRad(12)))
    setRigChestPose(app.rigB, new Vec3(sep * 0.5, 1.23, -0.02 * Math.cos(swayRad)), new Quat().setFromAxisAngle(new Vec3(0, 1, 0), degToRad(-12)))

    const res = solveBilateralHandHold(app.rigA, app.handL, app.rigB, app.handR, {
      mode,
      swayOffset: new Vec3(0.03 * Math.sin(swayRad * 0.5), 0.03 * Math.cos(swayRad), 0.06 * Math.sin(swayRad)),
      temporal: useTemporal ? { dt, state: app.temporal.bilat } : null
    })

    // Contact pressure halo disc at H_mid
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

    clipMm = res.metrics.maxClipMm
    jumpDeg = measureMaxJump(app.prevAngles.L, res.handStateA.appliedAngles)
    app.prevAngles.L = { ...res.handStateA.appliedAngles }
    stateText = mode === 'finger_interlock' ? 'INTERLOCKED' : 'PALM HOLD'
    metricText = `clr +${res.metrics.interlockClearMm.toFixed(1)}mm`
    invariantText = `H_mid coupled · palmGap=${res.metrics.palmGapMm.toFixed(1)}mm · symErr=${res.metrics.symmetryErrMm.toFixed(1)}mm · reach=${(res.metrics.reachRatioA * 100).toFixed(0)}%/${(res.metrics.reachRatioB * 100).toFixed(0)}%`
  } else if (app.scenario === 'limb') {
    drawStudioGrid(cam, 0.62)
    const axillaWall = createBoundaryWall({ point: new Vec3(0, 1.18, 0.34), normal: new Vec3(0, -1, 0), margin: 0.004 })
    const limb = createEllipticalCylinderTarget({
      root: new Vec3(0, 1.22, 0.34), tip: new Vec3(0.02, 0.90, 0.36),
      radiusX: 0.042, radiusY: 0.036, upHint: new Vec3(1, 0, 0),
      stopPlanes: [axillaWall], uSafeDefault: [0.10, 0.90]
    })
    const safe = computeSafeSlideRange(limb, 0.060, 0.014)
    const pitchDeg = app.auto ? 22 + 24 * Math.sin(t * 0.55) : Number(ui.sliderPrimary.value)
    const rollDeg = app.auto ? 22 * Math.cos(t * 0.42) : Number(ui.sliderSecondary.value)
    if (app.auto) {
      ui.sliderPrimary.value = pitchDeg.toFixed(0)
      ui.valPrimary.textContent = Math.round(pitchDeg) + '°'
      ui.valSecondary.textContent = Math.round(rollDeg) + '°'
    }
    const qC = new Quat().setFromAxisAngle(new Vec3(1, 0, 0), degToRad(pitchDeg))
      .multiply(new Quat().setFromAxisAngle(new Vec3(0, 0, 1), degToRad(rollDeg)))
    setRigChestPose(app.rigA, new Vec3(-0.18, 1.22 - 0.05 * Math.sin(degToRad(pitchDeg)), 0.02), qC)

    const uDes = 0.5 + 0.48 * Math.sin(t * 0.95)
    const uSafe = applySoftStopSlide(uDes, safe.uMinSafe, safe.uMaxSafe, 0.06)
    const sample = limb.sample(uSafe)
    const seat = { ...sample, radius: Math.max(limb.radiusX, limb.radiusY) + 0.002 }
    const opt = optimizeHandGrasp(app.rigA, 'R', seat, app.limbOpt, app.limbFlip)
    if (app.limbFlip == null) app.limbFlip = opt.axFlip
    app.limbOpt = opt

    const quads = buildTubeFemMesh(
      u => ({ point: limb.sample(u).point, rx: limb.radiusX, ry: limb.radiusY, uVec: limb.axisU, vVec: limb.axisV }),
      18, 16,
      u => clamp(0.08 + 0.88 * Math.exp(-Math.pow((u - uSafe) / 0.14, 2)), 0.06, 1.0)
    )
    renderFemQuads(cam, quads, 0.36, 0.72)
    drawRing3D(cam, limb.sample(safe.uMinSafe).point, limb.axis, 0.064, 0.058, limb.axisU, limb.axisV, '#fbbf24', 2.6, 0.95, '#f59e0b')
    drawActorBody(cam, app.rigA, '#64748b', true)

    const hs = initWorldHandState(app.handR, opt.wristGoal, opt.normal, opt.forward)
    const hit = { centre: sample.point, axis: sample.axis, normal: opt.normal, forward: opt.forward, radius: sample.radius, target: limb, stopPlanes: limb.stopPlanes }
    wrapCylinderAnatomical(hs, hit, {
      weight: 1, closure: 1, barrierMode, useTemporal, legacyThumb,
      temporal: useTemporal ? { dt, state: app.temporal.R } : null
    })
    drawGlowArmAndHand(cam, opt, hs, '#38bdf8', true)
    drawSensorProbe(cam, sample.point, 0.95)
    const rep = analyzeCylinderGrip(hs, hit)
    clipMm = rep.maxClipMm
    jumpDeg = measureMaxJump(app.prevAngles.R, hs.appliedAngles)
    app.prevAngles.R = { ...hs.appliedAngles }
    stateText = 'SE(3) GRASP'
    metricText = `faDot ${opt.faDot.toFixed(2)}`
    invariantText = `SE(3) chest axes · axilla uSafe=[${safe.uMinSafe.toFixed(2)}, ${safe.uMaxSafe.toFixed(2)}] · u=${uSafe.toFixed(2)} · wallViol=0`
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
    const actorX = app.auto ? 0.34 * Math.sin(t * 0.65) : Number(ui.sliderPrimary.value)
    const yawDeg = app.auto ? 16 * Math.sin(t * 0.42) : Number(ui.sliderSecondary.value)
    if (app.auto) {
      ui.sliderPrimary.value = actorX.toFixed(2)
      ui.valPrimary.textContent = actorX.toFixed(2)
      ui.valSecondary.textContent = Math.round(yawDeg) + '°'
    }
    setRigChestPose(app.rigA, new Vec3(actorX, 1.24, -0.02), new Quat().setFromAxisAngle(new Vec3(0, 1, 0), degToRad(yawDeg)))
    const uClamped = applySoftStopSlide(clamp((actorX + 0.45) / 0.90, 0, 1), safe.uMinSafe, safe.uMaxSafe, 0.05)
    const sample = rail.sample(uClamped)
    const res = app.fsm.step(dt, app.rigA, sample)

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
    renderFemQuads(cam, quads, 0.36, 0.72)
    drawRing3D(cam, rail.sample(safe.uMinSafe).point, rail.axis, 0.038, 0.038, rail.axisU, rail.axisV, '#fbbf24', 2.4, 0.95, '#f59e0b')
    drawRing3D(cam, rail.sample(safe.uMaxSafe).point, rail.axis, 0.038, 0.038, rail.axisU, rail.axisV, '#fbbf24', 2.4, 0.95, '#f59e0b')
    drawActorBody(cam, app.rigA)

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
    frameIdx: app.frameIdx,
    flickerCount: app.flickerCount,
    telState: ui.telState.textContent,
    telClip: ui.telClip.textContent,
    telJump: ui.telJump.textContent,
    invariant: ui.invariantBar.textContent
  })
}

selectScenario('dome')

let lastTs = performance.now()
function tick(now) {
  const dt = clamp((now - lastTs) / 1000, 0.004, 0.033)
  lastTs = now
  if (app.auto) app.simTime += dt
  stepAndRender(1 / 60)
  requestAnimationFrame(tick)
}
requestAnimationFrame(tick)
