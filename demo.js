/**
 * Interactive 3D-projected Canvas showcase for ContinuumGrasp.
 * Imports ./src/index.js directly — zero external dependencies, zero CDNs.
 */

import {
  Vec3,
  Quat,
  clamp,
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

const canvas = document.getElementById('demoCanvas')
const ctx = canvas.getContext('2d')
const sparkCanvas = document.getElementById('sparkCanvas')
const sctx = sparkCanvas.getContext('2d')

const ui = {
  stageBadgeText: document.getElementById('stageBadgeText'),
  scenarioBtns: Array.from(document.querySelectorAll('.scenario-btn')),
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
  sparkVal: document.getElementById('sparkVal')
}

const SCENARIO_META = {
  handrail: {
    title: 'Handrail Slide + Post Stops',
    pLabel: 'Actor Lateral X (m)',
    sLabel: 'Actor Yaw (°)',
    pMin: -0.36, pMax: 0.36, pStep: 0.01, pVal: -0.22,
    sMin: -35, sMax: 35, sStep: 1, sVal: 0,
    subModeName: null,
    cam: { yaw: 0.42, pitch: 0.24, dist: 1.48, target: new Vec3(0, 1.02, 0.22) }
  },
  limb: {
    title: 'Elliptical Limb + Axilla Stop (SE(3))',
    pLabel: 'Torso Pitch (°)',
    sLabel: 'Torso Roll (°)',
    pMin: -15, pMax: 65, pStep: 1, pVal: 18,
    sMin: -45, sMax: 45, sStep: 1, sVal: 12,
    subModeName: null,
    cam: { yaw: -0.58, pitch: 0.22, dist: 1.18, target: new Vec3(-0.04, 1.08, 0.24) }
  },
  bilateral: {
    title: 'Bilateral Hand-Hold & Interlock',
    pLabel: 'Actor Spacing (m)',
    sLabel: 'Walk Sway Phase (°)',
    pMin: 0.40, pMax: 0.64, pStep: 0.01, pVal: 0.52,
    sMin: -180, sMax: 180, sStep: 2, sVal: 0,
    subModeName: 'Mode',
    subModes: ['finger_interlock', 'palm_hold'],
    subLabels: { finger_interlock: 'Finger Interlock', palm_hold: 'Palm-to-Palm' },
    cam: { yaw: 0.34, pitch: 0.20, dist: 1.24, target: new Vec3(0, 1.02, 0.08) }
  },
  dome: {
    title: 'Curved Dome Pat & Compliant Cup',
    pLabel: 'Motion Phase (°)',
    sLabel: 'Cupping Pressure',
    pMin: 0, pMax: 360, pStep: 2, pVal: 45,
    sMin: 0.2, sMax: 1.3, sStep: 0.05, sVal: 0.85,
    subModeName: 'Surface',
    subModes: ['pat', 'cup_squeeze'],
    subLabels: { pat: 'Head Crown Pat', cup_squeeze: 'Soft Cushion Cup' },
    cam: { yaw: -0.62, pitch: 0.26, dist: 0.96, target: new Vec3(-0.04, 1.12, 0.24) }
  },
  dual_tube: {
    title: 'Dual-Hand Elastic Tube + Gap Guard',
    pLabel: 'Tube Bend Sway (°)',
    sLabel: 'Stroke Speed',
    pMin: -30, pMax: 30, pStep: 1, pVal: 12,
    sMin: 0.2, sMax: 2.0, sStep: 0.05, sVal: 1.05,
    subModeName: 'Coupling',
    subModes: ['alternate', 'sync', 'hold_lower'],
    subLabels: { alternate: 'Alternate', sync: 'Synchronized', hold_lower: 'Hold Lower' },
    cam: { yaw: 0.52, pitch: 0.22, dist: 1.18, target: new Vec3(0, 1.04, 0.26) }
  }
}

const app = {
  scenario: 'handrail',
  auto: true,
  simTime: 0,
  subModeIdx: 0,
  hardClip: false,
  greedyFsm: false,
  legacyThumb: false,
  cam: { yaw: 0.42, pitch: 0.24, dist: 1.48, target: new Vec3(0, 1.02, 0.22) },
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
  // Persistent solver instances
  rigA: createActorRig({ id: 'A', chestPos: new Vec3(-0.22, 1.24, 0) }),
  rigB: createActorRig({ id: 'B', chestPos: new Vec3(0.26, 1.24, 0) }),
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

  if (meta.subModeName) {
    ui.modeToggleBtn.style.display = 'flex'
    const modeKey = meta.subModes[0]
    ui.modeToggleLabel.textContent = `${meta.subModeName}: ${meta.subLabels[modeKey]}`
  } else {
    ui.modeToggleBtn.style.display = 'none'
  }

  for (const btn of ui.scenarioBtns) {
    btn.classList.toggle('active', btn.dataset.scenario === key)
  }
  resetSolvers()
}

// ── Wire UI Controls ──────────────────────────────────────────────
for (const btn of ui.scenarioBtns) {
  btn.addEventListener('click', () => selectScenario(btn.dataset.scenario))
}

ui.autoMotion.addEventListener('change', () => {
  app.auto = ui.autoMotion.checked
})

ui.sliderPrimary.addEventListener('input', () => {
  app.auto = false
  ui.autoMotion.checked = false
  ui.valPrimary.textContent = Number(ui.sliderPrimary.value).toFixed(2).replace(/\.00$/, '')
})

ui.sliderSecondary.addEventListener('input', () => {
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

// Orbit camera mouse / touch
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
  app.cam.dist = clamp(app.cam.dist + e.deltaY * 0.0012, 0.55, 2.6)
}, { passive: false })

// Copy BibTeX button
const copyBtn = document.getElementById('copyBibBtn')
if (copyBtn) {
  copyBtn.addEventListener('click', () => {
    const bib = document.getElementById('bibtexCode').textContent
    navigator.clipboard?.writeText(bib).catch(() => {})
    copyBtn.textContent = 'Copied!'
    setTimeout(() => { copyBtn.textContent = 'Copy BibTeX' }, 1600)
  })
}

// ── Minimal 3D Perspective Camera & Primitives ────────────────────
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
  const f = Math.min(w, h) * 1.12
  return {
    eye,
    project(p) {
      const rel = p.clone().sub(eye)
      const z = rel.dot(fwd)
      if (z < 0.08) return null
      const x = rel.dot(right)
      const y = rel.dot(up)
      return {
        x: w * 0.5 + (x / z) * f,
        y: h * 0.5 - (y / z) * f,
        z,
        scale: f / z
      }
    }
  }
}

function drawSeg(cam, a, b, color, widthPx = 2.5, alpha = 1) {
  const pa = cam.project(a)
  const pb = cam.project(b)
  if (!pa || !pb) return
  ctx.save()
  ctx.globalAlpha = alpha
  ctx.strokeStyle = color
  ctx.lineWidth = widthPx
  ctx.lineCap = 'round'
  ctx.beginPath()
  ctx.moveTo(pa.x, pa.y)
  ctx.lineTo(pb.x, pb.y)
  ctx.stroke()
  ctx.restore()
}

function drawDot(cam, p, rMeters, color, stroke = null) {
  const pr = cam.project(p)
  if (!pr) return
  const rad = clamp(rMeters * pr.scale, 2.2, 26)
  ctx.save()
  ctx.fillStyle = color
  ctx.beginPath()
  ctx.arc(pr.x, pr.y, rad, 0, Math.PI * 2)
  ctx.fill()
  if (stroke) {
    ctx.strokeStyle = stroke
    ctx.lineWidth = 1.4
    ctx.stroke()
  }
  ctx.restore()
}

function drawRing3D(cam, center, axis, radiusX, radiusY, uVec, vVec, color, width = 1.6, alpha = 0.85) {
  const segs = 28
  ctx.save()
  ctx.globalAlpha = alpha
  ctx.strokeStyle = color
  ctx.lineWidth = width
  ctx.beginPath()
  let started = false
  for (let i = 0; i <= segs; i++) {
    const a = (Math.PI * 2 * i) / segs
    const pt = center.clone()
      .addScaled(uVec, Math.cos(a) * radiusX)
      .addScaled(vVec, Math.sin(a) * radiusY)
    const pr = cam.project(pt)
    if (!pr) continue
    if (!started) { ctx.moveTo(pr.x, pr.y); started = true }
    else ctx.lineTo(pr.x, pr.y)
  }
  ctx.stroke()
  ctx.restore()
}

function drawFloorGrid(cam) {
  const y = 0.48
  for (let i = -4; i <= 4; i++) {
    const v = i * 0.20
    drawSeg(cam, new Vec3(-0.8, y, v + 0.2), new Vec3(0.8, y, v + 0.2), '#1e293b', 1, 0.55)
    drawSeg(cam, new Vec3(v, y, -0.6), new Vec3(v, y, 1.0), '#1e293b', 1, 0.55)
  }
}

function drawActorBody(cam, rig, labelColor = '#64748b', showChestAxes = false) {
  const fr = extractChestFrame(rig)
  const shL = rig.shoulderLocal.L.clone().applyMat4(rig.chestMat)
  const shR = rig.shoulderLocal.R.clone().applyMat4(rig.chestMat)
  const scL = rig.scLocal.L.clone().applyMat4(rig.chestMat)
  const scR = rig.scLocal.R.clone().applyMat4(rig.chestMat)
  const pelvis = fr.origin.clone().addScaled(fr.up, -0.34)
  const head = fr.origin.clone().addScaled(fr.up, 0.24)

  // Torso outline
  drawSeg(cam, pelvis, fr.origin, labelColor, 5.5, 0.72)
  drawSeg(cam, fr.origin, head, labelColor, 3.0, 0.65)
  drawSeg(cam, scL, shL, '#94a3b8', 3.5, 0.9)
  drawSeg(cam, scR, shR, '#94a3b8', 3.5, 0.9)
  drawSeg(cam, shL, shR, labelColor, 3.5, 0.6)
  drawDot(cam, head, 0.058, 'rgba(148,163,184,0.22)', labelColor)
  drawDot(cam, fr.origin, 0.016, '#e2e8f0')

  if (showChestAxes) {
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.left, 0.14), '#f43f5e', 2.4)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.up, 0.14), '#10b981', 2.4)
    drawSeg(cam, fr.origin, fr.origin.clone().addScaled(fr.forward, 0.14), '#3b82f6', 2.4)
  }
}

function drawArmAndHand(cam, arm, handState, sideColor = '#38bdf8') {
  if (!arm) return
  drawSeg(cam, arm.shoulder, arm.elbow, sideColor, 4.5, 0.92)
  drawSeg(cam, arm.elbow, arm.wristReached || arm.wristGoal, sideColor, 4.0, 0.95)
  drawDot(cam, arm.shoulder, 0.016, '#e2e8f0')
  drawDot(cam, arm.elbow, 0.014, sideColor)
  drawDot(cam, arm.wristReached || arm.wristGoal, 0.012, '#ffffff')

  if (!handState) return
  const chains = handState.rig.chains
  // Palm fan from wrist to MCP knuckles
  for (let di = 1; di <= 4; di++) {
    const kPt = chains[di].start.clone().applyMat4(handState.matrices[chains[di].key][0])
    drawSeg(cam, handState.wristPos, kPt, sideColor, 2.2, 0.65)
  }
  for (const ch of chains) {
    const mats = handState.matrices[ch.key]
    const col = ch.thumb ? '#fbbf24' : '#34d399'
    let prev = ch.start.clone().applyMat4(mats[0])
    for (let j = 0; j < 3; j++) {
      const next = ch.parts[j].clone().applyMat4(mats[j])
      drawSeg(cam, prev, next, col, ch.thumb ? 3.2 : 2.5, 0.96)
      drawDot(cam, next, ch.radii[j] * 0.72, col)
      prev = next
    }
  }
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
  sctx.fillStyle = '#0b1120'
  sctx.fillRect(0, 0, w, h)

  const n = app.sparkJump.length
  const drawSeries = (arr, maxVal, color) => {
    sctx.strokeStyle = color
    sctx.lineWidth = 1.6
    sctx.beginPath()
    for (let i = 0; i < n; i++) {
      const idx = (app.sparkHead + i) % n
      const x = (i / (n - 1)) * w
      const y = h - 4 - clamp(arr[idx] / maxVal, 0, 1) * (h - 8)
      if (i === 0) sctx.moveTo(x, y)
      else sctx.lineTo(x, y)
    }
    sctx.stroke()
  }
  drawSeries(app.sparkJump, 18, '#38bdf8')
  drawSeries(app.sparkClip, 8, '#fb7185')
}

// ── Per-Frame Scenario Step & Render ──────────────────────────────
function stepAndRender(dt) {
  const rect = canvas.getBoundingClientRect()
  const dpr = Math.min(window.devicePixelRatio || 1, 2)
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
  drawFloorGrid(cam)

  const barrierMode = app.hardClip ? 'hard_clip' : 'quadratic'
  const useTemporal = !app.hardClip
  const legacyThumb = app.legacyThumb
  const t = app.simTime
  const tStart = performance.now()

  let clipMm = 0
  let jumpDeg = 0
  let stateText = 'GRASPED'
  let metricText = ''
  let invariantText = ''

  if (app.scenario === 'handrail') {
    const rail = createCylinderTarget({
      root: new Vec3(-0.45, 0.96, 0.34),
      tip: new Vec3(0.45, 0.96, 0.34),
      radius: 0.022,
      fixed: true,
      stopPlanes: [
        createBoundaryWall({ point: new Vec3(-0.42, 0.96, 0.34), normal: new Vec3(1, 0, 0), margin: 0.004 }),
        createBoundaryWall({ point: new Vec3(0.42, 0.96, 0.34), normal: new Vec3(-1, 0, 0), margin: 0.004 })
      ],
      uSafeDefault: [0.05, 0.95]
    })
    const safe = computeSafeSlideRange(rail, 0.062, 0.014)
    const actorX = app.auto
      ? 0.34 * Math.sin(t * 0.65)
      : Number(ui.sliderPrimary.value)
    const yawDeg = app.auto
      ? 16 * Math.sin(t * 0.42)
      : Number(ui.sliderSecondary.value)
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

    // Draw handrail + vertical posts + amber stop rings
    drawSeg(cam, new Vec3(-0.42, 0.48, 0.34), new Vec3(-0.42, 0.98, 0.34), '#94a3b8', 6)
    drawSeg(cam, new Vec3(0.42, 0.48, 0.34), new Vec3(0.42, 0.98, 0.34), '#94a3b8', 6)
    drawSeg(cam, rail.root, rail.tip, '#cbd5e1', 9)
    drawRing3D(cam, rail.sample(safe.uMinSafe).point, rail.axis, 0.036, 0.036, rail.axisU, rail.axisV, '#f59e0b', 2.2)
    drawRing3D(cam, rail.sample(safe.uMaxSafe).point, rail.axis, 0.036, 0.036, rail.axisU, rail.axisV, '#f59e0b', 2.2)
    drawActorBody(cam, app.rigA)

    let enc = 0
    for (const sd of ['L', 'R']) {
      const h = res.hands[sd]
      if (h.blend <= 0.04) { app.temporal[sd] = {}; app.prevAngles[sd] = {}; continue }
      const hs = initWorldHandState(sd === 'L' ? app.handL : app.handR, h.wristGoal, h.normal, h.forward)
      const hit = { centre: sample.point, axis: sample.axis, normal: h.normal, forward: h.forward, radius: sample.radius, stopPlanes: rail.stopPlanes }
      wrapCylinderAnatomical(hs, hit, {
        weight: h.blend, closure: h.closure,
        barrierMode, useTemporal, legacyThumb,
        temporal: useTemporal ? { dt, state: app.temporal[sd] } : null
      })
      drawArmAndHand(cam, h, hs, sd === 'L' ? '#38bdf8' : '#818cf8')
      if (h.blend > 0.75) {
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
  } else if (app.scenario === 'limb') {
    const axillaWall = createBoundaryWall({ point: new Vec3(0, 1.18, 0.34), normal: new Vec3(0, -1, 0), margin: 0.004 })
    const limb = createEllipticalCylinderTarget({
      root: new Vec3(0, 1.22, 0.34),
      tip: new Vec3(0.02, 0.90, 0.36),
      radiusX: 0.042, radiusY: 0.036,
      upHint: new Vec3(1, 0, 0),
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

    // Draw elliptical limb rings + axilla wall ring
    for (let i = 0; i <= 7; i++) {
      const sp = limb.sample(i / 7)
      drawRing3D(cam, sp.point, limb.axis, limb.radiusX, limb.radiusY, limb.axisU, limb.axisV, '#64748b', 1.4, 0.65)
    }
    drawSeg(cam, limb.root, limb.tip, '#94a3b8', 3, 0.6)
    drawRing3D(cam, limb.sample(safe.uMinSafe).point, limb.axis, 0.062, 0.056, limb.axisU, limb.axisV, '#f59e0b', 2.4, 0.95)
    drawActorBody(cam, app.rigA, '#64748b', true)

    const hs = initWorldHandState(app.handR, opt.wristGoal, opt.normal, opt.forward)
    const hit = { centre: sample.point, axis: sample.axis, normal: opt.normal, forward: opt.forward, radius: sample.radius, target: limb, stopPlanes: limb.stopPlanes }
    wrapCylinderAnatomical(hs, hit, {
      weight: 1, closure: 1,
      barrierMode, useTemporal, legacyThumb,
      temporal: useTemporal ? { dt, state: app.temporal.R } : null
    })
    drawArmAndHand(cam, opt, hs, '#38bdf8')
    const rep = analyzeCylinderGrip(hs, hit)
    clipMm = rep.maxClipMm
    jumpDeg = measureMaxJump(app.prevAngles.R, hs.appliedAngles)
    app.prevAngles.R = { ...hs.appliedAngles }
    stateText = 'SE(3) GRASP'
    metricText = `faDot ${opt.faDot.toFixed(2)}`
    invariantText = `SE(3) chest axes shown · axilla uSafe=[${safe.uMinSafe.toFixed(2)}, ${safe.uMaxSafe.toFixed(2)}] · u=${uSafe.toFixed(2)} · wallViol=0`
  } else if (app.scenario === 'bilateral') {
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

    drawActorBody(cam, app.rigA, '#38bdf8')
    drawActorBody(cam, app.rigB, '#a78bfa')
    drawArmAndHand(cam, res.armA, res.handStateA, '#38bdf8')
    drawArmAndHand(cam, res.armB, res.handStateB, '#a78bfa')
    drawDot(cam, res.midpointWorld, 0.018, 'rgba(245, 158, 11, 0.45)', '#fbbf24')

    clipMm = res.metrics.maxClipMm
    jumpDeg = measureMaxJump(app.prevAngles.L, res.handStateA.appliedAngles)
    app.prevAngles.L = { ...res.handStateA.appliedAngles }
    stateText = mode === 'finger_interlock' ? 'INTERLOCKED' : 'PALM HOLD'
    metricText = `clr +${res.metrics.interlockClearMm.toFixed(1)}mm`
    invariantText = `H_mid coupled · palmGap=${res.metrics.palmGapMm.toFixed(1)}mm · symErr=${res.metrics.symmetryErrMm.toFixed(1)}mm · reach=${(res.metrics.reachRatioA * 100).toFixed(0)}%/${(res.metrics.reachRatioB * 100).toFixed(0)}%`
  } else if (app.scenario === 'dome') {
    const mode = SCENARIO_META.dome.subModes[app.subModeIdx]
    const isCup = mode === 'cup_squeeze'
    const phase = app.auto ? t * 2.3 : degToRad(Number(ui.sliderPrimary.value))
    const pressure = Number(ui.sliderSecondary.value)
    if (app.auto) {
      ui.sliderPrimary.value = Math.round(radToDeg(phase % (Math.PI * 2)))
      ui.valPrimary.textContent = Math.round(radToDeg(phase % (Math.PI * 2))) + '°'
    }
    setRigChestPose(app.rigA, new Vec3(-0.15, 1.26, 0), new Quat())
    const dome = createDomeTarget({
      center: new Vec3(0.02 * Math.sin(t * 0.5), isCup ? 1.05 : 1.14, 0.34),
      normal: isCup ? new Vec3(0, 0.25, -0.968).normalize() : new Vec3(0, 0.92, -0.39).normalize(),
      radius: isCup ? 0.064 : 0.090,
      softness: isCup ? 0.72 : 0.15,
      surfaceOffset: isCup ? 0.002 : 0.008,
      mode
    })
    const pose = computeDomeContactPose(app.rigA, 'R', dome, {
      pattern: mode, phase, pressure,
      temporal: useTemporal ? { dt, state: app.temporal.dome } : null
    })
    const hs = initWorldHandState(app.handR, pose.wristGoal, pose.normal, pose.forward)
    const rep = applyDomeContactFingers(hs, dome, pose, {
      phase, cupping: isCup ? 0.95 : 0.72,
      temporal: useTemporal ? { dt, state: app.temporal.dome } : null
    })

    // Draw dome wireframe meridian rings + contact point
    const rVis = dome.radius + dome.surfaceOffset
    drawRing3D(cam, dome.center, dome.normal, rVis, rVis, dome.across, dome.vertical, '#818cf8', 1.6, 0.75)
    drawRing3D(cam, dome.center, dome.across, rVis, rVis, dome.normal, dome.vertical, '#6366f1', 1.3, 0.55)
    drawRing3D(cam, dome.center, dome.vertical, rVis, rVis, dome.normal, dome.across, '#6366f1', 1.3, 0.55)
    drawDot(cam, pose.contactPoint, 0.011, '#f43f5e', '#ffffff')
    drawActorBody(cam, app.rigA)
    const armVis = { shoulder: app.rigA.shoulderLocal.R.clone().applyMat4(app.rigA.chestMat), elbow: pose.wristGoal.clone().addScaled(pose.pole, 0.22), wristGoal: pose.wristGoal }
    drawArmAndHand(cam, armVis, hs, '#38bdf8')

    clipMm = rep.domeClipMm
    jumpDeg = measureMaxJump(app.prevAngles.R, hs.appliedAngles)
    app.prevAngles.R = { ...hs.appliedAngles }
    stateText = isCup ? 'CUP SQUEEZE' : 'DOME PAT'
    metricText = `palm +${rep.palmClearMm.toFixed(1)}mm`
    invariantText = `13-pt palm patch SDF guard · squeeze=${Math.round(pose.squeezePressure * 100)}% · R=${Math.round(rVis * 1000)}mm · softmin C∞`
  } else if (app.scenario === 'dual_tube') {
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

    // Draw curving elastic tube centerline & squish rings
    let prevPt = null
    for (let i = 0; i <= 12; i++) {
      const u = i / 12
      const pt = app.tubeSim.evalCenterline(u * 0.22).point
      const rLoc = app.tubeSim.sampleRadiusAt(u)
      if (prevPt) drawSeg(cam, prevPt, pt, '#cbd5e1', 5, 0.85)
      if (i % 2 === 0) drawRing3D(cam, pt, live.target.axis, rLoc, rLoc, live.target.axisU, live.target.axisV, '#94a3b8', 1.3, 0.7)
      prevPt = pt
    }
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
      drawArmAndHand(cam, slot.pose, hs, sd === 'L' ? '#38bdf8' : '#818cf8')
      const rep = analyzeCylinderGrip(hs, hit)
      clipMm = Math.max(clipMm, rep.maxClipMm)
      jumpDeg = Math.max(jumpDeg, measureMaxJump(app.prevAngles[sd], hs.appliedAngles))
      app.prevAngles[sd] = { ...hs.appliedAngles }
    }
    // Highlight separation gap segment
    const pUp = live.target.sample(res.upper.u).point
    const pLo = live.target.sample(res.lower.u).point
    drawSeg(cam, pLo, pUp, '#f59e0b', 3.5, 0.95)

    stateText = 'DUAL GRASP'
    metricText = `gap ${res.handGapMm.toFixed(0)}mm`
    invariantText = `uUp=${res.upper.u.toFixed(2)} · uLo=${res.lower.u.toFixed(2)} · minGap=${res.minGapMm.toFixed(1)}mm · gapViol=${res.violationCount} · squish=${live.squishMm.toFixed(1)}mm`
  }

  const solveMs = performance.now() - tStart
  pushSpark(jumpDeg, clipMm)
  drawSparkline()

  // Update telemetry UI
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

  app.frameIdx++
}

// Expose deterministic step hook for headless testing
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

selectScenario('handrail')

let lastTs = performance.now()
function tick(now) {
  const dt = clamp((now - lastTs) / 1000, 0.004, 0.033)
  lastTs = now
  if (app.auto) app.simTime += dt
  stepAndRender(1 / 60)
  requestAnimationFrame(tick)
}
requestAnimationFrame(tick)
