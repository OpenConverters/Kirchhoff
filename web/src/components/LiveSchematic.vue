<script setup>
// Live schematic (ABT #2724): KH's own CIAS schematic animated from KH's own ngspice transient.
// Replays the stored period of the component run (component_waveforms' `schematic` block): wires are
// coloured by their node's simulated voltage on one fixed log scale, dots move along each wire segment in
// the direction of its KCL-resolved current. Nothing is invented: a wire without a simulated node is drawn
// dashed grey ("no data"), a segment whose current is not determined carries no dots, and every such gap
// is listed under the drawing.
//
// Props
//   topology   topology id
//   tas        the design drawn (the same TAS the run simulated)
//   waves      the RAW component_waveforms result (every simulated part, body diodes included — KCL needs
//              them all), or null before a run
//
// e2e hooks: the frame carries data-sample (current sample index), data-playing; every wire path gets
// data-volts ("" = no data); every dot group g.live-dots carries data-edge and data-amps; the dots are
// circles whose r grows with |I|.
//
// Around the drawing (part 2): a maximize toggle (fills the browser window; Esc or the button restores)
// and the browser's fullscreen; wheel-zoom / drag-pan of the drawing (double-click fits); side panels
// (summary, sortable parts table with rating margins, energy ledger — LivePanels.vue); a multi-trace scope
// docked under the drawing (LiveScope.vue). Click a wire = probe its node voltage, click a part = probe its
// current (or power / voltage, per the "Part probe" choice); Shift/Alt+click adds instead of replacing.
// Each probe is marked on the drawing in its trace colour.
// Split view: the scope docked under the drawing sits below a draggable divider (pointer or arrow keys,
// double-click resets), a second divider widens the side column, and the scope's own "Enlarge" button gives
// it the whole Live sim area (Esc restores). The first trace added in the pane docks the scope under the
// drawing at 40 % of the height unless the user picked a dock. e2e hooks: [data-testid=live-split-under],
// [data-testid=live-split-side], the root's data-scope-max.
//   analytical   the design's analyticalWaveforms (dashed overlay on a probed winding), or null
//   derating     the design's voltage-derating factor when its spec carries one, else null
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { renderForAudit } from '../ciasSchematic.js'
import { buildLiveModel, voltageColor, sampleAt, V_MIN, V_MAX,
  partsTable, converterSummary, energyLedger, analyticalTrace } from '../liveSchematic.js'
import LiveScope from './LiveScope.vue'
import LivePanels from './LivePanels.vue'

const props = defineProps({
  topology: { type: String, required: true },
  tas: { type: Object, default: null },
  waves: { type: Object, default: null },
  analytical: { type: Object, default: null },
  derating: { type: Number, default: null },
})

const error = ref(null)
const built = computed(() => {
  error.value = null
  if (!props.tas || !props.waves) return null
  try {
    const drawn = renderForAudit(props.topology, props.tas)
    if (!drawn) throw new Error(`no CIAS schematic layout for '${props.topology}'`)
    return { svg: drawn.svg, model: buildLiveModel({ svg: drawn.svg, pins: drawn.pins, tas: props.tas, waves: props.waves }) }
  } catch (e) { error.value = e?.message ?? String(e); return null }
})
const model = computed(() => built.value?.model ?? null)

// ── playback state ──
const s = ref(0)                 // fractional sample index in [0, N)
const playing = ref(true)
const loop = ref(true)
const rateExp = ref(0)           // playback: one period per 4 s × 10^-rateExp
const speedExp = ref(0)          // dot speed multiplier 10^speedExp (0.01× .. 100×)
const palette = ref('log')
const rate = computed(() => 10 ** rateExp.value)
const speed = computed(() => 10 ** speedExp.value)
const fmtX = (x) => (x >= 10 ? x.toFixed(0) : x >= 1 ? x.toFixed(1) : x.toPrecision(2)) + '×'
const sampleIdx = computed(() => Math.floor(s.value) % (model.value?.N ?? 1))
const tNow = computed(() => {
  const m = model.value
  if (!m) return null
  return sampleAt(m.time, s.value)
})
const PERIOD_SECONDS = 4          // one simulated period plays in 4 s at 1×
const DOT_PX_PER_S = 40           // a dot at the reference current moves 40 drawing units per second at 1×
const DOT_SPACING = 14

const frame = ref(null)
let wireEls = []                  // path.sch-wire, document order = model.wires index
let dotGroups = []                // per edge: { g, circles, offset } | null
const wireMismatch = ref(null)

function si(v, unit) {
  if (v === null || v === undefined || !Number.isFinite(v)) return 'no data'
  const a = Math.abs(v)
  const [k, p] = a >= 1e3 ? [1e-3, 'k'] : a >= 1 || a === 0 ? [1, ''] : a >= 1e-3 ? [1e3, 'm'] : a >= 1e-6 ? [1e6, 'µ'] : [1e9, 'n']
  return `${(v * k).toPrecision(3)} ${p}${unit}`
}

// ── DOM wiring (the SVG is v-html; the animation touches the live nodes, not Vue state) ──
const SVGNS = 'http://www.w3.org/2000/svg'
async function attach() {
  await nextTick()
  const el = frame.value
  const m = model.value
  wireEls = []; dotGroups = []; wireMismatch.value = null
  if (!el || !m) return
  const svg = el.querySelector('svg')
  wireEls = [...el.querySelectorAll('path.sch-wire')]
  if (wireEls.length !== m.wires.length) {
    // the colouring is by document order; a count mismatch means index i is not wire i
    wireMismatch.value = `the drawing has ${wireEls.length} wire paths but the model read ${m.wires.length}: wires are not coloured`
    wireEls = []
  }
  wireEls.forEach((p, i) => {
    p.dataset.wire = String(i)
    p.classList.toggle('live-nodata', !m.wires[i].voltage)
    if (m.wires[i].node !== null) p.dataset.node = m.wires[i].node
  })
  // A 2.2-unit stroke is too thin to hit with a mouse: give every wire an invisible, wide twin right after it
  // that takes the click (parts drawn later stay on top, so a click on a part still probes the part).
  el.querySelectorAll('path.live-wire-hit').forEach((h) => h.remove())
  wireEls.forEach((p, i) => {
    const hit = document.createElementNS(SVGNS, 'path')
    hit.setAttribute('d', p.getAttribute('d'))
    hit.setAttribute('class', 'live-wire-hit')
    hit.dataset.wire = String(i)
    p.after(hit)
  })
  const layer = document.createElementNS(SVGNS, 'g')
  layer.setAttribute('class', 'live-dot-layer')
  m.edges.forEach((e, k) => {
    if (!e.current) { dotGroups.push(null); return }
    const g = document.createElementNS(SVGNS, 'g')
    g.setAttribute('class', 'live-dots')
    g.dataset.edge = String(k)
    const n = Math.max(1, Math.floor(e.len / DOT_SPACING))
    const circles = []
    for (let j = 0; j < n; j++) {
      const c = document.createElementNS(SVGNS, 'circle')
      g.appendChild(c); circles.push(c)
    }
    layer.appendChild(g)
    dotGroups.push({ g, circles, offset: 0, n })
  })
  svg?.appendChild(layer)
  vb0 = svg?.getAttribute('viewBox')?.split(/[\s,]+/).map(Number) ?? null
  vb.value = vb0 ? [...vb0] : null
  paint(0)
  decorate()
}

// Recolour wires and move dots for the current s; dt advances the dot phase.
function paint(dt) {
  const m = model.value
  if (!m || !frame.value) return
  frame.value.dataset.sample = String(sampleIdx.value)
  wireEls.forEach((p, i) => {
    const w = m.wires[i]
    const v = w.voltage ? sampleAt(w.voltage, s.value) : null
    const col = voltageColor(v, palette.value)
    p.style.stroke = col ?? ''
    p.dataset.volts = v === null ? '' : v.toPrecision(4)
  })
  m.edges.forEach((e, k) => {
    const d = dotGroups[k]
    if (!d) return
    const I = sampleAt(e.current, s.value)
    const rel = m.iRef > 0 ? I / m.iRef : 0
    d.offset = (d.offset + rel * DOT_PX_PER_S * speed.value * dt) % DOT_SPACING
    if (d.offset < 0) d.offset += DOT_SPACING
    const r = Math.abs(I) < 1e-6 * m.iRef ? 0 : 1 + 2.6 * Math.sqrt(Math.abs(rel))
    d.g.dataset.amps = I.toPrecision(4)
    const ux = (e.b[0] - e.a[0]) / e.len, uy = (e.b[1] - e.a[1]) / e.len
    const step = e.len / d.n
    d.circles.forEach((c, j) => {
      // spacing scaled to the edge so dots wrap seamlessly at its ends
      const along = ((j * step + d.offset * step / DOT_SPACING) % e.len + e.len) % e.len
      c.setAttribute('cx', (e.a[0] + ux * along).toFixed(2))
      c.setAttribute('cy', (e.a[1] + uy * along).toFixed(2))
      c.setAttribute('r', r.toFixed(2))
    })
  })
}

let raf = 0, last = 0
function frameTick(ts) {
  const dt = last ? Math.min(0.1, (ts - last) / 1000) : 0
  last = ts
  const m = model.value
  if (m && playing.value) {
    let next = s.value + dt * m.N / PERIOD_SECONDS * rate.value
    if (next >= m.N) {
      if (loop.value) next %= m.N
      else { next = m.N - 1; playing.value = false }
    }
    s.value = next
  }
  paint(playing.value ? dt : 0)
  raf = requestAnimationFrame(frameTick)
}
function start() { cancelAnimationFrame(raf); last = 0; raf = requestAnimationFrame(frameTick) }
onBeforeUnmount(() => cancelAnimationFrame(raf))

function togglePlay() {
  if (!playing.value && model.value && s.value >= model.value.N - 1 && !loop.value) s.value = 0
  playing.value = !playing.value
}
function onScrub(ev) { playing.value = false; s.value = Number(ev.target.value) }

// ── per-part readout (hover / keyboard focus) ──
const hoverRef = ref(null)        // the part under the pointer on the drawing, or the hovered table row
const selectedRef = ref(null)
function partOf(ev) { return ev.target.closest?.('g.sch-hot[data-ref]')?.dataset.ref ?? null }
function onOver(ev) { const r = partOf(ev); if (r) hoverRef.value = r }
function onFocusIn(ev) { const r = partOf(ev); if (r) hoverRef.value = r }
const readout = computed(() => {
  const m = model.value
  if (!m || !hoverRef.value) return null
  const p = m.parts.get(hoverRef.value)
  if (!p) return { ref: hoverRef.value, rows: [] }
  return {
    ref: hoverRef.value,
    rows: p.rows.map((r) => ({
      label: r.label,
      V: r.V ? sampleAt(r.V, s.value) : null,
      I: r.I ? sampleAt(r.I, s.value) : null,
      P: r.P ? sampleAt(r.P, s.value) : null,
      Pavg: r.P ? r.P.reduce((a, x) => a + x, 0) / r.P.length : null,
    })),
  }
})

// ── panels: summary, parts table, energy ledger (pure functions in liveSchematic.js) ──
const panels = computed(() => {
  if (!props.waves || !model.value) return null
  try {
    const parts = partsTable({ waves: props.waves, tas: props.tas, derating: props.derating })
    const summary = converterSummary({ waves: props.waves, tas: props.tas, topology: props.topology, parts })
    return { parts, summary, ledger: energyLedger({ summary, parts }), error: null }
  } catch (e) { return { parts: [], summary: null, ledger: null, error: e?.message ?? String(e) } }
})
const instant = (row) => ({
  V: row.V ? sampleAt(row.V, s.value) : null, I: row.I ? sampleAt(row.I, s.value) : null, P: row.P ? sampleAt(row.P, s.value) : null,
})

// ── probes + scope ──
// probe: { id, node } (a node voltage) or { id, row, q } (a part row's V / I / P)
const probes = ref([])
const probeNote = ref(null)
const partProbe = ref('I')
const PROBE_COLORS = ['#4fc3f7', '#ffb74d', '#ba68c8', '#81c784', '#f06292', '#fff176', '#4db6ac', '#e0e0e0']
function addProbes(list, additive) {
  if (!probes.value.length && scopeDockPref.value === null && !maximized.value && scopeDock.value === 'side') scopeDockAuto.value = 'under'
  const next = additive ? [...probes.value] : []
  for (const p of list) if (!next.some((x) => x.id === p.id)) next.push(p)
  probes.value = next.slice(-PROBE_COLORS.length)
  if (scopeDock.value === 'side') sideTab.value = 'scope'     // a probe click shows the scope
}
function probePart(ref_, additive) {
  const rows = panels.value?.parts.filter((r) => r.ref === ref_) ?? []
  const qs = partProbe.value === 'IP' ? ['I', 'P'] : [partProbe.value]
  const list = []
  const missing = []
  for (const r of rows) for (const q of qs) (r[q] ? list.push({ id: `${q}:${r.id}`, row: r.id, q }) : missing.push(`${q} of ${r.id}`))
  probeNote.value = !rows.length ? `${ref_}: the run carries no signal for this part` : missing.length ? `not in the run: ${missing.join(', ')}` : null
  if (list.length) addProbes(list, additive)
}
let suppressClick = false
function onClick(ev) {
  if (suppressClick) { suppressClick = false; return }
  const additive = ev.shiftKey || ev.altKey
  const p = ev.target.closest?.('path.sch-wire, path.live-wire-hit')
  if (p && p.dataset.wire !== undefined) {
    const w = model.value?.wires[Number(p.dataset.wire)]
    if (!w || w.node === null || !w.voltage) { probeNote.value = 'this wire has no simulated voltage'; return }
    probeNote.value = null
    addProbes([{ id: `V:${w.node}`, node: w.node }], additive)
    return
  }
  const r = partOf(ev)
  if (r) { selectedRef.value = r; probePart(r, additive) }
}
const hidden = ref(new Set())
const traces = computed(() => {
  const m = model.value
  if (!m) return []
  const rows = new Map((panels.value?.parts ?? []).map((r) => [r.id, r]))
  const out = []
  probes.value.forEach((p, k) => {
    const color = PROBE_COLORS[k % PROBE_COLORS.length]
    const base = { t: m.time, period: m.period }
    if (p.node) { out.push({ id: p.id, color, unit: 'V', label: `V(${p.node})`, trace: { ...base, y: m.nodes[p.node] }, overlay: null, hidden: hidden.value.has(p.id), target: { node: p.node } }); return }
    const r = rows.get(p.row)
    if (!r || !r[p.q]) return
    let overlay = null
    if (r.kind === 'winding' && p.q !== 'P') {
      const idx = panels.value.parts.filter((x) => x.ref === r.ref && x.kind === 'winding').indexOf(r)
      overlay = analyticalTrace(props.analytical, r.ref, idx, p.q === 'I' ? 'current' : 'voltage').trace
    }
    out.push({ id: p.id, color, unit: { V: 'V', I: 'A', P: 'W' }[p.q], label: `${p.q}(${r.id.replace('|', '·')})`,
      trace: { ...base, y: r[p.q] }, overlay, hidden: hidden.value.has(p.id), target: { ref: r.ref } })
  })
  return out
})
function removeTrace(id) { probes.value = probes.value.filter((p) => p.id !== id) }
function toggleTrace(id) { const h = new Set(hidden.value); h.has(id) ? h.delete(id) : h.add(id); hidden.value = h }
const tPeriod = computed(() => (model.value ? sampleAt(model.value.time, s.value) - model.value.time[0] : 0))

// ── drawing decorations: probe markers in trace colours, selection, hover highlight ──
function decorate() {
  const el = frame.value
  const svg = el?.querySelector('svg')
  if (!svg) return
  svg.querySelector('g.live-probe-marks')?.remove()
  const g = document.createElementNS(SVGNS, 'g')
  g.setAttribute('class', 'live-probe-marks')
  const done = new Set()
  for (const t of traces.value) {
    const key = t.target.node ? `n:${t.target.node}` : `r:${t.target.ref}`
    if (done.has(key)) continue
    done.add(key)
    if (t.target.node) {
      const path = wireEls.find((p) => p.dataset.node === t.target.node)
      if (!path) continue
      const L = path.getTotalLength?.() ?? 0
      const pt = path.getPointAtLength?.(L / 2)
      if (!pt) continue
      const c = document.createElementNS(SVGNS, 'circle')
      c.setAttribute('cx', pt.x); c.setAttribute('cy', pt.y); c.setAttribute('r', '6')
      c.setAttribute('stroke', t.color); c.setAttribute('class', 'live-mark'); c.dataset.trace = t.id
      g.appendChild(c)
    } else {
      const box = el.querySelector(`g.sch-hot[data-ref="${CSS.escape(t.target.ref)}"] rect.sch-hitbox`)
      if (!box) continue
      const r = document.createElementNS(SVGNS, 'rect')
      const x = +box.getAttribute('x'), y = +box.getAttribute('y'), w = +box.getAttribute('width'), h = +box.getAttribute('height')
      r.setAttribute('x', x - 3); r.setAttribute('y', y - 3); r.setAttribute('width', w + 6); r.setAttribute('height', h + 6)
      r.setAttribute('rx', '3'); r.setAttribute('stroke', t.color); r.setAttribute('class', 'live-mark'); r.dataset.trace = t.id
      g.appendChild(r)
    }
  }
  svg.appendChild(g)
  for (const hot of el.querySelectorAll('g.sch-hot[data-ref]')) {
    hot.classList.toggle('selected', hot.dataset.ref === selectedRef.value)
    hot.classList.toggle('live-hl', hot.dataset.ref === hoverRef.value)
  }
}
watch([traces, selectedRef, hoverRef], () => decorate(), { flush: 'post' })
function onSelect(ref_) { selectedRef.value = ref_ }

// ── drawing zoom / pan (the svg's viewBox) ──
let vb0 = null
const vb = ref(null)
watch(vb, (v) => { const svg = frame.value?.querySelector('svg'); if (svg && v) svg.setAttribute('viewBox', v.map((x) => +x.toFixed(2)).join(' ')) })
function svgPoint(ev) {
  const r = frame.value.querySelector('svg').getBoundingClientRect()
  // the drawing is fitted (meet): find the drawn area inside the element
  const [x, y, w, h] = vb.value
  const k = Math.min(r.width / w, r.height / h)
  const ox = r.left + (r.width - w * k) / 2, oy = r.top + (r.height - h * k) / 2
  return { x: x + (ev.clientX - ox) / k, y: y + (ev.clientY - oy) / k, k }
}
function onWheelDrawing(ev) {
  if (!vb.value) return
  ev.preventDefault()
  const p = svgPoint(ev)
  const f = ev.deltaY > 0 ? 1.2 : 1 / 1.2
  const [x, y, w, h] = vb.value
  const nw = Math.min(vb0[2] * 4, Math.max(vb0[2] / 12, w * f)), g = nw / w
  vb.value = [p.x - (p.x - x) * g, p.y - (p.y - y) * g, w * g, h * g]
}
let pan = null
function onDownDrawing(ev) { if (vb.value && ev.button === 0) pan = { x: ev.clientX, y: ev.clientY, vb: [...vb.value], k: svgPoint(ev).k, moved: false } }
function onMoveDrawing(ev) {
  if (!pan) return
  const dx = ev.clientX - pan.x, dy = ev.clientY - pan.y
  if (!pan.moved && Math.hypot(dx, dy) < 4) return
  pan.moved = true
  vb.value = [pan.vb[0] - dx / pan.k, pan.vb[1] - dy / pan.k, pan.vb[2], pan.vb[3]]
}
function onUpDrawing() { if (pan?.moved) suppressClick = true; pan = null }
function fitDrawing() { if (vb0) vb.value = [...vb0] }
const zoomed = computed(() => vb.value && vb0 && vb.value.some((x, i) => Math.abs(x - vb0[i]) > 1e-6))

// ── maximize (fills the window) and the browser's fullscreen ──
const root = ref(null)
const maximized = ref(false)
// Esc restores one level: an enlarged scope first, then the maximized view
function onKey(e) {
  if (e.key !== 'Escape') return
  if (scopeMax.value) { scopeMax.value = false; return }
  if (maximized.value && !document.fullscreenElement) maximized.value = false
}
onMounted(() => document.addEventListener('keydown', onKey))
onBeforeUnmount(() => document.removeEventListener('keydown', onKey))
async function fullscreen() {
  if (document.fullscreenElement) { await document.exitFullscreen(); return }
  maximized.value = true
  await root.value?.requestFullscreen?.()
}
// Where the scope sits: under the drawing (the maximized default: there is room for both) or in the side
// column's "Scope" tab (the pane default: a pane is wide and short, and the drawing needs its height).
// The first trace added in the (non-maximized) pane docks the scope under the drawing with a usable height
// (scopeDockAuto), unless the user chose a dock with the button (scopeDockPref, which always wins).
const scopeDockPref = ref(null)          // null = follow the mode
const scopeDockAuto = ref(null)          // 'under' once a first trace was added in the pane
const scopeDock = computed(() => scopeDockPref.value ?? (maximized.value ? 'under' : scopeDockAuto.value ?? 'side'))
const sideTab = ref('summary')
watch(scopeDock, (d) => { if (d === 'under' && sideTab.value === 'scope') sideTab.value = 'summary'; if (d === 'side' && probes.value.length) sideTab.value = 'scope' })
const narrow = ref(false)
let ro = null
onMounted(() => {
  ro = new ResizeObserver(([e]) => { narrow.value = e.contentRect.width < 760 })
  if (root.value) ro.observe(root.value)
})
onBeforeUnmount(() => ro?.disconnect())

// ── split view (as BetterSPICE's manual describes it): drawing above, scope below with a draggable divider;
// a second divider widens the side column; the scope can take the whole area (scopeMax). Dividers are
// focusable separators: arrows resize (Shift = bigger steps), double-click resets. Sizes are remembered per
// mode (pane / maximized) in localStorage, a per-viewer convenience: without storage they are just not kept.
const LAYOUT_KEY = 'kh.livesim.split.v1'
const DIV = 8                           // divider thickness (px)
const SCOPE_MIN = 150, FRAME_MIN = 60   // under-dock: smallest scope / drawing (a thumbnail strip) height (px)
const SIDE_MIN = 260, DRAW_MIN = 320    // side column / drawing width (px)
const UNDER_DEFAULT = { pane: 0.4, max: 0.42 }   // scope share of the left column's height
function readLayout() {
  try { const v = JSON.parse(localStorage.getItem(LAYOUT_KEY) ?? '{}'); return v && typeof v === 'object' ? v : {} } catch { return {} }
}
const layout = ref(readLayout())
function saveLayout() { try { localStorage.setItem(LAYOUT_KEY, JSON.stringify(layout.value)) } catch { /* storage blocked: not remembered */ } }
const modeKey = (kind) => `${kind}${maximized.value ? 'Max' : 'Pane'}`
const underFrac = computed(() => layout.value[modeKey('under')] ?? UNDER_DEFAULT[maximized.value ? 'max' : 'pane'])
const scopeMax = ref(false)
watch(() => probes.value.length, (n) => { if (!n) scopeMax.value = false })
const leftEl = ref(null), mainEl = ref(null), dockEl = ref(null), sideEl = ref(null)
const dockStyle = computed(() => (scopeMax.value ? null : { flex: `0 0 ${(underFrac.value * 100).toFixed(2)}%` }))
const mainStyle = computed(() => {
  const w = layout.value[modeKey('side')]
  if (scopeMax.value || narrow.value || !w) return null
  return { gridTemplateColumns: `minmax(0, 1fr) ${DIV}px min(${Math.round(w)}px, calc(100% - ${DRAW_MIN + DIV}px))` }
})
function setLayout(key, v) { layout.value = { ...layout.value, [key]: v } }
// under-dock: scope height h px, clamped so both the scope and the drawing keep their minimum
function setUnderPx(h) {
  const L = leftEl.value?.getBoundingClientRect(), F = frame.value?.getBoundingClientRect(), D = dockEl.value?.getBoundingClientRect()
  if (!L || !F || !D || L.height <= 0) return
  const fixed = L.height - F.height - D.height              // legend, readout, divider, gaps
  const max = Math.max(SCOPE_MIN, L.height - fixed - FRAME_MIN)
  setLayout(modeKey('under'), Math.min(max, Math.max(SCOPE_MIN, h)) / L.height)
}
// side column width w px, clamped so the drawing keeps its minimum width
function setSidePx(w) {
  const M = mainEl.value?.getBoundingClientRect()
  if (!M) return
  setLayout(modeKey('side'), Math.min(Math.max(SIDE_MIN, M.width - DIV - DRAW_MIN), Math.max(SIDE_MIN, w)))
}
let split = null
function startSplit(kind, ev) {
  if (ev.button !== 0) return
  ev.preventDefault()
  ev.currentTarget.setPointerCapture(ev.pointerId)
  split = kind
}
function moveSplit(ev) {
  if (!split) return
  if (split === 'under') setUnderPx(leftEl.value.getBoundingClientRect().bottom - ev.clientY - DIV / 2)
  else setSidePx(mainEl.value.getBoundingClientRect().right - ev.clientX - DIV / 2)
}
function endSplit() { if (split) { split = null; saveLayout() } }
function keySplit(kind, ev) {
  const step = ev.shiftKey ? 80 : 20
  if (kind === 'under') {
    const d = { ArrowUp: step, ArrowDown: -step }[ev.key]
    if (d === undefined) return
    setUnderPx(dockEl.value.getBoundingClientRect().height + d)
  } else {
    const d = { ArrowLeft: step, ArrowRight: -step }[ev.key]
    if (d === undefined) return
    setSidePx(sideEl.value.getBoundingClientRect().width + d)
  }
  ev.preventDefault()
  saveLayout()
}
function resetSplit(kind) { const l = { ...layout.value }; delete l[modeKey(kind)]; layout.value = l; saveLayout() }

// ── legend ──
const legend = computed(() => {
  const n = 48
  const stops = (sign) => Array.from({ length: n + 1 }, (_, i) => {
    const v = sign * 10 ** (Math.log10(V_MIN) + i / n * (Math.log10(V_MAX) - Math.log10(V_MIN)))
    return `${voltageColor(v, palette.value)} ${(i / n * 100).toFixed(1)}%`
  }).join(', ')
  const neg = Array.from({ length: n + 1 }, (_, i) => {
    const v = -(10 ** (Math.log10(V_MAX) - i / n * (Math.log10(V_MAX) - Math.log10(V_MIN))))
    return `${voltageColor(v, palette.value)} ${(i / n * 50).toFixed(2)}%`
  })
  const pos = Array.from({ length: n + 1 }, (_, i) => {
    const v = 10 ** (Math.log10(V_MIN) + i / n * (Math.log10(V_MAX) - Math.log10(V_MIN)))
    return `${voltageColor(v, palette.value)} ${(50 + i / n * 50).toFixed(2)}%`
  })
  return { bar: `linear-gradient(90deg, ${neg.join(', ')}, ${pos.join(', ')})`, zero: voltageColor(0, palette.value) }
})
// legend tick position on the symmetric bar (−1 kV … ±1 mV … +1 kV)
const tickPos2 = (v) => `${(50 + Math.sign(v) * (Math.log10(Math.abs(v)) + 3) / 6 * 50).toFixed(1)}%`
const LEGEND_LABELS = [[-1e3, '−1k'], [-48, '−48'], [-1, '−1'], [1e-3, '0'], [1, '1'], [48, '48'], [1e3, '1k V']]
// (re)build the DOM hooks whenever the drawing or the run changes — after every ref above exists
watch(built, async () => { s.value = 0; probes.value = []; probeNote.value = null; selectedRef.value = null; await attach(); start() }, { immediate: true, flush: 'post' })

const coverage = computed(() => {
  const m = model.value
  if (!m) return null
  return {
    v: m.wires.filter((w) => w.voltage).length, wires: m.wires.length,
    i: m.edges.filter((e) => e.current).length, edges: m.edges.length,
  }
})
</script>

<template>
  <div ref="root" class="live-sch" :class="{ 'live-max': maximized, 'live-narrow': narrow, 'live-scope-max': scopeMax, [`dock-${scopeDock}`]: true }"
       data-testid="live-schematic" :data-maximized="maximized ? '1' : '0'" :data-scope-max="scopeMax ? '1' : '0'">
    <div v-if="error" class="wave-empty sch-error" role="alert">Live schematic unavailable: {{ error }}</div>
    <template v-else-if="built">
      <div class="live-toolbar">
        <button class="live-btn" data-testid="live-play" @click="togglePlay">{{ playing ? '❚❚ Pause' : '▶ Play' }}</button>
        <label class="live-fld">t
          <input data-testid="live-time" type="range" min="0" :max="model.N - 1" step="1" :value="sampleIdx" @input="onScrub"
                 aria-label="Time within the switching period">
          <span class="live-num">{{ si(tNow, 's') }}</span>
        </label>
        <label class="live-fld">Rate
          <input type="range" min="-1" max="1" step="0.01" v-model.number="rateExp" aria-label="Playback rate">
          <span class="live-num">{{ fmtX(rate) }}</span>
        </label>
        <label class="live-fld">Dots
          <input data-testid="live-speed" type="range" min="-2" max="2" step="0.01" v-model.number="speedExp" aria-label="Current dot speed">
          <span class="live-num">{{ fmtX(speed) }}</span>
        </label>
        <label class="live-fld"><input type="checkbox" v-model="loop"> Loop</label>
        <label class="live-fld">Palette
          <select class="fld-in" v-model="palette" data-testid="live-palette">
            <option value="log">Log scale</option>
            <option value="classic">Classic</option>
          </select>
        </label>
        <label class="live-fld" title="What a click on a part probes (Shift/Alt+click adds to the scope)">Part probe
          <select class="fld-in" v-model="partProbe" data-testid="live-part-probe">
            <option value="I">current</option><option value="P">power</option><option value="IP">current + power</option><option value="V">voltage</option>
          </select>
        </label>
        <span class="live-spacer"></span>
        <button v-if="zoomed" class="live-btn" @click="fitDrawing" title="Fit the drawing (or double-click it)">Fit</button>
        <button class="live-btn" data-testid="live-scope-dock" @click="scopeDockPref = scopeDock === 'under' ? 'side' : 'under'"
                :title="scopeDock === 'under' ? 'Move the scope into the side column' : 'Dock the scope under the drawing'">Scope {{ scopeDock === 'under' ? '→' : '↓' }}</button>
        <button class="live-btn" data-testid="live-maximize" @click="maximized = !maximized"
                :title="maximized ? 'Restore (Esc)' : 'Fill the browser window'">{{ maximized ? '✕ Restore' : '⛶ Maximize' }}</button>
        <button class="live-btn" data-testid="live-fullscreen" @click="fullscreen" title="Browser fullscreen">⤢</button>
      </div>

      <div ref="mainEl" class="live-main" :style="mainStyle">
        <div ref="leftEl" class="live-left" :class="{ 'with-scope': traces.length && scopeDock === 'under' }">
          <div ref="frame" class="schematic-frame fit live-frame" :data-playing="playing ? '1' : '0'" v-html="built.svg"
               @mouseover="onOver" @focusin="onFocusIn" @click="onClick"
               @wheel="onWheelDrawing" @pointerdown="onDownDrawing" @pointermove="onMoveDrawing" @pointerup="onUpDrawing" @dblclick="fitDrawing"></div>

          <div class="live-legend" aria-hidden="true">
            <span class="live-bar-wrap">
              <span class="live-bar" :style="{ background: legend.bar }"></span>
              <span class="live-ticks"><span v-for="[v, l] in LEGEND_LABELS" :key="l" :style="{ left: tickPos2(v) }">{{ l }}</span></span>
            </span>
            <span class="live-swatch nodata"></span> no data
            · dots ∝ I (ref {{ si(model.iRef, 'A') }})
          </div>

          <div class="live-readout" aria-live="polite" data-testid="live-readout">
            <template v-if="readout">
              <b>{{ readout.ref }}</b> at {{ si(tNow, 's') }}:
              <span v-if="!readout.rows.length">no data in the run for this part</span>
              <span v-for="r in readout.rows" :key="r.label" class="live-row">
                {{ r.label }}: V {{ si(r.V, 'V') }} · I {{ si(r.I, 'A') }} · P {{ si(r.P, 'W') }} (period mean {{ si(r.Pavg, 'W') }})
              </span>
            </template>
            <span v-else-if="probeNote" class="live-warn">{{ probeNote }}</span>
            <span v-else>Click a wire (its voltage) or a part (its {{ { I: 'current', P: 'power', IP: 'current and power', V: 'voltage' }[partProbe] }}) to scope it; Shift/Alt+click adds. Wheel zooms, drag pans.</span>
          </div>

          <div v-if="traces.length && scopeDock === 'under'" class="live-split live-split-h" role="separator" aria-orientation="horizontal"
               tabindex="0" data-testid="live-split-under" :aria-valuenow="Math.round(underFrac * 100)" aria-valuemin="0" aria-valuemax="100"
               aria-label="Scope height: drag or use the arrow keys, double-click resets" title="Drag to resize the scope (double-click resets)"
               @pointerdown="startSplit('under', $event)" @pointermove="moveSplit" @pointerup="endSplit" @pointercancel="endSplit"
               @keydown="keySplit('under', $event)" @dblclick="resetSplit('under')"></div>
          <div v-if="traces.length && scopeDock === 'under'" ref="dockEl" class="live-scope-dock" :style="dockStyle">
            <LiveScope :traces="traces" :period="model.period" :cursor-t="tPeriod" :maximized="scopeMax"
                       @remove="removeTrace" @toggle="toggleTrace" @maximize="scopeMax = !scopeMax" />
          </div>
        </div>

        <div class="live-split live-split-v" role="separator" aria-orientation="vertical" tabindex="0" data-testid="live-split-side"
             aria-label="Side column width: drag or use the arrow keys, double-click resets" title="Drag to widen the side column (double-click resets)"
             @pointerdown="startSplit('side', $event)" @pointermove="moveSplit" @pointerup="endSplit" @pointercancel="endSplit"
             @keydown="keySplit('side', $event)" @dblclick="resetSplit('side')"></div>

        <aside ref="sideEl" class="live-side">
          <LivePanels :summary="panels?.summary" :parts="panels?.parts ?? []" :ledger="panels?.ledger" :error="panels?.error ?? null"
                      :selected-ref="selectedRef" :hover-ref="hoverRef" :instant="instant" :t-instant="tNow" :derating="derating"
                      :scope-tab="scopeDock === 'side'" v-model:tab="sideTab"
                      @select="onSelect" @hover="(r) => (hoverRef = r)">
            <template #scope>
              <LiveScope v-if="traces.length" :traces="traces" :period="model.period" :cursor-t="tPeriod" :maximized="scopeMax"
                         @remove="removeTrace" @toggle="toggleTrace" @maximize="scopeMax = !scopeMax" />
              <div v-else class="live-empty-scope">Click a wire or a part on the drawing to scope it.</div>
            </template>
          </LivePanels>
          <div class="sch-caption live-caption">
            ngspice transient, one period replayed ({{ coverage.v }}/{{ coverage.wires }} wires with a voltage,
            {{ coverage.i }}/{{ coverage.edges }} segments with a current).
            <span v-if="wireMismatch" class="live-warn">{{ wireMismatch }}</span>
            <details v-if="model.gaps.length" class="live-gaps" data-testid="live-gaps">
              <summary>{{ model.gaps.length }} part(s) of the drawing without simulated data</summary>
              <ul><li v-for="g in model.gaps" :key="g">{{ g }}</li></ul>
            </details>
          </div>
        </aside>
      </div>
    </template>
    <slot v-else name="empty" />
  </div>
</template>

<style scoped>
.live-sch { display: flex; flex-direction: column; gap: 0.35rem; flex: 1; min-height: 0; }
.live-sch.live-max { position: fixed; inset: 0; z-index: 1000; padding: 0.6rem 0.8rem; background: var(--kh-bg); }
.live-sch:fullscreen { padding: 0.6rem 0.8rem; background: var(--kh-bg); }
.live-toolbar { display: flex; flex-wrap: wrap; align-items: center; gap: 0.25rem 0.6rem; flex: 0 0 auto; }
.live-spacer { flex: 1; }
.live-fld { display: inline-flex; align-items: center; gap: 0.3rem; font-size: 0.76rem; color: var(--kh-amber-deep); }
.live-fld input[type=range] { width: 62px; }
.live-fld .fld-in { width: auto; max-width: 9em; font-size: 0.74rem; padding: 0.05rem 0.2rem; height: auto; min-height: 0; }
.live-num { font-variant-numeric: tabular-nums; min-width: 4.2em; color: var(--kh-text, inherit); }
.live-btn {
  font-family: var(--kh-disp); font-size: 0.74rem; letter-spacing: 0.06em; cursor: pointer;
  color: var(--kh-amber); background: rgba(var(--kh-amber-rgb), 0.06);
  border: 1px solid var(--kh-amber-deep); border-radius: 4px; padding: 0.2rem 0.55rem;
}
.live-main { flex: 1; min-height: 0; display: grid; grid-template-columns: minmax(0, 1fr) 8px minmax(320px, 36%); gap: 0.25rem; }
.live-max .live-main { grid-template-columns: minmax(0, 1fr) 8px minmax(320px, 28%); }
.live-empty-scope { color: var(--kh-ink-dim); font-size: 0.74rem; padding: 0.5rem 0; }
.live-narrow .live-main { grid-template-columns: minmax(0, 1fr); grid-template-rows: minmax(0, 1fr) auto; }
.live-narrow .live-split-v { display: none; }
/* dividers: a hairline that lights up on hover / focus / drag; the hit area is the whole 8 px */
.live-split { position: relative; flex: 0 0 8px; touch-action: none; outline: none; }
.live-split::after { content: ''; position: absolute; background: var(--kh-line-soft); }
.live-split:hover::after, .live-split:focus-visible::after, .live-split:active::after { background: var(--kh-amber); }
.live-split-h { height: 8px; cursor: row-resize; }
.live-split-h::after { left: 0; right: 0; top: 3px; height: 2px; }
.live-split-v { cursor: col-resize; }
.live-split-v::after { top: 0; bottom: 0; left: 3px; width: 2px; }
/* the scope enlarged: it takes the whole Live sim area (drawing, legend, readout, panels hidden) */
.live-scope-max .live-main { grid-template-columns: minmax(0, 1fr); }
.live-scope-max .live-split-v { display: none; }
.live-scope-max.dock-under .live-left > :not(.live-scope-dock), .live-scope-max.dock-under .live-side { display: none; }
.live-scope-max.dock-under .live-scope-dock { flex: 1 1 auto; }
.live-scope-max.dock-side .live-left, .live-scope-max.dock-side .live-caption { display: none; }
.live-scope-max.dock-side .live-side { border-left: 0; padding-left: 0; }
.live-scope-max.dock-side .live-side :deep(.lp-tabs) { display: none; }
.live-narrow .live-side { max-height: 40vh; }
.live-left { display: flex; flex-direction: column; min-height: 0; gap: 0.25rem; }
.live-left > :not(.live-frame):not(.live-scope-dock):not(.live-split) { flex: 0 0 auto; }
.live-frame { flex: 1 1 0; min-height: 60px; cursor: grab; touch-action: none; }
/* under-dock: the divider sets the scope's share of the column (inline flex-basis), the drawing takes the rest */
.live-scope-dock { min-height: 150px; display: flex; flex-direction: column; }
.live-side { min-height: 0; display: flex; flex-direction: column; gap: 0.3rem; overflow: hidden; padding-left: 0.3rem; }
.live-side > :first-child { flex: 1; min-height: 0; }
.live-caption { flex: 0 0 auto; font-size: 0.68rem; }
.live-frame :deep(path.sch-wire) { stroke-width: 2.2; pointer-events: stroke; cursor: crosshair; transition: none; }
.live-frame :deep(path.live-wire-hit) { fill: none; stroke: transparent; stroke-width: 10; pointer-events: stroke; cursor: crosshair; }
.live-frame :deep(path.sch-wire.live-nodata) { stroke: #777 !important; stroke-dasharray: 4 3; }
.live-frame :deep(.live-dot-layer), .live-frame :deep(.live-probe-marks) { pointer-events: none; }
.live-frame :deep(.live-dots circle) { fill: #ffe082; stroke: #3e2723; stroke-width: 0.5; }
.live-frame :deep(.live-mark) { fill: none; stroke-width: 2; stroke-dasharray: 3 2; }
.live-frame :deep(g.sch-hot.live-hl .sch-hitbox) { fill: rgba(var(--kh-amber-rgb), 0.12); }
.live-frame :deep(g.sch-hot.selected .sch-hitbox) { fill: rgba(var(--kh-amber-rgb), 0.18); stroke: var(--kh-amber); stroke-width: 1; }
.live-legend { font-size: 0.66rem; display: flex; align-items: center; gap: 0.35rem; color: var(--kh-ink-dim); }
.live-bar-wrap { position: relative; flex: 0 1 340px; min-width: 160px; height: 1.25em; margin: 0 0.9rem 0 0.4rem; }
.live-bar { position: absolute; left: 0; right: 0; top: 0; height: 5px; border-radius: 2px; }
.live-ticks span { position: absolute; top: 5px; transform: translateX(-50%); white-space: nowrap; line-height: 1; }
.live-swatch { display: inline-block; width: 16px; height: 5px; border-radius: 2px; }
.live-swatch.nodata { background: repeating-linear-gradient(90deg, #777 0 4px, transparent 4px 7px); }
.live-readout { font-size: 0.76rem; min-height: 1.3em; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.live-row { margin-left: 0.5rem; }
.live-gaps { font-size: 0.7rem; }
.live-warn { color: #e57373; }
</style>
