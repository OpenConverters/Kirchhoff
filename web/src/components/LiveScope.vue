<script setup>
// Live-sim scope (ABT #2724): several probed traces of the replayed switching period on one canvas.
// One lane per quantity (V, A, W) with its own y-axis; a time axis over 1–4 tiled periods; every pixel
// column draws the min..max of the samples it covers (decimateMinMax), so an edge or a one-sample spike
// never disappears when zoomed out. Wheel zooms the time axis, drag pans, double-click fits. A playback
// cursor follows the replay; two measurement cursors A/B give Δt, 1/Δt and each trace's ΔV.
// The analytical solver's waveform of the same signal, when the design has one, is drawn dashed.
//
// Props
//   traces   [{ id, label, unit ('V'|'A'|'W'), color, trace: {t, y, period}, hidden, overlay: {t,y,period}|null, overlayWhy }]
//   period   the run's switching period (s)
//   cursorT  playback time within the period (s)
//   maximized  the parent gave the scope the whole Live sim area (the button toggles it: emits 'maximize')
// The canvas follows its box (ResizeObserver): lanes share whatever height the parent gives, the
// measurement table stays below it and scrolls.
// e2e hooks: canvas[data-testid=live-scope-canvas]; chips [data-testid=live-chip][data-id][data-value];
// measurement rows [data-testid=live-meas-row]; the scope root carries data-view ("t0 t1").
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { decimateMinMax, valueAt, signalStats, cursorDelta, niceTicks } from '../liveSchematic.js'
import { si, pct } from '../units.js'

const props = defineProps({
  traces: { type: Array, required: true },
  period: { type: Number, required: true },
  cursorT: { type: Number, default: 0 },
  maximized: { type: Boolean, default: false },   // the parent shows the scope over the whole Live sim area
})
const emit = defineEmits(['remove', 'toggle', 'maximize'])

const tiles = ref(1)
const view = ref([0, props.period])
const cursorsOn = ref(false)
const cur = ref({ a: props.period * 0.25, b: props.period * 0.75 })
const showOverlay = ref(true)
const span = computed(() => tiles.value * props.period)
function fit() { view.value = [0, span.value] }
watch([tiles, () => props.period], () => { fit(); cur.value = { a: span.value * 0.25, b: span.value * 0.75 } })

const wrap = ref(null), canvas = ref(null)
const size = ref({ w: 600, h: 200 })
let ro = null
onMounted(() => {
  ro = new ResizeObserver(([e]) => { size.value = { w: Math.max(100, e.contentRect.width), h: Math.max(80, e.contentRect.height) } })
  ro.observe(wrap.value)
  schedule()
})
onBeforeUnmount(() => { ro?.disconnect(); cancelAnimationFrame(raf) })

const visible = computed(() => props.traces.filter((t) => !t.hidden))
const UNITS = ['V', 'A', 'W']
const lanes = computed(() => UNITS.filter((u) => visible.value.some((t) => t.unit === u)).map((unit) => {
  const ts = visible.value.filter((t) => t.unit === unit)
  let lo = Infinity, hi = -Infinity
  for (const t of ts) {
    for (const v of t.trace.y) { if (v < lo) lo = v; if (v > hi) hi = v }
    if (showOverlay.value && t.overlay) for (const v of t.overlay.y) { if (v < lo) lo = v; if (v > hi) hi = v }
  }
  if (!(hi - lo > 1e-12)) { const m = Math.max(1e-3, Math.abs(hi) * 0.1); hi += m; lo -= m }
  const pad = (hi - lo) * 0.06
  return { unit, traces: ts, lo: lo - pad, hi: hi + pad }
}))

const M = { l: 58, r: 26, t: 6, b: 18 }
const xOf = (t) => M.l + (t - view.value[0]) / (view.value[1] - view.value[0]) * (size.value.w - M.l - M.r)
const tOf = (x) => view.value[0] + (x - M.l) / (size.value.w - M.l - M.r) * (view.value[1] - view.value[0])

let raf = 0
// One draw per frame, and a queued draw is never cancelled. Cancelling and re-requesting starved the scope
// while playback ran: the playback's own frame callback moves cursorT, whose watcher cancelled the draw
// already queued for that same frame, every frame, so the canvas never painted until playback paused.
function schedule() {
  if (raf) return
  raf = requestAnimationFrame(() => { raf = 0; draw() })
}
watch([() => props.traces, () => props.cursorT, view, size, cursorsOn, cur, showOverlay, tiles], schedule, { deep: true })

// significant digits that tell adjacent ticks apart (a tall lane has fine ticks: 13.40 / 13.42 V, not 13.4 / 13.4)
function tickDigits(ticks) {
  if (ticks.length < 2) return 3
  const step = Math.abs(ticks[1] - ticks[0]), big = Math.max(...ticks.map(Math.abs))
  return big > 0 && step > 0 ? Math.min(6, Math.max(3, Math.floor(Math.log10(big)) - Math.floor(Math.log10(step)) + 1)) : 3
}
function css(name, dflt) { const v = canvas.value ? getComputedStyle(canvas.value).getPropertyValue(name).trim() : ''; return v || dflt }
function draw() {
  const c = canvas.value
  if (!c) return
  const dpr = window.devicePixelRatio || 1
  const { w, h } = size.value
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr) }
  const g = c.getContext('2d')
  g.setTransform(dpr, 0, 0, dpr, 0, 0)
  g.clearRect(0, 0, w, h)
  const grid = css('--kh-line', '#3a2e1b'), ink = css('--kh-ink-dim', '#8f7f60'), hiInk = css('--kh-amber-hi', '#ffce85')
  g.font = '10px ui-monospace, monospace'
  const L = lanes.value
  const plotW = w - M.l - M.r
  const laneH = L.length ? (h - M.t - M.b) / L.length : h - M.t - M.b
  const [t0, t1] = view.value
  // time grid + labels
  const tt = niceTicks(t0, t1, Math.max(2, Math.floor(plotW / 90)))
  const td = tickDigits(tt)
  g.strokeStyle = grid; g.lineWidth = 1; g.fillStyle = ink; g.textAlign = 'center'; g.textBaseline = 'top'
  for (const t of tt) {
    const x = Math.round(xOf(t)) + 0.5
    g.beginPath(); g.moveTo(x, M.t); g.lineTo(x, h - M.b); g.stroke()
    g.fillText(si(t, 's', td), x, h - M.b + 3)
  }
  // period boundaries when tiled
  g.setLineDash([2, 3]); g.strokeStyle = ink
  for (let k = 1; k < tiles.value; k++) { const x = Math.round(xOf(k * props.period)) + 0.5; if (x > M.l && x < w - M.r) { g.beginPath(); g.moveTo(x, M.t); g.lineTo(x, h - M.b); g.stroke() } }
  g.setLineDash([])
  L.forEach((lane, li) => {
    const y0 = M.t + li * laneH, y1 = y0 + laneH
    const yOf = (v) => y1 - 3 - (v - lane.lo) / (lane.hi - lane.lo) * (laneH - 6)
    g.strokeStyle = grid; g.strokeRect(M.l + 0.5, Math.round(y0) + 0.5, plotW, Math.round(laneH) - 1)
    g.textAlign = 'right'; g.textBaseline = 'middle'; g.fillStyle = ink
    const yt = niceTicks(lane.lo, lane.hi, Math.max(2, Math.floor(laneH / 70)))   // ~one gridline per 70 px, at any height
    const yd = tickDigits(yt)
    for (const v of yt) {
      const y = Math.round(yOf(v)) + 0.5
      if (y < y0 + 4 || y > y1 - 4) continue
      g.strokeStyle = grid; g.beginPath(); g.moveTo(M.l, y); g.lineTo(w - M.r, y); g.stroke()
      g.fillText(si(v, lane.unit, yd), M.l - 4, y)
    }
    g.save(); g.beginPath(); g.rect(M.l, y0, plotW, laneH); g.clip()
    const cols = Math.max(1, Math.round(plotW))
    for (const tr of lane.traces) {
      const paths = [[tr.trace, []]]
      if (showOverlay.value && tr.overlay) paths.push([tr.overlay, [5, 4]])
      for (const [data, dash] of paths) {
        const { lo, hi } = decimateMinMax(data, t0, t1, cols)
        g.setLineDash(dash); g.strokeStyle = tr.color; g.lineWidth = dash.length ? 1.2 : 1.5
        g.beginPath()
        for (let k = 0; k < cols; k++) {
          const x = M.l + k + 0.5
          if (k === 0) g.moveTo(x, yOf(hi[k])); else g.lineTo(x, yOf(hi[k]))
          if (hi[k] !== lo[k]) g.lineTo(x, yOf(lo[k]))
        }
        g.stroke()
      }
      g.setLineDash([])
    }
    g.restore()
  })
  // playback cursor in every period shown
  g.strokeStyle = hiInk; g.lineWidth = 1
  for (let k = Math.floor(t0 / props.period); k * props.period <= t1; k++) {
    const t = k * props.period + props.cursorT
    if (t < t0 || t > t1) continue
    const x = Math.round(xOf(t)) + 0.5
    g.beginPath(); g.moveTo(x, M.t); g.lineTo(x, h - M.b); g.stroke()
  }
  if (cursorsOn.value) {
    for (const [k, name] of [['a', 'A'], ['b', 'B']]) {
      const t = cur.value[k]
      if (t < t0 || t > t1) continue
      const x = Math.round(xOf(t)) + 0.5
      g.setLineDash([4, 3]); g.strokeStyle = '#e0e0e0'
      g.beginPath(); g.moveTo(x, M.t); g.lineTo(x, h - M.b); g.stroke(); g.setLineDash([])
      g.fillStyle = '#e0e0e0'; g.textAlign = 'left'; g.textBaseline = 'top'; g.fillText(name, x + 3, M.t + 2)
    }
  }
}

// ── interaction ──
function clampView(a, b) {
  const minW = props.period / 400
  if (b - a < minW) { const m = (a + b) / 2; a = m - minW / 2; b = m + minW / 2 }
  const w = b - a
  if (w >= span.value) return [0, span.value]
  if (a < 0) { a = 0; b = w }
  if (b > span.value) { b = span.value; a = b - w }
  return [a, b]
}
function onWheel(ev) {
  ev.preventDefault()
  const rect = canvas.value.getBoundingClientRect()
  const tm = tOf(ev.clientX - rect.left)
  const f = ev.deltaY > 0 ? 1.25 : 0.8
  const [a, b] = view.value
  view.value = clampView(tm - (tm - a) * f, tm + (b - tm) * f)
}
let drag = null
function onDown(ev) {
  const rect = canvas.value.getBoundingClientRect()
  const x = ev.clientX - rect.left
  if (cursorsOn.value) {
    for (const k of ['a', 'b']) if (Math.abs(xOf(cur.value[k]) - x) < 6) { drag = { kind: k }; canvas.value.setPointerCapture(ev.pointerId); return }
  }
  drag = { kind: 'pan', x0: x, v: [...view.value] }
  canvas.value.setPointerCapture(ev.pointerId)
}
function onMove(ev) {
  if (!drag) return
  const rect = canvas.value.getBoundingClientRect()
  const x = ev.clientX - rect.left
  if (drag.kind === 'pan') {
    const dt = (x - drag.x0) / (size.value.w - M.l - M.r) * (drag.v[1] - drag.v[0])
    view.value = clampView(drag.v[0] - dt, drag.v[1] - dt)
  } else {
    cur.value = { ...cur.value, [drag.kind]: Math.max(0, Math.min(span.value, tOf(x))) }
  }
}
function onUp() { drag = null }

// ── chips, measurements ──
const fmtV = (v, u) => si(v, u)
const chips = computed(() => props.traces.map((t) => ({ ...t, now: valueAt(t.trace, props.cursorT) })))
const meas = computed(() => props.traces.map((t) => ({
  id: t.id, label: t.label, unit: t.unit, color: t.color,
  s: signalStats(t.trace.y, t.trace.period),
  d: cursorsOn.value ? cursorDelta(t.trace, cur.value.a, cur.value.b) : null,
})))
const delta = computed(() => {
  const d = cur.value.b - cur.value.a
  return { dt: d, inv: d !== 0 ? 1 / Math.abs(d) : null }
})
const hasOverlay = computed(() => props.traces.some((t) => t.overlay))
nextTick(schedule)
</script>

<template>
  <div class="ls" data-testid="live-scope" :data-maximized="maximized ? '1' : '0'" :data-view="`${view[0]} ${view[1]}`">
    <div class="ls-bar">
      <div class="ls-chips">
        <span v-for="c in chips" :key="c.id" class="ls-chip" :class="{ off: c.hidden }" :style="{ '--c': c.color }"
              data-testid="live-chip" :data-id="c.id" :data-value="String(c.now)">
          <button class="ls-chip-main" @click="emit('toggle', c.id)" :title="c.hidden ? 'Show this trace' : 'Hide this trace'">
            <i class="ls-dot"></i>{{ c.label }} <b>{{ fmtV(c.now, c.unit) }}</b>
            <span v-if="c.overlay" class="ls-ana" title="dashed: the analytical solver's waveform of this winding as the design states it — its own sign convention and period, not re-aligned">+ana</span>
          </button>
          <button class="ls-x" @click="emit('remove', c.id)" :title="`Remove ${c.label}`" aria-label="Remove trace">✕</button>
        </span>
      </div>
      <div class="ls-ctl">
        <label>Periods
          <select v-model.number="tiles" class="fld-in" data-testid="live-tiles"><option v-for="n in [1, 2, 3, 4]" :key="n" :value="n">{{ n }}</option></select>
        </label>
        <label><input type="checkbox" v-model="cursorsOn" data-testid="live-cursors"> Cursors</label>
        <label v-if="hasOverlay"><input type="checkbox" v-model="showOverlay"> Analytical</label>
        <button class="ls-btn" @click="fit" title="Fit the time axis (or double-click the plot)">Fit</button>
        <button class="ls-btn" data-testid="live-scope-max" @click="emit('maximize')" :aria-pressed="maximized"
                :title="maximized ? 'Restore the drawing (Esc)' : 'Give the scope the whole Live sim area'">{{ maximized ? '✕ Restore' : '⛶ Enlarge' }}</button>
      </div>
    </div>
    <div ref="wrap" class="ls-canvas-wrap">
      <canvas ref="canvas" data-testid="live-scope-canvas" class="ls-canvas"
              @wheel="onWheel" @pointerdown="onDown" @pointermove="onMove" @pointerup="onUp" @pointercancel="onUp" @dblclick="fit"
              aria-label="Scope of the probed traces over the switching period"></canvas>
    </div>
    <div class="ls-meas-wrap">
      <table class="ls-meas">
        <thead>
          <tr>
            <th>Trace</th><th>min</th><th>max</th><th>mean</th><th>RMS</th><th>p-p</th><th>freq</th><th>duty</th>
            <th title="10 %→90 % of the p-p span, resolution T/128">rise</th><th title="90 %→10 %">fall</th><th title="p-p / |mean| of a DC-dominated trace">ripple</th>
            <th v-if="cursorsOn" :title="`Δt = ${si(delta.dt, 's')}, 1/Δt = ${si(delta.inv, 'Hz')}`">Δ (B−A) · Δt {{ si(delta.dt, 's') }} · 1/Δt {{ si(delta.inv, 'Hz') }}</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="m in meas" :key="m.id" data-testid="live-meas-row" :data-id="m.id">
            <td :style="{ color: m.color }">{{ m.label }}</td>
            <td>{{ si(m.s.min, m.unit) }}</td><td>{{ si(m.s.max, m.unit) }}</td><td data-k="mean">{{ si(m.s.mean, m.unit) }}</td>
            <td>{{ si(m.s.rms, m.unit) }}</td><td>{{ si(m.s.pp, m.unit) }}</td>
            <td :title="m.s.why.freq">{{ si(m.s.freq, 'Hz') }}</td><td :title="m.s.why.duty">{{ pct(m.s.duty) }}</td>
            <td :title="m.s.why.rise">{{ si(m.s.rise, 's') }}</td><td :title="m.s.why.fall">{{ si(m.s.fall, 's') }}</td>
            <td :title="m.s.why.rippleRel">{{ pct(m.s.rippleRel, 2) }}</td>
            <td v-if="cursorsOn" data-k="dv">{{ si(m.d.dv, m.unit) }}</td>
          </tr>
        </tbody>
      </table>
    </div>
  </div>
</template>

<style scoped>
.ls { display: flex; flex-direction: column; min-height: 0; height: 100%; gap: 0.25rem; }
.ls-bar { display: flex; flex-wrap: wrap; gap: 0.3rem 0.8rem; align-items: center; justify-content: space-between; flex: 0 0 auto; }
.ls-chips { display: flex; flex-wrap: wrap; gap: 0.3rem; }
.ls-chip { display: inline-flex; align-items: center; border: 1px solid var(--c); border-radius: 4px; font-size: 0.72rem; }
.ls-chip.off { opacity: 0.45; }
.ls-chip button { background: none; border: 0; color: var(--kh-ink); cursor: pointer; font: inherit; padding: 0.1rem 0.35rem; }
.ls-chip-main b { font-variant-numeric: tabular-nums; color: var(--c); font-weight: 600; }
.ls-dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; background: var(--c); margin-right: 0.3rem; }
.ls-ana { font-size: 0.62rem; color: var(--kh-ink-dim); margin-left: 0.2rem; }
.ls-x { border-left: 1px solid var(--c) !important; color: var(--kh-ink-dim) !important; }
.ls-ctl { display: flex; gap: 0.6rem; align-items: center; font-size: 0.74rem; color: var(--kh-amber-deep); }
.ls-ctl .fld-in { width: auto; padding: 0 0.2rem; font-size: 0.72rem; height: auto; min-height: 0; }
.ls-btn { font-size: 0.72rem; cursor: pointer; color: var(--kh-amber); background: transparent; border: 1px solid var(--kh-amber-deep); border-radius: 4px; padding: 0.05rem 0.45rem; }
.ls-canvas-wrap { flex: 1; min-height: 90px; position: relative; border: 1px solid var(--kh-line-soft); border-radius: 4px; background: var(--kh-frame-bg); }
.ls-canvas { position: absolute; inset: 0; width: 100%; height: 100%; cursor: grab; touch-action: none; }
.ls-meas-wrap { flex: 0 0 auto; max-height: 6.2em; overflow: auto; }
.ls-meas { border-collapse: collapse; font-size: 0.7rem; width: 100%; font-variant-numeric: tabular-nums; }
.ls-meas th, .ls-meas td { padding: 0.05rem 0.4rem; text-align: right; white-space: nowrap; border-bottom: 1px solid var(--kh-line-soft); }
.ls-meas th:first-child, .ls-meas td:first-child { text-align: left; }
.ls-meas th { color: var(--kh-amber-deep); font-weight: normal; }
</style>
