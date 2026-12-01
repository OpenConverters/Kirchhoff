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
import { computed, nextTick, onBeforeUnmount, ref, watch } from 'vue'
import { renderForAudit } from '../ciasSchematic.js'
import { buildLiveModel, voltageColor, sampleAt, mean, LEGEND_TICKS, V_MIN, V_MAX } from '../liveSchematic.js'

const props = defineProps({
  topology: { type: String, required: true },
  tas: { type: Object, default: null },
  waves: { type: Object, default: null },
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
  paint(0)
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
const hoverRef = ref(null)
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
      Pavg: r.P ? mean(r.P) : null,
    })),
  }
})

// ── probes + scope ──
const probes = ref([])            // node names
const PROBE_COLORS = ['#4fc3f7', '#ffb74d', '#ba68c8', '#81c784']
function onClick(ev) {
  const p = ev.target.closest?.('path.sch-wire')
  if (!p || p.dataset.wire === undefined) return
  const w = model.value?.wires[Number(p.dataset.wire)]
  if (!w || w.node === null || !w.voltage) return
  if (probes.value.includes(w.node)) return
  probes.value = [...probes.value, w.node].slice(-PROBE_COLORS.length)
}
function unprobe(n) { probes.value = probes.value.filter((x) => x !== n) }
const SCOPE_W = 600, SCOPE_H = 80
const scope = computed(() => {
  const m = model.value
  if (!m || !probes.value.length) return null
  const traces = probes.value.map((n) => ({ node: n, data: m.nodes[n] }))
  let lo = Infinity, hi = -Infinity
  for (const t of traces) for (const v of t.data) { lo = Math.min(lo, v); hi = Math.max(hi, v) }
  if (hi - lo < 1e-9) { hi += 1; lo -= 1 }
  const y = (v) => SCOPE_H - 6 - (v - lo) / (hi - lo) * (SCOPE_H - 12)
  const x = (i) => i / (m.N - 1) * SCOPE_W
  return {
    lo, hi, zeroY: lo < 0 && hi > 0 ? y(0) : null,
    traces: traces.map((t, k) => ({
      node: t.node, color: PROBE_COLORS[k],
      d: t.data.map((v, i) => `${i ? 'L' : 'M'}${x(i).toFixed(1)} ${y(v).toFixed(1)}`).join(' '),
      now: sampleAt(t.data, s.value),
    })),
  }
})
const cursorX = computed(() => (model.value ? (s.value / (model.value.N - 1)) * SCOPE_W : 0))

// ── legend ──
const legend = computed(() => {
  const n = 48
  const stops = (sign) => Array.from({ length: n + 1 }, (_, i) => {
    const v = sign * 10 ** (Math.log10(V_MIN) + i / n * (Math.log10(V_MAX) - Math.log10(V_MIN)))
    return `${voltageColor(v, palette.value)} ${(i / n * 100).toFixed(1)}%`
  }).join(', ')
  return { pos: `linear-gradient(90deg, ${stops(1)})`, neg: `linear-gradient(90deg, ${stops(-1)})`, zero: voltageColor(0, palette.value) }
})
// (re)build the DOM hooks whenever the drawing or the run changes — after every ref above exists
watch(built, async () => { s.value = 0; probes.value = []; await attach(); start() }, { immediate: true, flush: 'post' })

const tickPos = (v) => `${((Math.log10(v) + 3) / 6 * 100).toFixed(1)}%`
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
  <div class="live-sch" data-testid="live-schematic">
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
        <label class="live-fld">Dot speed
          <input data-testid="live-speed" type="range" min="-2" max="2" step="0.01" v-model.number="speedExp" aria-label="Current dot speed">
          <span class="live-num">{{ fmtX(speed) }}</span>
        </label>
        <label class="live-fld"><input type="checkbox" v-model="loop"> Loop period</label>
        <label class="live-fld">Palette
          <select class="fld-in" v-model="palette" data-testid="live-palette">
            <option value="log">Log scale</option>
            <option value="classic">Classic</option>
          </select>
        </label>
      </div>

      <div ref="frame" class="schematic-frame fit live-frame" :data-playing="playing ? '1' : '0'" v-html="built.svg"
           @mouseover="onOver" @focusin="onFocusIn" @click="onClick"></div>

      <div class="live-legend" aria-hidden="true">
        <div class="live-bar-row"><span class="live-bar-lbl">+V</span><div class="live-bar" :style="{ background: legend.pos }"></div></div>
        <div class="live-bar-row"><span class="live-bar-lbl">−V</span><div class="live-bar" :style="{ background: legend.neg }"></div></div>
        <div class="live-bar-row"><span class="live-bar-lbl"></span>
          <div class="live-ticks"><span v-for="[v, l] in LEGEND_TICKS" :key="l" :style="{ left: tickPos(v), transform: v >= V_MAX ? 'translateX(-100%)' : v <= V_MIN ? 'none' : 'translateX(-50%)' }">{{ l }}</span></div>
        </div>
        <div class="live-legend-note">
          <span class="live-swatch" :style="{ background: legend.zero }"></span> |V| &lt; 1 mV
          <span class="live-swatch nodata"></span> no data
          · dots: current direction, speed ∝ I, size ∝ √|I| (reference {{ si(model.iRef, 'A') }})
        </div>
      </div>

      <div class="live-readout" aria-live="polite" data-testid="live-readout">
        <template v-if="readout">
          <b>{{ readout.ref }}</b> at {{ si(tNow, 's') }}:
          <span v-if="!readout.rows.length">no data in the run for this part</span>
          <span v-for="r in readout.rows" :key="r.label" class="live-row">
            {{ r.label }}: V {{ si(r.V, 'V') }} · I {{ si(r.I, 'A') }} · P {{ si(r.P, 'W') }} (period mean {{ si(r.Pavg, 'W') }})
          </span>
        </template>
        <span v-else>Hover or tab to a part for V, I, P. Click a wire to probe its node.</span>
      </div>

      <div v-if="scope" class="live-scope">
        <div class="live-probes">
          <button v-for="t in scope.traces" :key="t.node" class="live-probe" :style="{ borderColor: t.color, color: t.color }"
                  @click="unprobe(t.node)" :title="`Remove probe ${t.node}`">{{ t.node }}: {{ si(t.now, 'V') }} ✕</button>
          <span class="live-num">{{ si(scope.lo, 'V') }} … {{ si(scope.hi, 'V') }}</span>
        </div>
        <svg :viewBox="`0 0 ${SCOPE_W} ${SCOPE_H}`" preserveAspectRatio="none" class="live-scope-svg" data-testid="live-scope">
          <line v-if="scope.zeroY !== null" x1="0" :x2="SCOPE_W" :y1="scope.zeroY" :y2="scope.zeroY" class="live-zero" />
          <path v-for="t in scope.traces" :key="t.node" :d="t.d" :stroke="t.color" fill="none" stroke-width="1.5" vector-effect="non-scaling-stroke" />
          <line :x1="cursorX" :x2="cursorX" y1="0" :y2="SCOPE_H" class="live-cursor" />
        </svg>
      </div>

      <div class="sch-caption">
        ngspice transient of this design, one switching period replayed ({{ coverage.v }}/{{ coverage.wires }} wires with a voltage,
        {{ coverage.i }}/{{ coverage.edges }} segments with a current).
        <span v-if="wireMismatch" class="live-warn">{{ wireMismatch }}</span>
      </div>
      <details v-if="model.gaps.length" class="live-gaps" data-testid="live-gaps">
        <summary>{{ model.gaps.length }} part(s) of the drawing without simulated data</summary>
        <ul><li v-for="g in model.gaps" :key="g">{{ g }}</li></ul>
      </details>
    </template>
    <slot v-else name="empty" />
  </div>
</template>

<style scoped>
.live-sch { display: flex; flex-direction: column; gap: 0.4rem; flex: 1; min-height: 0; }
.live-sch > :not(.live-frame) { flex: 0 0 auto; }
.live-toolbar { display: flex; flex-wrap: wrap; align-items: center; gap: 0.4rem 0.9rem; }
.live-fld { display: inline-flex; align-items: center; gap: 0.35rem; font-size: 0.78rem; color: var(--kh-amber-deep); }
.live-fld input[type=range] { width: 110px; }
.live-fld .fld-in { width: auto; }
.live-num { font-variant-numeric: tabular-nums; min-width: 4.5em; color: var(--kh-text, inherit); }
.live-btn, .live-probe {
  font-family: var(--kh-disp); font-size: 0.74rem; letter-spacing: 0.06em; cursor: pointer;
  color: var(--kh-amber); background: rgba(var(--kh-amber-rgb), 0.06);
  border: 1px solid var(--kh-amber-deep); border-radius: 4px; padding: 0.2rem 0.55rem;
}
.live-probe { background: transparent; }
.live-frame { min-height: 180px; }
.live-frame :deep(path.sch-wire) { stroke-width: 2.2; pointer-events: stroke; cursor: crosshair; transition: none; }
.live-frame :deep(path.sch-wire.live-nodata) { stroke: #777 !important; stroke-dasharray: 4 3; }
.live-frame :deep(.live-dot-layer) { pointer-events: none; }
.live-frame :deep(.live-dots circle) { fill: #ffe082; stroke: #3e2723; stroke-width: 0.5; }
.live-legend { font-size: 0.7rem; }
.live-bar-row { display: flex; align-items: center; gap: 0.4rem; }
.live-bar-lbl { width: 1.6em; text-align: right; }
.live-bar { flex: 1; height: 5px; border-radius: 2px; }
.live-ticks { flex: 1; position: relative; height: 1.1em; }
.live-ticks span { position: absolute; white-space: nowrap; }
.live-legend-note { margin-top: 0.2rem; display: flex; align-items: center; gap: 0.35rem; flex-wrap: wrap; }
.live-swatch { display: inline-block; width: 18px; height: 6px; border-radius: 2px; }
.live-swatch.nodata { background: repeating-linear-gradient(90deg, #777 0 4px, transparent 4px 7px); }
.live-readout { font-size: 0.8rem; min-height: 1.4em; }
.live-row { margin-left: 0.6rem; }
.live-scope-svg { width: 100%; height: 80px; display: block; border: 1px solid var(--kh-line-soft); border-radius: 4px; }
.live-probes { display: flex; flex-wrap: wrap; gap: 0.4rem; align-items: center; margin-bottom: 0.25rem; }
.live-zero { stroke: var(--kh-line-soft); stroke-dasharray: 3 3; }
.live-cursor { stroke: var(--kh-amber-hi, #fff); stroke-width: 1; vector-effect: non-scaling-stroke; }
.live-gaps { font-size: 0.75rem; }
.live-warn { color: #e57373; }
</style>
