<script setup>
// Live-sim side panels (ABT #2724): converter summary, sortable parts table with rating margins, and the
// energy ledger — all computed in liveSchematic.js over the run's one switching period. A value the data
// does not carry prints "—" with the reason as its tooltip, never 0.
//
// e2e hooks: [data-testid=live-summary] with data-eff / data-residual-rel; parts rows
// [data-testid=live-part-row][data-id] with data-v / data-i / data-p (period means, "" = no data);
// [data-testid=live-ledger] with data-total / data-total-rel.
import { computed, ref } from 'vue'
import { si, pct } from '../units.js'

const props = defineProps({
  summary: { type: Object, default: null },
  parts: { type: Array, default: () => [] },
  ledger: { type: Object, default: null },
  error: { type: String, default: null },
  selectedRef: { type: String, default: null },
  hoverRef: { type: String, default: null },
  instant: { type: Function, default: null },     // (row) -> { V, I, P } at the playback instant
  tInstant: { type: Number, default: null },
  derating: { type: Number, default: null },
  scopeTab: { type: Boolean, default: false },   // the parent docks the scope here (slot "scope")
})
const emit = defineEmits(['select', 'hover'])
const tab = defineModel('tab', { type: String, default: 'summary' })
const TABS = computed(() => [...(props.scopeTab ? [['scope', 'Scope']] : []), ['summary', 'Summary'], ['parts', 'Parts'], ['ledger', 'Energy']])

// ── parts table ──
const sortKey = ref('p'), sortDir = ref(-1)
const COLS = [
  ['ref', 'Part'], ['p', 'P mean'], ['mv', 'V margin'], ['mi', 'I/P margin'],
  ['vMean', 'V mean'], ['vRms', 'V RMS'], ['vPeak', 'V pk'], ['iMean', 'I mean'], ['iRms', 'I RMS'], ['iPeak', 'I pk'],
]
const val = (r, k) => ({
  ref: r.id, vMean: r.vs?.mean, vRms: r.vs?.rms, vPeak: r.vs?.peak, iMean: r.is?.mean, iRms: r.is?.rms, iPeak: r.is?.peak,
  p: r.pMean, mv: r.ratings.v?.ratio, mi: r.ratings.i?.ratio,
})[k]
function sortBy(k) { if (sortKey.value === k) sortDir.value = -sortDir.value; else { sortKey.value = k; sortDir.value = k === 'ref' ? 1 : -1 } }
const rows = computed(() => {
  const k = sortKey.value, d = sortDir.value
  return [...props.parts].sort((a, b) => {
    const x = val(a, k), y = val(b, k)
    if (k === 'ref') return d * String(x).localeCompare(String(y))
    const ax = x === null || x === undefined ? -Infinity : (k === 'p' ? Math.abs(x) : x)
    const ay = y === null || y === undefined ? -Infinity : (k === 'p' ? Math.abs(y) : y)
    return d * (ax - ay)
  })
})
const marginTip = (m, kind) => {
  if (!m) return kind
  if (m.ratio === null) return m.why
  return `${m.basis} ${si(m.stress, m.unit)} / rated ${si(m.rated, m.unit)}`
}
const num = (x) => (x === null || x === undefined ? '' : String(x))
const instantRow = computed(() => {
  if (!props.instant || !props.selectedRef) return null
  return props.parts.filter((r) => r.ref === props.selectedRef).map((r) => ({ id: r.id, ...props.instant(r) }))
})
const ledgerMax = computed(() => Math.max(1e-12, ...(props.ledger?.entries ?? []).map((e) => Math.abs(e.P))))
</script>

<template>
  <div class="lp">
    <div class="lp-tabs" role="tablist">
      <button v-for="[k, l] in TABS" :key="k" role="tab" :aria-selected="tab === k" :class="{ on: tab === k }"
              :data-testid="`live-tab-${k}`" @click="tab = k">{{ l }}</button>
    </div>
    <div v-if="tab === 'scope' && scopeTab" class="lp-body lp-scope"><slot name="scope" /></div>
    <div v-else-if="error" class="lp-err" role="alert">Panels unavailable: {{ error }}</div>

    <!-- summary -->
    <div v-else-if="tab === 'summary' && summary" class="lp-body" data-testid="live-summary"
         :data-eff="num(summary.eff)" :data-residual-rel="num(summary.residualRel)">
      <table class="lp-kv">
        <tbody>
          <tr><th>Topology</th><td>{{ summary.topology }}</td></tr>
          <tr><th>f<sub>sw</sub> (simulated period)</th><td>{{ si(summary.fsw, 'Hz') }}
            <span class="lp-dim" :title="summary.fswDesign === null ? 'the design carries no switching frequency' : ''">design {{ si(summary.fswDesign, 'Hz') }}</span></td></tr>
          <tr v-for="s in summary.switches" :key="s.ref">
            <th>{{ s.ref }} duty / phase</th>
            <td :title="s.duty === null ? 'its V_DS does not switch in the period' : 'on = V_DS below 10 % of its span; phase = turn-on vs the first switch'">
              {{ pct(s.duty) }} · {{ s.phaseDeg === null ? '—' : s.phaseDeg.toFixed(0) + '°' }}</td>
          </tr>
          <tr><th>V<sub>in</sub> mean</th><td :title="summary.why.vin">{{ si(summary.vin, 'V') }}</td></tr>
          <tr><th>I<sub>in</sub> mean</th><td :title="summary.why.iin">{{ si(summary.iin, 'A') }}</td></tr>
          <template v-for="o in summary.outputs" :key="o.name">
            <tr><th>{{ o.name }} mean · ripple p-p</th><td :title="o.why">{{ si(o.vMean, 'V') }} · {{ si(o.vPp, 'V') }}</td></tr>
            <tr><th>{{ o.name }} I mean · P</th><td :title="o.why">{{ si(o.iMean, 'A') }} · {{ si(o.P, 'W') }}</td></tr>
          </template>
          <tr><th>P<sub>in</sub> · P<sub>out</sub></th><td>{{ si(summary.Pin, 'W') }} · <span :title="summary.why.pout">{{ si(summary.Pout, 'W') }}</span></td></tr>
          <tr class="lp-key"><th>Efficiency</th><td :title="summary.why.eff ?? 'Pout / Pin of the simulated period'">{{ pct(summary.eff, 2) }}</td></tr>
          <tr><th title="switches, diodes, resistors: mean power absorbed">Dissipated in parts</th><td>{{ si(summary.Pdiss, 'W') }}</td></tr>
          <tr v-if="summary.Paids !== 0" data-testid="live-aids"><th title="convergence snubbers of the ideal-switch deck: not board parts, but their dissipation is in Pin">· of which numerical aids</th>
            <td>{{ si(summary.Paids, 'W') }} <span class="lp-dim">({{ pct(summary.Pin ? summary.Paids / summary.Pin : null, 1) }} of P<sub>in</sub>)</span></td></tr>
          <tr :class="{ 'lp-warnrow': summary.steady === false }" data-testid="live-stored" :data-steady="String(summary.steady)">
            <th title="net power into capacitors and windings: ~0 for ideal parts in steady state; a real magnetic's or capacitor's own loss shows here too">Into storage (C, L)</th>
            <td :title="summary.steady ? 'the engine found the period steady (charge balance, winding currents and outputs settled)' : summary.why.steady">
              {{ si(summary.Pstored, 'W') }}<span v-if="summary.steady === false"> · not steady state</span></td></tr>
          <tr><th title="Pin − ΣPout − ΣP(parts): what the books do not account for">Power-balance residual</th>
            <td :title="summary.why.residual">{{ si(summary.residual, 'W') }} <span class="lp-dim">({{ pct(summary.residualRel, 3) }} of P<sub>in</sub>)</span></td></tr>
        </tbody>
      </table>
      <div class="lp-note">Means over one switching period of the ngspice run ({{ si(summary.T, 's') }}).</div>
    </div>

    <!-- parts -->
    <div v-else-if="tab === 'parts'" class="lp-body lp-scroll">
      <table class="lp-parts">
        <thead>
          <tr>
            <th v-for="[k, l] in COLS" :key="k" @click="sortBy(k)" :class="{ sorted: sortKey === k }"
                :aria-sort="sortKey === k ? (sortDir > 0 ? 'ascending' : 'descending') : 'none'">{{ l }}{{ sortKey === k ? (sortDir > 0 ? ' ▲' : ' ▼') : '' }}</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="r in rows" :key="r.id" data-testid="live-part-row" :data-id="r.id" :data-ref="r.ref"
              :data-v="num(r.vs?.mean)" :data-i="num(r.is?.mean)" :data-p="num(r.pMean)"
              :class="{ sel: r.ref === selectedRef, hl: r.ref === hoverRef }"
              @click="emit('select', r.ref)" @mouseenter="emit('hover', r.ref)" @mouseleave="emit('hover', null)">
            <td :title="r.note ?? r.kind">{{ r.id.replace('|', ' · ') }}<span v-if="r.note" class="lp-dim"> ({{ r.note }})</span></td>
            <td :title="r.why.P">{{ si(r.pMean, 'W') }}</td>
            <td :class="r.ratings.v?.level" :title="marginTip(r.ratings.v, r.ratings.why ?? 'no voltage rating for this kind')">{{ pct(r.ratings.v?.ratio, 0) }}</td>
            <td :class="r.ratings.i?.level" :title="marginTip(r.ratings.i, r.ratings.why ?? 'no current/power rating for this kind')">{{ pct(r.ratings.i?.ratio, 0) }}</td>
            <td :title="r.why.V">{{ si(r.vs?.mean, 'V') }}</td><td :title="r.why.V">{{ si(r.vs?.rms, 'V') }}</td><td :title="r.why.V">{{ si(r.vs?.peak, 'V') }}</td>
            <td :title="r.why.I">{{ si(r.is?.mean, 'A') }}</td><td :title="r.why.I">{{ si(r.is?.rms, 'A') }}</td><td :title="r.why.I">{{ si(r.is?.peak, 'A') }}</td>
          </tr>
        </tbody>
      </table>
      <div class="lp-note">
        Margin = stress / rating (V: peak; MOSFET I: RMS; diode I: mean; resistor: mean P). Red above the rating,
        amber above the design's derating <span v-if="derating">({{ pct(derating, 0) }})</span><span v-else title="the design carries no derating factor">(none in the design)</span>.
        P &gt; 0 = absorbed. Click a row to select the part on the drawing.
      </div>
      <div v-if="instantRow?.length" class="lp-note lp-inst">At {{ si(tInstant, 's') }}:
        <span v-for="r in instantRow" :key="r.id"> {{ r.id.replace('|', ' · ') }} V {{ si(r.V, 'V') }}, I {{ si(r.I, 'A') }}, P {{ si(r.P, 'W') }};</span>
      </div>
    </div>

    <!-- energy ledger -->
    <div v-else-if="tab === 'ledger' && ledger" class="lp-body lp-scroll" data-testid="live-ledger"
         :data-total="num(ledger.total)" :data-total-rel="num(ledger.totalRel)">
      <table class="lp-ledger">
        <tbody>
          <tr v-for="e in ledger.entries" :key="e.name" :class="{ sel: e.name === selectedRef }" @click="emit('select', e.name)">
            <td>{{ e.name }}<span v-if="e.note" class="lp-dim"> ({{ e.note }})</span></td>
            <td class="lp-bar-cell"><div class="lp-bar" :class="e.P >= 0 ? 'src' : 'sink'"
                 :style="{ width: (Math.abs(e.P) / ledgerMax * 100).toFixed(1) + '%' }"></div></td>
            <td>{{ si(e.P, 'W') }}</td>
          </tr>
          <tr class="lp-total"><td>Total = residual</td><td></td>
            <td :title="ledger.complete ? 'should be ≈ 0: energy delivered = energy absorbed' : 'some part has no power trace: the total is incomplete'">
              {{ si(ledger.total, 'W') }} <span class="lp-dim">({{ pct(ledger.totalRel, 3) }})</span></td></tr>
        </tbody>
      </table>
      <div class="lp-note">Average power over the period, positive = delivered into the circuit (the source), negative = taken out (the load, every loss; a magnetic summed over its windings).</div>
    </div>
  </div>
</template>

<style scoped>
.lp { display: flex; flex-direction: column; min-height: 0; height: 100%; font-size: 0.74rem; }
.lp-tabs { display: flex; gap: 0.2rem; flex: 0 0 auto; margin-bottom: 0.3rem; }
.lp-tabs button { font-size: 0.72rem; letter-spacing: 0.06em; cursor: pointer; color: var(--kh-amber-deep); background: transparent;
  border: 1px solid var(--kh-line); border-radius: 4px; padding: 0.15rem 0.55rem; }
.lp-tabs button.on { color: var(--kh-amber); border-color: var(--kh-amber-deep); background: rgba(var(--kh-amber-rgb), 0.08); }
.lp-body { min-height: 0; flex: 1; }
.lp-scroll { overflow: auto; }
.lp-scope { display: flex; flex-direction: column; }
.lp-kv { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; }
.lp-kv th { text-align: left; font-weight: normal; color: var(--kh-amber-deep); padding: 0.08rem 0.4rem 0.08rem 0; white-space: nowrap; }
.lp-kv td { text-align: right; padding: 0.08rem 0; }
.lp-key td, .lp-key th { color: var(--kh-amber-hi); font-weight: 600; }
.lp-dim { color: var(--kh-ink-dim); font-size: 0.68rem; }
.lp-note { margin-top: 0.35rem; color: var(--kh-ink-dim); font-size: 0.68rem; }
.lp-inst { color: var(--kh-ink); }
.lp-parts, .lp-ledger { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; }
.lp-parts th { position: sticky; top: 0; background: var(--kh-panel); color: var(--kh-amber-deep); font-weight: normal; cursor: pointer; white-space: nowrap; padding: 0.1rem 0.3rem; text-align: right; }
.lp-parts th:first-child, .lp-parts td:first-child { text-align: left; }
.lp-parts th.sorted { color: var(--kh-amber); }
.lp-parts td, .lp-ledger td { padding: 0.06rem 0.25rem; text-align: right; white-space: nowrap; border-bottom: 1px solid var(--kh-line-soft); }
.lp-parts tr, .lp-ledger tr { cursor: pointer; }
.lp-parts tr.hl td, .lp-ledger tr.hl td { background: rgba(var(--kh-amber-rgb), 0.07); }
.lp-parts tr.sel td, .lp-ledger tr.sel td { background: rgba(var(--kh-amber-rgb), 0.16); }
td.warn { color: var(--kh-warn); font-weight: 600; }
td.bad { color: var(--kh-fault); font-weight: 700; }
.lp-ledger td:first-child { text-align: left; }
.lp-bar-cell { width: 40%; }
.lp-bar { height: 7px; border-radius: 2px; }
.lp-bar.src { background: var(--kh-ok); }
.lp-bar.sink { background: var(--kh-fault); opacity: 0.8; }
.lp-total td { font-weight: 600; color: var(--kh-amber-hi); border-top: 1px solid var(--kh-line); }
.lp-err { color: var(--kh-error-text); }
.lp-warnrow th, .lp-warnrow td { color: var(--kh-warn); }
</style>
