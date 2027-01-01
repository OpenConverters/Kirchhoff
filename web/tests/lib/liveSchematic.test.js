// Live-sim panel maths (ABT #2724): measurements, power balance and the scope's decimation, checked
// against synthetic traces with hand-computed answers. Run: npm run test:unit
// (The same functions on real ngspice runs of buck / flyback / LLC: scripts/checkLiveSchematic.mjs.)
import { test } from 'node:test'
import assert from 'node:assert/strict'
import {
  resolveDim, signalStats, partsTable, converterSummary, energyLedger, valueAt, decimateMinMax, cursorDelta, niceTicks,
} from '../../src/liveSchematic.js'

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`)
const T = 1e-5

test('resolveDim: nominal, then (min+max)/2, then max, then min; null when absent', () => {
  assert.equal(resolveDim(5), 5)
  assert.equal(resolveDim({ nominal: 3, minimum: 1, maximum: 9 }), 3)
  assert.equal(resolveDim({ minimum: 2, maximum: 4 }), 3)
  assert.equal(resolveDim({ maximum: 4 }), 4)
  assert.equal(resolveDim({ minimum: 2 }), 2)
  assert.equal(resolveDim({}), null)
  assert.equal(resolveDim(undefined), null)
})

// 0/10 V square wave, 30 % high: samples 0..29 at 10, 30..99 at 0 (N = 100).
const square = Array.from({ length: 100 }, (_, k) => (k < 30 ? 10 : 0))
test('signalStats on a square wave: mean, RMS, p-p, frequency, duty, 10-90 % edges', () => {
  const s = signalStats(square, T)
  near(s.mean, 3, 1e-12, 'mean = 10·0.3')
  near(s.rms, Math.sqrt(30), 1e-12, 'RMS = √(100·0.3)')
  assert.equal(s.pp, 10); assert.equal(s.min, 0); assert.equal(s.max, 10); assert.equal(s.peak, 10)
  near(s.freq, 1e5, 1e-6, 'one rising edge per 10 µs period')
  // above the 5 V level: 29 whole segments + half of 29→30 + half of 99→0
  near(s.duty, 0.3, 1e-12, 'duty')
  // a one-sample edge 0→10: the 1 V and 9 V crossings are 0.8 sample apart; dt = 0.1 µs
  near(s.rise, 0.8e-7, 1e-18, 'rise 10-90 %')
  near(s.fall, 0.8e-7, 1e-18, 'fall 90-10 %')
  assert.equal(s.rippleRel, null, 'not DC-dominated: no relative ripple')
})

test('signalStats on a triangle: rise time = 80 % of the ramp', () => {
  // 0 → 10 over 50 samples, back to 0 over 50
  const tri = Array.from({ length: 100 }, (_, k) => (k <= 50 ? k / 5 : (100 - k) / 5))
  const s = signalStats(tri, T)
  near(s.rise, 40 * T / 100, 1e-15, 'rise: 1 V at sample 5 to 9 V at sample 45')
  near(s.fall, 40 * T / 100, 1e-15, 'fall')
  near(s.duty, 0.5, 1e-12, 'duty')
  near(s.freq, 1e5, 1e-6, 'freq')
})

test('signalStats on a DC rail with ripple: relative ripple, no edge on a flat trace', () => {
  const rail = Array.from({ length: 64 }, (_, k) => 12 + 0.06 * Math.sin(2 * Math.PI * k / 64))
  const s = signalStats(rail, T)
  near(s.mean, 12, 1e-12, 'mean')
  near(s.rippleRel, s.pp / 12, 1e-15, 'ripple/mean')
  const flat = signalStats(new Array(32).fill(5), T)
  assert.equal(flat.freq, null); assert.equal(flat.duty, null); assert.equal(flat.rise, null)
  assert.ok(flat.why.freq, 'a null comes with its reason')
})

// A synthetic buck run, 4 samples per period, hand-balanced:
//   Pin  = mean(48 V · [2,2,0,0] A)                         = 48 W
//   Q1   V_DS [0.5,0.5,49,49] · I_D [2,2,0,0]               → 0.5 W absorbed
//   D1   V_AK [-47.5,-47.5,1,1] · I_AK [0,0,2,2]            → 1 W absorbed
//   L1   V(sw) − V(out) = [23.5,23.5,-25,-25] · 2 A         → −1.5 W (gives back stored energy)
//   Pout = 24 V · 2 A                                       = 48 W
//   residual = 48 − 48 − (0.5 + 1 − 1.5)                   = 0 W
// The engine's periodStats (ABT #2732) of a sampled side: here the samples ARE the run, so the figures are their
// plain means (the hand-balance above is written in those).
const sideOf = (y) => {
  const mean = y.reduce((p, x) => p + x, 0) / y.length
  const min = Math.min(...y), max = Math.max(...y)
  return { min, max, mean, rms: Math.sqrt(y.reduce((p, x) => p + x * x, 0) / y.length), peak: Math.max(Math.abs(min), Math.abs(max)) }
}
const statsOf = (v, i) => ({
  ...(v ? { voltage: sideOf(v) } : {}), ...(i ? { current: sideOf(i) } : {}),
  ...(v && i ? { powerMean: v.reduce((p, x, k) => p + x * i[k], 0) / v.length } : {}),
})
// Add what the engine sends next to the drawn traces: periodStats per component and winding, railStats per rail.
function withEngineStats(w) {
  for (const c of w.components) c.periodStats = statsOf(c.voltage?.waveform?.data, c.current?.waveform?.data)
  const sch = w.schematic
  for (const x of sch.windings) {
    const a = sch.nodes[sch.pins[`${x.ref}|${x.start}`]], b = sch.nodes[sch.pins[`${x.ref}|${x.end}`]]
    x.periodStats = statsOf(a.map((y, k) => y - b[k]), x.current)
  }
  w.railStats = { input: statsOf(w.inputVoltage.data, w.inputCurrent.data),
    outputs: w.outputVoltages.map((ov, k) => statsOf(ov.data, w.outputCurrents[k].data)) }
  return w
}

function syntheticBuck() {
  const N = 4
  const time = [0, 1, 2, 3].map((k) => k * T / N)
  const wf = (data) => ({ waveform: { data, time } })
  return withEngineStats({
    referencePeriod: T,
    inputVoltage: { data: [48, 48, 48, 48] }, inputCurrent: { data: [2, 2, 0, 0] },
    outputVoltages: [{ data: [24, 24, 24, 24] }], outputCurrents: [{ data: [2, 2, 2, 2] }],
    components: [
      { ref: 'Q1', kind: 'mosfet', voltage: { label: 'V_DS', ...wf([0.5, 0.5, 49, 49]) }, current: wf([2, 2, 0, 0]) },
      { ref: 'D1', kind: 'diode', voltage: { label: 'V_AK', ...wf([-47.5, -47.5, 1, 1]) }, current: wf([0, 0, 2, 2]) },
    ],
    schematic: {
      time, ports: [{ direction: 'output', name: 'Vout', node: 'vout' }],
      pins: { 'L1|primary_start': 'sw', 'L1|primary_end': 'vout' },
      nodes: { sw: [47.5, 47.5, -1, -1], vout: [24, 24, 24, 24] },
      windings: [{ ref: 'L1', start: 'primary_start', end: 'primary_end', current: [2, 2, 2, 2] }],
    },
  })
}
const tas = { inputs: { designRequirements: { switchingFrequency: { nominal: 1e5 } } }, topology: { stages: [{ circuit: { components: [
  { name: 'Q1', data: { inputs: { designRequirements: { ratedDrainSourceVoltage: { nominal: 60 }, ratedContinuousDrainCurrent: { nominal: 1 } } } } },
  { name: 'D1', data: { inputs: { designRequirements: {} } } },
] } }] } }

test('parts table: V/I/P per part and winding, margins against the TAS ratings, reasons for the gaps', () => {
  const rows = partsTable({ waves: syntheticBuck(), tas, derating: 0.8 })
  const by = Object.fromEntries(rows.map((r) => [r.id, r]))
  near(by.Q1.pMean, 0.5, 1e-12, 'Q1 mean power')
  near(by.D1.pMean, 1, 1e-12, 'D1 mean power')
  near(by['L1|primary'].pMean, -1.5, 1e-12, 'L1 mean power')
  near(by.Q1.ratings.v.ratio, 49 / 60, 1e-12, 'Q1 V margin = peak/rated')
  assert.equal(by.Q1.ratings.v.level, 'warn', '0.817 > derating 0.8')
  near(by.Q1.ratings.i.ratio, Math.sqrt(2), 1e-12, 'Q1 I margin = RMS √2 A / 1 A')
  assert.equal(by.Q1.ratings.i.level, 'bad')
  assert.equal(by.D1.ratings.v.ratio, null, 'D1 has no rating in the design')
  assert.match(by.D1.ratings.v.why, /ratedReverseVoltage/)
  assert.match(by['L1|primary'].ratings.why, /no rating/)
})

test('summary + ledger: Pin, Pout, efficiency and a residual that the ledger reproduces', () => {
  const waves = syntheticBuck()
  const parts = partsTable({ waves, tas })
  const s = converterSummary({ waves, tas, topology: 'buck', parts })
  near(s.Pin, 48, 1e-12, 'Pin'); near(s.Pout, 48, 1e-12, 'Pout'); near(s.eff, 1, 1e-12, 'efficiency')
  near(s.residual, 0, 1e-12, 'residual = Pin − Pout − ΣP(parts)')
  near(s.fsw, 1e5, 1e-6, 'fsw from the period')
  near(s.Pdiss, 1.5, 1e-12, 'dissipated: Q1 0.5 + D1 1 W'); near(s.Pstored, -1.5, 1e-12, 'L1 gives back 1.5 W')
  // steady is the engine's verdict (ABT #2731), not the 1.5 W the parts' net power shows here
  assert.equal(s.steady, null, 'no engine steadyState in this payload: not judged')
  assert.ok(s.why.steady)
  assert.equal(converterSummary({ waves: { ...waves, steadyState: { storedFraction: 0 } }, tas, topology: 'buck', parts }).steady, true)
  near(s.switches[0].duty, 0.5, 1e-12, 'Q1 on half the period')
  const l = energyLedger({ summary: s, parts })
  near(l.total, s.residual, 1e-12, 'ledger total = residual')
  assert.equal(l.entries.find((e) => e.name === 'Q1').P, -0.5, 'a lossy part takes power out')
  // remove the diode: the books no longer balance by its 1 W, and the ledger shows it
  const w2 = syntheticBuck(); w2.components.pop()
  const p2 = partsTable({ waves: w2, tas })
  const s2 = converterSummary({ waves: w2, tas, topology: 'buck', parts: p2 })
  near(s2.residual, 1, 1e-12, 'a missing loss shows up as residual')
  // currents that alternate are read over two switching periods: the switching frequency is still one period's (ABT #4410)
  near(converterSummary({ waves: { ...waves, switchingPeriods: 2 }, tas, topology: 'buck', parts }).fsw, 2 * s.fsw, 1e-6, 'fsw over two alternating periods')
})

test('parts table and summary read the engine periodStats, not the drawn grid (ABT #2732)', () => {
  // the grid of an RC whose 14 ns edge falls between samples: one sample carries the whole edge
  const waves = syntheticBuck()
  const q = waves.components[0]
  q.periodStats = { ...q.periodStats, powerMean: 0.25, voltage: { ...q.periodStats.voltage, peak: 55 } }
  waves.railStats.input.powerMean = 47.75
  const rows = partsTable({ waves, tas })
  const Q1 = rows.find((r) => r.id === 'Q1')
  near(Q1.pMean, 0.25, 1e-12, 'mean power from periodStats')
  near(Q1.ratings.v.ratio, 55 / 60, 1e-12, 'V margin from the raw peak')
  const s = converterSummary({ waves, tas, topology: 'buck', parts: rows })
  near(s.Pin, 47.75, 1e-12, 'Pin from railStats')
  // an engine without periodStats is refused, not read off the grid
  const old = syntheticBuck(); delete old.components[0].periodStats
  assert.throws(() => partsTable({ waves: old, tas }), /periodStats/)
  const noRails = syntheticBuck(); delete noRails.railStats
  assert.throws(() => converterSummary({ waves: noRails, tas, topology: 'buck', parts: partsTable({ waves: noRails, tas }) }), /railStats/)
})

// periodic trace: 128 zeros with a one-sample 5 V spike at sample 37
const spikeTrace = () => {
  const N = 128, y = new Array(N).fill(0); y[37] = 5
  return { t: y.map((_, k) => k * T / N), y, period: T }
}
test('decimateMinMax keeps a one-sample spike at any zoom, across tiled periods', () => {
  const tr = spikeTrace()
  for (const cols of [7, 10, 64]) {
    const { hi } = decimateMinMax(tr, 0, T, cols)
    assert.equal(Math.max(...hi), 5, `spike visible at ${cols} columns`)
  }
  const two = decimateMinMax(tr, 0, 2 * T, 20)
  assert.equal([...two.hi].filter((v) => v === 5).length >= 2, true, 'spike in both periods')
  // zoomed far in between samples: the interpolated values only
  const zin = decimateMinMax(tr, 36.25 * T / 128, 36.75 * T / 128, 4)
  near(zin.hi[3], 5 * 0.75, 1e-12, 'interpolated toward the spike')
})

test('valueAt wraps the period and interpolates across the wrap; cursorDelta', () => {
  const tr = { t: [0, 2.5e-6, 5e-6, 7.5e-6], y: [0, 10, 20, 30], period: T }
  near(valueAt(tr, 8.75e-6), 15, 1e-9, 'half-way from 30 back to 0')
  near(valueAt(tr, T + 2.5e-6), 10, 1e-9, 'next period')
  const d = cursorDelta(tr, 0, 5e-6)
  near(d.dv, 20, 1e-9, 'ΔV'); near(d.dt, 5e-6, 1e-18, 'Δt'); near(d.inv, 2e5, 1e-6, '1/Δt')
})

test('niceTicks uses 1-2-5 steps', () => {
  assert.deepEqual(niceTicks(0, 10, 5), [0, 2, 4, 6, 8, 10])
  assert.deepEqual(niceTicks(-1, 1, 4), [-1, -0.5, 0, 0.5, 1])
})
