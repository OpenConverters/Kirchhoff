// Does the live schematic (ABT #2724) have something to show on every drawn wire? (run: `node scripts/checkLiveSchematic.mjs [topology ...]`)
//
// For each topology: design it, run the component transient through the engine (component_waveforms, the
// same call the app makes), draw it with renderForAudit and build the live model. Prints the gaps the
// model reports, the share of drawn wires that carry a simulated voltage and the share of wire segments
// that carry a KCL-resolved current. (KCL of the engine's own signals is checked in C++:
// tests/test_component_waveforms "[schematic]".)
import init from '../../build-wasm-ng/kirchhoff.js'
import { TOPOLOGIES, buildSpec, auditOptions, applyAuditOption } from '../src/topologies.js'
import { renderForAudit } from '../src/ciasSchematic.js'
import { buildLiveModel, partsTable, converterSummary, energyLedger } from '../src/liveSchematic.js'

const M = await init()
const ids = process.argv.slice(2).length ? process.argv.slice(2) : ['buck', 'flyback', 'llc']
let failed = 0
for (const id of ids) {
  const t = TOPOLOGIES.find((x) => x.id === id)
  if (!t) throw new Error(`unknown topology '${id}'`)
  // the first variant the schematic audits draw (checkValueFidelity does the same)
  const opt = auditOptions(t.id)[0]
  const spec = buildSpec({ ...t.preset, variant: opt ?? 'standard' }, t.id)
  applyAuditOption(spec, t.id, opt)
  const out = M.design_tas_full(t.id, JSON.stringify(spec))
  if (out.startsWith('Exception')) throw new Error(`${id}: design failed: ${out.slice(0, 200)}`)
  const tas = JSON.parse(out).tas
  const cwRaw = M.component_waveforms(JSON.stringify(tas), JSON.stringify({ origin: 'REQUIREMENTS' }), JSON.stringify({}))
  if (cwRaw.startsWith('Exception')) throw new Error(`${id}: component_waveforms failed: ${cwRaw.slice(0, 200)}`)
  const waves = JSON.parse(cwRaw)
  const { svg, pins } = renderForAudit(t.id, tas)
  const model = buildLiveModel({ svg, pins, tas, waves })
  const withV = model.wires.filter((w) => w.voltage).length
  const withI = model.edges.filter((e) => e.current).length
  console.log(`\n== ${id}: ${model.wires.length} wires, ${withV} with a voltage (${(100 * withV / model.wires.length).toFixed(0)} %); ` +
    `${model.edges.length} segments, ${withI} with a current (${(100 * withI / model.edges.length).toFixed(0)} %); iRef ${model.iRef.toPrecision(3)} A`)
  for (const g of model.gaps) console.log('   gap: ' + g)
  // KCL at every piece whose terminals are all known: what the piece draws in total must be ~0
  const worst = model.residuals.reduce((w, r) => (r.scale > 0 && r.residual / r.scale > (w ? w.residual / w.scale : -1) ? r : w), null)
  console.log(`   KCL: ${model.residuals.length} fully-known pieces` + (worst ? `, worst ${worst.node}: ${(100 * worst.residual / worst.scale).toFixed(2)} % of its largest terminal current` : ''))
  for (const r of model.residuals) if (r.scale > 0 && r.residual / r.scale > 0.05) { failed++; console.log(`   FAIL: KCL off at ${r.node}: ${r.residual.toPrecision(3)} A of ${r.scale.toPrecision(3)} A`) }
  // mean current per drawn node (eyeball against the design: load current, inductor DC)
  if (process.env.VERBOSE) for (const e of model.edges) if (e.current) console.log(`   seg ${e.node} (${e.a}) -> (${e.b}) mean ${(e.current.reduce((a, b) => a + b, 0) / e.current.length).toFixed(3)} A`)
  if (!model.wires.length || !model.edges.length) { failed++; console.log('   FAIL: the model has no wires/segments') }
  if (model.iRef === 0) { failed++; console.log('   FAIL: no segment carries any current') }
  // voltages must vary over the period somewhere (a switching converter)
  const varies = model.wires.some((w) => w.voltage && Math.max(...w.voltage) - Math.min(...w.voltage) > 1e-3)
  if (!varies) { failed++; console.log('   FAIL: no wire voltage changes over the period') }
  // power balance of the same period (the live view's summary + energy ledger)
  const parts = partsTable({ waves, tas })
  const sum = converterSummary({ waves, tas, topology: id, parts })
  const led = energyLedger({ summary: sum, parts })
  console.log(`   power: Pin ${sum.Pin?.toFixed(3)} W, Pout ${sum.Pout?.toFixed(3)} W, parts ${sum.Pparts.toFixed(3)} W, ` +
    `efficiency ${sum.eff?.toFixed(4)}, residual ${sum.residual?.toExponential(2)} W (${(100 * sum.residualRel).toFixed(4)} % of Pin), ledger total ${led.total.toExponential(2)} W`)
  if (!(sum.eff > 0 && sum.eff < 1)) { failed++; console.log('   FAIL: efficiency outside (0, 1)') }
  if (sum.residual === null || Math.abs(sum.residualRel) > 0.02) { failed++; console.log('   FAIL: the power balance does not close within 2 % of Pin') }
}
process.exit(failed ? 1 : 0)
