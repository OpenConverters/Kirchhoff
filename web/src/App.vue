<script setup>
import { computed, onMounted, onUnmounted, provide, ref, watch } from 'vue'
import { buildSpec } from './topologies.js'
import { extractBom } from './bom.js'
import { falstadExport, hasVisualSim } from './falstad.js'
import { hasCiasSchematic } from './ciasSchematic.js'
import { si, pct } from './units.js'
import { resolveExcitations, designSignals, magneticSignals, componentSignals, toCsv, designExcitationsJson, stripNulls } from './waveExport.js'
import { useKirchhoff } from './lib/context.js'
import { useConverterForm } from './lib/converterForm.js'
import KhConverterForm from './lib/KhConverterForm.vue'
import PartDrawer from './components/PartDrawer.vue'
import OutputPane from './components/OutputPane.vue'
import EngineLogPanel from './components/EngineLogPanel.vue'

// The engine instance main.js installed (createKirchhoff — WASM path, Kelvin shards, telemetry).
const kh = useKirchhoff()
const { processConverter, topologyWaveforms, extractOperatingPoint, componentWaveforms, realizeTas, generateNetlist, bindMagnetic } = kh
const trackEvent = kh.track

// ── engine boot, topology & spec form, the three-stage fold ─────────────────
// All of it lives in the package's converter-form state (lib/converterForm.js), which <KhConverterForm>
// renders; the app owns the state so its header, results strip, exports and test hook read the same refs.
// A (re)selected topology clears everything derived from the previous design.
const cf = useConverterForm({ engine: kh, onReset: () => {
  bomRows.value = []
  waveMagnetics.value = []
  magGen++                       // an in-flight magnetic sweep belongs to the previous design
  ngspiceOps.value = {}
  componentWaves.value = null
  realizedTas.value = null
  selectedPart.value = null
} })
const { engineState, running, runError, result, lastSpec, topoId, topo, form, family, topologyVariantCount } = cf

// ── solve ──────────────────────────────────────────────────────────────────
const bomRows = ref([])
const waveMagnetics = ref([])
// the two output panes default to schematic (left) + waveforms (right)
const paneA = ref('schematic')
const paneB = ref('waveforms')
const ngspiceOps = ref({})        // magnetic name -> simulated MAS::OperatingPoint
const ngspiceBusy = ref(false)
const componentWaves = ref(null)  // { referencePeriod, window, components:[{ref,kind,voltage,current}] } | null
const componentBusy = ref(false)
// The same run UNFILTERED (every simulated part, FET body diodes and numerical aids included): the live
// schematic closes Kirchhoff's current law at every drawn node, and a dropped body diode's current would
// break it. Cleared whenever componentWaves is (every reset path goes through componentWaves = null).
const componentRun = ref(null)
watch(componentWaves, (v) => { if (!v) componentRun.value = null })
// WHICH switching period of the run the component waveforms (chart, CSV, JSON) are read over — the engine's
// window spec (ComponentWaveforms.hpp): { at: 'auto' } is the last period for a DC converter and, for a
// line-frequency converter (PFC, Vienna), the switching period at the inductor-current peak of the line
// cycle; { at: 'inductorPeak', magnetic }, { at: 'linePhase', linePhaseDegrees } and { at: 'end' } pick
// another one. The engine echoes the window it resolved in componentWaves.window.
const componentWindow = ref({ at: 'auto' })
// A line-frequency converter: its run holds a whole line cycle, so the switching window can be placed in it.
const lineCycleRun = computed(() => {
  const t = result.value?.tas?.inputs?.designRequirements?.inputType
  return t === 'acSinglePhase' || t === 'acThreePhase'
})
const realizedTas = ref(null)     // datasheet-realized TAS (real-conduction models), when models==='datasheet'
// Every ngspice re-sim (components, per-magnetic, netlist) runs against this: the realized TAS when the
// user picked datasheet models, else the plain design. A realized part renders real regardless of the
// deck fidelity (infer_fidelity keys off the per-component binding), so the fidelity arg stays default.
const simTas = computed(() => realizedTas.value ?? result.value?.tas ?? null)

// Per-magnetic model choice (ref → 'auto'|'ideal'|'datasheet'|'mkf'). 'auto' = the engine's
// per-component inference (bound part renders real, seed renders ideal); anything else becomes an
// explicit fidelity.components origin override the assembler enforces — asking for a model the part's
// data can't back (datasheet without datasheetInfo, MKF without an exported subcircuit) throws
// loudly instead of silently downgrading.
const magneticModels = ref({})
const ORIGIN_OF = { ideal: 'REQUIREMENTS', datasheet: 'DATASHEET', mkf: 'MKF_MODEL' }
const simFidelity = computed(() => {
  const components = {}
  for (const [ref_, m] of Object.entries(magneticModels.value))
    if (ORIGIN_OF[m]) components[ref_] = ORIGIN_OF[m]
  return Object.keys(components).length
    ? { origin: 'REQUIREMENTS', components }
    : { origin: 'REQUIREMENTS' }
})

// The junction temperature [degC] every ngspice run simulates the DATASHEET semiconductor models at — the spec
// form's simulation setting (preset per design in topologies.js), passed to the engine as a run argument and
// never written into the TAS. An emptied field states none: null, and the engine refuses those models
// (JunctionTemperatureNotStated) — there is no default here. kh.js rejects anything that is not a number or null.
const simJunctionTemperature = computed(() =>
  form.junctionTemperature === '' || form.junctionTemperature === null || form.junctionTemperature === undefined
    ? null : form.junctionTemperature)

// The user picked a model for one magnetic (PartDrawer) — re-run every ngspice-derived view so the
// verdict table / waveforms / netlist reflect it, exactly like binding a part does.
function onMagneticModel({ ref: ref_, model }) {
  const next = { ...magneticModels.value }
  if (model === 'auto') delete next[ref_]
  else next[ref_] = model
  magneticModels.value = next
  ngspiceOps.value = {}
  componentWaves.value = null
  if (form.engine === 'ngspice') fetchMagneticOps()
  fetchComponentWaves()
  if (paneA.value === 'netlist' || paneB.value === 'netlist') makeDeck()
}

async function solve() {
  running.value = true
  runError.value = null
  result.value = null
  deck.value = ''
  ngspiceOps.value = {}
  componentWaves.value = null
  realizedTas.value = null
  magneticModels.value = {}   // new design -> stale per-magnetic model overrides are dropped
  if (componentWindow.value.at !== 'auto') componentWindow.value = { at: 'auto' }   // a new design starts on the default window
  trackEvent('solve', {
    target: topoId.value,
    engine: form.engine,
    models: form.models,
    variant: form.variant,
    outputs: form.outputs?.length,
  })
  try {
    const spec = buildSpec(form, topoId.value)
    lastSpec.value = spec
    const res = await processConverter(topoId.value, spec, form.engine)
    result.value = res
    // datasheet models: realize the design once so every ngspice re-sim uses real-conduction parts
    if (form.models === 'datasheet') realizedTas.value = await realizeTas(res.tas)
    waveMagnetics.value = await topologyWaveforms(res.tas)
    waveMagIdx.value = Math.max(0, waveMagnetics.value.findIndex((m) => m.isMain))
    waveOpIdx.value = 0
    // an ngspice solve shows ngspice everywhere: every magnetic (not only the main one) and every
    // non-magnetic component is simulated against the same TAS + fidelity. Fire-and-forget; each
    // fills its part of the waveform picker when it lands.
    if (form.engine === 'ngspice') {
      fetchMagneticOps()
      fetchComponentWaves()
    }
    bomRows.value = enrichBom(extractBom(res.tas), res.analyticalWaveforms)
    // a topology without a schematic sketch: show the BOM in the left pane instead
    if (!hasCiasSchematic(topoId.value) && paneA.value === 'schematic') paneA.value = 'bom'
  } catch (e) {
    runError.value = e.message
    trackEvent('solve_error', { target: topoId.value, engine: form.engine, message: (e.message || '').slice(0, 120) })
  } finally {
    running.value = false
  }
}

// One ngspice run → every non-magnetic component's V/I. Cached on result; the picker reads it.
// A generation counter guards against a stale overwrite: each call claims the newest generation, and
// only that generation may write the shared state — so a slower run from a superseded solve is dropped
// (rather than clobbering the current design's data or stranding it behind a `busy` flag).
let cwGen = 0
// Every magnetic's simulated operating point (winding currents AND voltages from ngspice), one run per
// magnetic against simTas/simFidelity — the same design the component run simulates. A failure is
// shown, never replaced by the analytical waveform.
let magGen = 0
async function fetchMagneticOps() {
  if (!result.value) return
  const gen = ++magGen
  ngspiceBusy.value = true
  try {
    for (const m of waveMagnetics.value) {
      const op = await extractOperatingPoint(simTas.value, 'ngspice', m.name, simFidelity.value, simJunctionTemperature.value)
      if (gen !== magGen) return             // superseded by a newer solve / model change — discard
      ngspiceOps.value = { ...ngspiceOps.value, [m.name]: op }
    }
  } catch (e) {
    if (gen === magGen) runError.value = e.message
  } finally {
    if (gen === magGen) ngspiceBusy.value = false
  }
}

// The engine ran the component transient to its limit without reaching steady state (ABT #2731): say why, in numbers.
function notSteadyMessage(d) {
  const periods = d.simulatedTime * form.fs
  const why = []
  if (d.storedFraction > d.storedLimit)
    why.push(`${(100 * d.storedFraction).toFixed(1)} % of the input power (${d.capacitorPower.toPrecision(3)} W of ` +
      `${d.inputPower.toPrecision(3)} W) still charges the capacitors`)
  if (d.windingStep > d.windingStepLimit)
    why.push(`a winding current still changes by ${(100 * d.windingStep).toFixed(1)} % of its peak from one period to the next`)
  if (d.outputDrift > d.driftLimit)
    why.push(`the output still moves by ${(100 * d.outputDrift).toFixed(1)} % over the last ${d.driftPeriods} periods`)
  return `The component run did not reach steady state within ${Math.round(periods)} periods: ${why.join('; ')}. ` +
    `Its period is not an operating point, so it is not shown.`
}

async function fetchComponentWaves() {
  if (!result.value) return
  const gen = ++cwGen
  componentBusy.value = true
  try {
    const cw = await componentWaveforms(simTas.value, simFidelity.value, componentWindow.value, simJunctionTemperature.value)
    if (gen !== cwGen) return                // superseded by a newer solve — discard
    // Keep the waveform list consistent with the BOM: drop anything not in the BOM (FET body diodes,
    // which are intrinsic to their MOSFET, are excluded from the BOM) so waveforms ⊆ BOM ⊆ schematic.
    const keep = new Set(bomRows.value.map((r) => r.ref))
    const filtered = cw && Array.isArray(cw.components)
      ? { ...cw, components: cw.components.filter((c) => keep.has(c.ref)) } : cw
    componentWaves.value = cw?.success === false ? null : filtered
    componentRun.value = cw?.success === false ? null : cw
  } catch (e) {
    if (gen === cwGen) runError.value = e.code === 'NOT_STEADY_STATE' ? notSteadyMessage(e.data) : e.message
  } finally {
    if (gen === cwGen) componentBusy.value = false
  }
}

// A new window re-reads the components from a fresh run over that window (the engine keeps no run between
// calls). Only when a component run is already shown or wanted — an analytical solve stays analytical.
watch(componentWindow, () => {
  if (!result.value) return
  if (componentWaves.value || componentBusy.value || form.engine === 'ngspice') {
    componentWaves.value = null
    fetchComponentWaves()
  }
}, { deep: true })

// Switching component models between ideal/datasheet after a solve: re-realize (or drop) and re-run the
// component sim + any per-magnetic sims so every ngspice view reflects the chosen model set.
watch(() => form.models, async (m) => {
  if (!result.value) return
  realizedTas.value = m === 'datasheet' ? await realizeTas(result.value.tas) : null
  ngspiceOps.value = {}          // per-magnetic sims were run against the other model set
  componentWaves.value = null
  if (form.engine === 'ngspice') fetchMagneticOps()
  fetchComponentWaves()
})

// A new simulation junction temperature after a solve: every ngspice-derived view was simulated at the old one, so
// re-run them (like a model change). Compared as the value kh.js receives, so retyping the same number is a no-op.
watch(simJunctionTemperature, () => {
  if (!result.value) return
  ngspiceOps.value = {}
  componentWaves.value = null
  if (form.engine === 'ngspice') fetchMagneticOps()
  fetchComponentWaves()
  if (paneA.value === 'netlist' || paneB.value === 'netlist') makeDeck()
})

// Magnetics rows get the FULL analytical operating point (waveforms incl. resonant/custom labels)
// captured by the engine during the build — richer than the stripped excitations baked in the TAS.
function enrichBom(rows, analyticalWaveforms) {
  for (const r of rows) {
    const full = analyticalWaveforms?.[r.ref]
    if (full?.excitationsPerWinding?.length) r.windings = full.excitationsPerWinding
  }
  return rows
}

// ── schematic ──────────────────────────────────────────────────────────────
// Drawn by the package's <KhSchematic> inside each OutputPane (the CIAS-driven generator, which refuses
// to draw rather than substitute a possibly-wrong picture); the panes select parts through openPart.
// ── visual simulation (CIAS-driven CircuitJS1 export, falstad.js) ──────────
// Which scope set the sim shows ('overview' or 'magnetic'); changing it regenerates the URL below,
// which reloads the iframe with the new scopes.
const visualScopeSet = ref('overview')
// Closed-loop, AC-input PFC topologies (single-phase PFC boost, 3-phase Vienna): the toy switching
// simulator can't faithfully represent them — there's no fixed gate duty (the switch is driven by a
// current/voltage control loop, not a pwm stimulus), the input is line AC not a DC bus, and the control
// loop that IS the topology's purpose isn't a passive circuit. So we mark them unsupported WITH a reason
// rather than draw a misleading open-loop approximation.
const NO_TOY_SIM = {
  pfc: 'a closed-loop PFC boost — its switch is shaped by a current-control loop off the rectified AC line, not a fixed duty, so an open-loop toy circuit would misrepresent it',
  vienna: 'a 3-phase, 3-level PFC rectifier — three line-frequency AC inputs and per-phase control loops fall outside the single-frequency, DC-input toy simulator',
}
const visualSim = computed(() => {
  if (!result.value) return null
  if (!hasVisualSim(topoId.value)) return { unsupported: true, reason: NO_TOY_SIM[topoId.value] || null }
  try { return falstadExport(topoId.value, result.value.tas, visualScopeSet.value) }
  catch (e) { return { error: e?.message ?? String(e) } }
})

const selectedPart = ref(null)
// The simulated V/I for the open part, as an excitation WavePane can render (non-magnetics only;
// magnetics keep their per-winding block in the drawer).
const selectedPartWave = computed(() => {
  const c = componentWaves.value?.components?.find((x) => x.ref === selectedPart.value?.ref)
  if (!c) return null
  const f = componentWaves.value?.referencePeriod ? 1 / componentWaves.value.referencePeriod : 0
  return { name: `${c.ref} · ${c.voltage?.label ?? 'V'}`, frequency: f, current: c.current, voltage: c.voltage }
})

// Converter context Kelvin needs for controllers (topology + Vin + fsw) and HV-mosfet total-loss
// ranking (fsw). Read from the built TAS's designRequirements — the same block the selector uses.
const kelvinContext = computed(() => {
  const dr = result.value?.tas?.inputs?.designRequirements ?? {}
  const nom = (x) => (typeof x === 'number' ? x : (x?.nominal ?? x?.minimum ?? x?.maximum))
  return {
    topology: topoId.value,
    inputVoltage: nom(dr.inputVoltage),
    switchingFrequency: nom(dr.switchingFrequency),
  }
})

// ── bench/test hook ──────────────────────────────────────────────────────────
// Read-only live view of the app's state for Playwright e2e (docs/TOPOLOGY_BENCH_PROPOSAL.md).
// Tests DRIVE everything through the DOM; they only READ rich waveform/spec data through here
// (getters keep the refs live). Harmless in production — pure read surface, no behaviour.
if (typeof window !== 'undefined') {
  window.__bench = {
    form,
    // Rotate the family dial programmatically (the rotary control is intentionally hard to
    // script); topology-card selection and every knob/solve interaction still go through the DOM.
    setFamily: (f) => { family.value = f },
    get family() { return family.value },
    get topologyId() { return topoId.value },
    // The exact spec buildSpec would emit for the current form — WITHOUT solving (fast serialization
    // assertions). solve() also stamps this into lastSpec, so the two agree.
    previewSpec: () => buildSpec(form, topoId.value),
    get lastSpec() { return lastSpec.value },
    get result() { return result.value },
    get waveMagnetics() { return waveMagnetics.value },
    get componentWaves() { return componentWaves.value },
    get componentRun() { return componentRun.value },
    get componentWindow() { return componentWindow.value },
    get ngspiceOps() { return ngspiceOps.value },
    get bomRows() { return bomRows.value },
    get running() { return running.value },
    get runError() { return runError.value },
    get engineState() { return engineState.value },
    get visualSim() { return visualSim.value },
    // Open a component drawer by ref (the schematic click is hard to script) — for the Kelvin
    // candidate-sourcing e2e. Pure UI action, mirrors a schematic/BOM click.
    openPart: (ref) => openPart(ref),
  }
}

function openPart(ref_) {
  const row = bomRows.value.find((r) => r.ref === ref_)
  if (row) {
    selectedPart.value = row
    trackEvent('component_open', { target: row.ref, kind: row.kind, topology: topoId.value })
  }
}

// A real part was bound into a component (PartDrawer → Kelvin bind_part). Swap in the new TAS and
// re-run the downstream so the schematic/BOM/verdict table reflect the real part: infer_fidelity now
// reads DATASHEET off its manufacturerInfo, the snubber strip fires on real Coss, and the stress/rating
// verdicts recompute from a fresh component sim.
async function onBound({ tas }) {
  if (!result.value) return
  result.value = { ...result.value, tas }
  try {
    realizedTas.value = form.models === 'datasheet' ? await realizeTas(tas) : null
    bomRows.value = enrichBom(extractBom(tas), result.value.analyticalWaveforms)
    ngspiceOps.value = {}
    componentWaves.value = null
    if (form.engine === 'ngspice') fetchMagneticOps()
    fetchComponentWaves()   // fills the verdict table from a fresh sim of the bound design
  } catch (e) {
    runError.value = e.message
  }
}

// A magnetic was designed by the OpenMagnetics adviser and sent back (PartDrawer → OM handoff). Bind
// the MAS magnetic into the component's data.magnetic and re-run the downstream like any other bind.
async function onBoundMagnetic({ ref, mas }) {
  if (!result.value) return
  try {
    const tas = await bindMagnetic(result.value.tas, ref, mas)
    await onBound({ tas })
    waveMagnetics.value = await topologyWaveforms(tas)   // magnetics list changed — refresh winding views
  } catch (e) {
    runError.value = e.message
  }
}
function onKey(e) {
  if (e.key === 'Escape') selectedPart.value = null
}
onMounted(() => window.addEventListener('keydown', onKey))
onUnmounted(() => window.removeEventListener('keydown', onKey))

// ── waveforms tab ──────────────────────────────────────────────────────────
const waveMagIdx = ref(0)
const waveOpIdx = ref(0)
const waveMag = computed(() => waveMagnetics.value[waveMagIdx.value] ?? null)
const waveOps = computed(() => waveMag.value?.inputs?.operatingPoints ?? [])

// Excitation source hierarchy per magnetic: simulated (ngspice, on demand or from an
// ngspice solve) > full analytical capture (waveforms incl. custom labels) > the
// stripped TAS excitations (WavePane re-synthesizes standard labels from those).
//
// The ngspice extraction only rebuilds winding CURRENTS from the simulated inductor
// branches — it leaves voltage without a waveform. So in ngspice mode we splice the
// analytical voltage (which we already captured, per winding) back in: current is
// then measured, voltage predicted. Each is labelled so nothing is silently mixed.
// The hierarchy itself lives in waveExport.js, so the pane and every exported file resolve the
// source through ONE function — a chart and a CSV that disagreed about which engine produced a
// winding would be worse than either alone.
const waveSource = computed(() => resolveExcitations(waveMag.value?.name, {
  analyticalWaveforms: result.value?.analyticalWaveforms,
  ngspiceOps: ngspiceOps.value,
  operatingPoint: waveOps.value[waveOpIdx.value],
}))
const waveExcitations = computed(() => waveSource.value.excitations)

// ── unified waveform picker: magnetics (per-winding) + devices (per-component V/I) ──────────
// Target is "mag:<idx>" or "dev:<ref>". Devices come from the BOM (always listed) and get their
// waveforms from componentWaves once an ngspice run has filled it.
const waveTarget = ref('mag:0')
watch(waveMagnetics, () => { waveTarget.value = `mag:${waveMagIdx.value}` })

const DEVICE_GROUPS = [
  ['Switches', 'MOSFET'],
  ['Diodes', 'Diode'],
  ['Capacitors', 'Capacitor'],
  ['Resistors', 'Resistor'],
]
const deviceGroups = computed(() =>
  DEVICE_GROUPS
    .map(([label, kind]) => ({ label, items: bomRows.value.filter((r) => r.kind === kind) }))
    .filter((g) => g.items.length)
)

const targetIsMagnetic = computed(() => waveTarget.value.startsWith('mag:'))
watch(waveTarget, (t) => { if (t.startsWith('mag:')) waveMagIdx.value = Number(t.slice(4)) })

const deviceRef = computed(() => (waveTarget.value.startsWith('dev:') ? waveTarget.value.slice(4) : null))
// Picking a component IS the request for its ngspice waveform: an analytical solve has none, so run
// the component sim on selection instead of parking the pane behind a button.
watch(deviceRef, (r) => {
  if (r && result.value && !componentWaves.value && !componentBusy.value) fetchComponentWaves()
})
const deviceComp = computed(
  () => componentWaves.value?.components?.find((c) => c.ref === deviceRef.value) ?? null
)
// A component reshaped as an excitation so WavePane renders it unchanged. Its voltage is a real
// simulated node difference (V_DS / V_AK / V_C), so — unlike the magnetics — nothing is analytical.
const deviceExcitation = computed(() => {
  const c = deviceComp.value
  if (!c) return null
  const f = componentWaves.value?.referencePeriod ? 1 / componentWaves.value.referencePeriod : 0
  return { name: `${c.ref} · ${c.voltage?.label ?? 'V'}`, frequency: f, current: c.current, voltage: c.voltage }
})

// ── component stress table (DVT): simulated peak stress vs the part's rating, with margin ──────
// Maps each device kind to the requirement keys that bound it. Caps are voltage-limited (their
// ripple-current spec is a demand ON the part, not a rating); resistors are power-limited.
const RATING = {
  mosfet: { v: 'ratedDrainSourceVoltage', i: 'ratedContinuousDrainCurrent' },
  diode: { v: 'ratedReverseVoltage', i: 'ratedForwardCurrent' },
  capacitor: { v: 'ratedVoltage' },
  resistor: { p: 'powerRating' },
}
function ratedOf(req, key) {
  const v = req?.[key]
  if (v === null || v === undefined) return null
  return typeof v === 'number' ? v : (v.nominal ?? v.maximum ?? null)
}
// ratio = stress/rating → verdict. Designs derate ~20%, so a healthy part sits ≤0.85; 0.85–1.0 is a
// thin margin (warn); >1.0 exceeds the rating (fail).
function verdict(ratio) {
  if (ratio === null || !Number.isFinite(ratio)) return null
  if (ratio <= 0.85) return 'ok'
  if (ratio <= 1.0) return 'warn'
  return 'bad'
}
const componentStress = computed(() => {
  const comps = componentWaves.value?.components
  if (!comps?.length) return []
  const reqByRef = new Map(bomRows.value.map((r) => [r.ref, r.requirements]))
  const rows = []
  for (const c of comps) {
    const req = reqByRef.get(c.ref) ?? {}
    const map = RATING[c.kind] ?? {}
    // The engine's periodStats: integrated over the simulator's own time points, not the 128-point drawing
    // grid, which misses edges shorter than T/128 (ABT #2732: a clamp RC read 196 % of its power rating
    // there, 40 % in fact). A side the run lacks gives no ratio, never a 0.
    const ps = c.periodStats
    if (!ps) throw new Error(`component ${c.ref}: the engine returned no periodStats (rebuild the engine)`)
    const vp = ps.voltage ?? null
    const ip = ps.current ?? null
    const row = { ref: c.ref, kind: c.kind }
    // VOLTAGE is limited by the absolute-max rating → compare the peak.
    if (map.v) {
      const vRated = ratedOf(req, map.v)
      const vStress = vp ? vp.peak : NaN
      row.v = { stress: vStress, rated: vRated, ratio: vRated && vp ? vStress / vRated : null }
    }
    // CURRENT ratings are NOT peak: a MOSFET's continuous rating is thermal (compare RMS); a diode's
    // forward-current rating is an average (compare the mean). Comparing the instantaneous peak against
    // either would spuriously read "over" on every switching part.
    if (map.i) {
      const iRated = ratedOf(req, map.i)
      const iStress = ip ? (c.kind === 'mosfet' ? ip.rms : Math.abs(ip.mean)) : NaN
      const basis = c.kind === 'mosfet' ? 'rms' : 'avg'
      row.i = { stress: iStress, rated: iRated, ratio: iRated && ip ? iStress / iRated : null, unit: 'A', basis }
    }
    // POWER limit (resistor): the mean of v·i over the period.
    if (map.p) {
      const p = typeof ps.powerMean === 'number' ? ps.powerMean : NaN
      const pRated = ratedOf(req, map.p)
      row.i = { stress: p, rated: pRated, ratio: pRated && Number.isFinite(p) ? p / pRated : null, unit: 'W', basis: 'avg' }
    }
    row.worst = Math.max(row.v?.ratio ?? 0, row.i?.ratio ?? 0)
    row.verdict = verdict(row.worst || null)
    rows.push(row)
  }
  // worst-stressed first — the parts a reviewer checks first
  rows.sort((a, b) => (b.worst ?? 0) - (a.worst ?? 0))
  return rows
})
const stressSummary = computed(() => {
  const s = { ok: 0, warn: 0, bad: 0 }
  for (const r of componentStress.value) if (r.verdict) s[r.verdict]++
  return s
})

async function simulateMagnetic() {
  if (!result.value || !waveMag.value) return
  ngspiceBusy.value = true
  runError.value = null
  try {
    const op = await extractOperatingPoint(simTas.value, 'ngspice', waveMag.value.name, simFidelity.value,
                                           simJunctionTemperature.value)
    ngspiceOps.value = { ...ngspiceOps.value, [waveMag.value.name]: op }
  } catch (e) {
    runError.value = e.message
  } finally {
    ngspiceBusy.value = false
  }
}

// ── diagnostics ────────────────────────────────────────────────────────────
const diag = computed(() => result.value?.diagnostics ?? null)
const mainExcNames = computed(
  () => (result.value?.operatingPoint?.excitationsPerWinding ?? []).map((e) => e.name)
)

// ── netlist tab ────────────────────────────────────────────────────────────
const deck = ref('')
const deckFlavor = ref('ngspice')
const deckFidelity = ref('REQUIREMENTS')
const simStop = ref(null)   // seconds; null = keep the design default
const simStep = ref(null)
const deckBusy = ref(false)

const designStop = computed(() => result.value?.tas?.simulation?.analyses?.[0]?.stopTime ?? null)
const designStep = computed(() => result.value?.tas?.simulation?.analyses?.[0]?.maximumTimeStep ?? null)
const periodsShown = computed(() => {
  const stop = simStop.value ?? designStop.value
  return stop && form.fs ? Math.round(stop * form.fs) : null
})

async function makeDeck() {
  if (!result.value) return
  deckBusy.value = true
  try {
    const tas = JSON.parse(JSON.stringify(simTas.value))
    const an = tas.simulation?.analyses?.[0]
    if (an) {
      if (simStop.value) an.stopTime = simStop.value
      if (simStep.value) an.maximumTimeStep = simStep.value
    }
    deck.value = await generateNetlist(tas, deckFlavor.value,
                                       { origin: deckFidelity.value, ...(simFidelity.value.components ? { components: simFidelity.value.components } : {}) },
                                       simJunctionTemperature.value)
  } catch (e) {
    deck.value = `* generation failed:\n* ${e.message}`
  } finally {
    deckBusy.value = false
  }
}
function copyDeck() {
  navigator.clipboard?.writeText(deck.value)
}
function saveFile(name, mime, text) {
  const a = document.createElement('a')
  a.href = URL.createObjectURL(new Blob([text], { type: mime }))
  a.download = name
  a.click()
  URL.revokeObjectURL(a.href)
}
function downloadDeck() {
  const ext = deckFlavor.value === 'ltspice' ? 'asc.cir' : 'cir'
  trackEvent('export', { target: 'netlist', flavor: deckFlavor.value, topology: topoId.value })
  saveFile(`${topoId.value}.${ext}`, 'text/plain', deck.value)
}
// The MagneticAdviser handoff. stripNulls is not cosmetic here: the engine writes every unset
// optional as an explicit `null`, and a null is a PRESENT property to a schema, so the raw object
// fails MAS inputs.json in 78 places on a plain flyback (the waveform `oneOf` among them). Absent
// is what "unset" means.
function downloadMagneticInputs() {
  if (!waveMag.value) return
  trackEvent('export', { target: 'mas_inputs', topology: topoId.value, magnetic: waveMag.value.name })
  saveFile(`${topoId.value}_${waveMag.value.name}_mas_inputs.json`, 'application/json',
           JSON.stringify(stripNulls(waveMag.value.inputs), null, 2))
}

// ── waveform export ────────────────────────────────────────────────────────
// The context every export builder reads. `periods` is what the panes draw, so a CSV is
// sample-for-sample the chart on screen.
function exportCtx() {
  return {
    topology: topoId.value,
    magnetics: waveMagnetics.value,
    analyticalWaveforms: result.value?.analyticalWaveforms,
    ngspiceOps: ngspiceOps.value,
    componentWaves: componentWaves.value,
    opIdx: waveOpIdx.value,
    periods: form.showPeriods,
  }
}
// The component window as one header line, e.g. "inductorPeak of L: t = 14.992–15.008 ms of the run, line
// phase 89.9°". Null before a component run (a magnetic-only export has no component window).
function componentWindowText() {
  const w = componentWaves.value?.window
  if (!w) return null
  const ms = (t) => (t * 1e3).toFixed(4)
  const what = w.at === 'inductorPeak' ? `switching period at the inductor-current peak of ${w.magnetic} in the last line cycle`
    : w.at === 'linePhase' ? 'switching period at the chosen line phase in the last line cycle'
    : componentWaves.value.switchingPeriods === 2 ? 'last two switching periods of the run: its currents alternate, and repeat only every second one'
    : 'last switching period of the run'
  return `${what}: t = ${ms(w.start)} to ${ms(w.end)} ms of the run` +
    (w.linePhaseDegrees !== undefined && w.linePhaseDegrees !== null ? `, line phase ${w.linePhaseDegrees.toFixed(1)}° (phase A)` : '')
}
function exportMeta(scope) {
  return {
    topology: topoId.value,
    scope,
    operatingPoint: waveOps.value[waveOpIdx.value]?.name ?? (waveOps.value.length > 1 ? `index ${waveOpIdx.value}` : null),
    periods: form.showPeriods,
    componentWindow: componentWindowText(),
    exported: new Date().toISOString(),
  }
}
// The selection: the magnetic (all its windings) or the component the Waveforms tab is showing.
function exportSelectionCsv() {
  const ctx = exportCtx()
  const mag = targetIsMagnetic.value ? waveMag.value : null
  const signals = mag
    ? magneticSignals({ ...ctx, magnetics: [mag] })
    : componentSignals({ ...ctx, componentWaves: { ...componentWaves.value, components: deviceComp.value ? [deviceComp.value] : [] } })
  const who = mag ? mag.name : deviceRef.value
  trackEvent('export', { target: 'waveforms_csv', topology: topoId.value, scope: 'selection' })
  saveFile(`${topoId.value}_${who}_waveforms.csv`, 'text/csv',
           toCsv(signals, exportMeta(`${who} (the selected target)`)))
}
// Every magnetic winding and, once an ngspice component run has filled them, every component.
function exportDesignCsv() {
  const ctx = exportCtx()
  trackEvent('export', { target: 'waveforms_csv', topology: topoId.value, scope: 'design' })
  saveFile(`${topoId.value}_waveforms.csv`, 'text/csv',
           toCsv(designSignals(ctx), exportMeta('the whole design')))
}
// The same waveform set as PEAS/MAS operating points (see waveExport.js for what validates against what).
function exportDesignJson() {
  trackEvent('export', { target: 'waveforms_json', topology: topoId.value })
  saveFile(`${topoId.value}_waveforms.json`, 'application/json',
           JSON.stringify(designExcitationsJson(exportCtx()), null, 1))
}
// An export that throws (an unmapped component kind, a design with no operating conditions) must say
// so where the user is looking, not only in the console.
const exportError = ref(null)
function runExport(fn) {
  exportError.value = null
  try { fn() } catch (e) { exportError.value = e.message }
}

// Everything the two OutputPanes render is shared through this context (they are pure views).
provide('kh', {
  result, topo, topoId, diag, bomRows, selectedPart, openPart,
  waveTarget, waveMagnetics, deviceGroups, targetIsMagnetic, waveOps, waveOpIdx, waveSource,
  waveExcitations, waveMag, ngspiceOps, ngspiceBusy, simulateMagnetic, downloadMagneticInputs,
  exportSelectionCsv, exportDesignCsv, exportDesignJson, runExport, exportError,
  deviceExcitation, deviceComp, componentWaves, componentRun, componentBusy, fetchComponentWaves, componentWindow, lineCycleRun,
  componentStress, stressSummary, verdict, mainExcNames, form,
  deck, deckFlavor, deckFidelity, simStop, simStep, deckBusy, designStop, designStep, periodsShown,
  makeDeck, copyDeck, downloadDeck, si, pct, visualSim, visualScopeSet, lastSpec,
})
</script>

<template>
  <div class="wrap">
    <!-- ── header: drawing-sheet title block ─────────────────────────── -->
    <header class="kh">
      <div class="kh-sheet">
        <div class="kh-brand">
          <svg width="52" height="52" viewBox="0 0 64 64" aria-hidden="true">
            <g stroke="var(--kh-amber)" stroke-width="3.5" stroke-linecap="round" fill="none">
              <path d="M10 32h20" /><path d="M32 34v18" /><path d="M34 30 52 14" />
            </g>
            <circle cx="32" cy="32" r="5" fill="var(--kh-amber)" />
          </svg>
          <div>
            <div class="kh-title">KIRCHHOFF</div>
            <div class="kh-sub">
              power-converter design bench · nothing leaves the bench · <b>Σ I = 0</b>
            </div>
          </div>
        </div>
        <table class="kh-titleblock" aria-hidden="true">
          <tbody>
            <tr>
              <td>ENGINE</td>
              <td class="v">
                <span class="led" :class="engineState === 'ready' ? 'on' : engineState === 'error' ? 'err' : ''"></span>
                <span v-if="engineState === 'ready'">WASM ONLINE</span>
                <span v-else-if="engineState === 'error'">FAILED</span>
                <span v-else>LOADING…</span>
              </td>
              <td>SOLVERS</td>
              <td class="v">ANALYTICAL · NGSPICE</td>
            </tr>
            <tr>
              <td>TOPOLOGIES</td>
              <td class="v">{{ topologyVariantCount }}</td>
              <td>SHEET</td>
              <td class="v">01 / 01</td>
            </tr>
          </tbody>
        </table>
      </div>
    </header>

    <!-- ── workbench: controls sidebar + two output panes ─────────────────── -->
    <div class="workbench">
      <!-- left: topology dial + list, spec, simulation, solve -->
      <aside class="controls panel">
        <!-- three-stage terminal fold: Topology ▸ Variant ▸ Spec (the package's converter form) -->
        <KhConverterForm :state="cf" :solver="solve" />
      </aside>

      <!-- right: two selectable output panes -->
      <main class="workspace">
        <div v-if="!result" class="workspace-empty">
          <div>
            <div class="ws-title">{{ topo.name }}</div>
            <div class="ws-sub">{{ topo.desc }}</div>
            <div class="ws-hint">Set the spec and press <b>Solve</b> — the schematic, waveforms,
              BOM, diagnostics and netlist appear here, in two panes you can switch independently.</div>
          </div>
        </div>
        <div v-else class="panes">
          <div class="results-strip">
            {{ topo.name }} · fsw {{ si(diag?.switchingFrequency, 'Hz') }} ·
            {{ diag?.isCcm ? 'CCM' : 'DCM' }} · duty {{ pct(diag?.dutyCycle) }}
            <span v-if="form.models === 'datasheet'" class="chip cyan" style="margin-left: 0.5rem">datasheet models</span>
          </div>
          <div class="pane-grid">
            <OutputPane v-model:view="paneA" />
            <OutputPane v-model:view="paneB" />
          </div>
        </div>
      </main>
    </div>

    <div class="footnote">
      KIRCHHOFF · OpenConverters — every solve runs locally in WebAssembly; your design never
      leaves this page. Sibling instrument of HEAVISIDE.
    </div>

    <PartDrawer
      :part="selectedPart"
      :tas="result?.tas"
      :device-wave="selectedPartWave"
      :periods="form.showPeriods"
      :context="kelvinContext"
      :magnetic-model="magneticModels[selectedPart?.ref] ?? 'auto'"
      @close="selectedPart = null"
      @bound="onBound"
      @bound-magnetic="onBoundMagnetic"
      @magnetic-model="onMagneticModel"
    />

    <!-- failed engine calls with their codes: always on, above the drawer -->
    <EngineLogPanel />
  </div>
</template>
