// Facade over the Kirchhoff WASM engine, hosted in a Web Worker (src/worker.js)
// so multi-second ngspice transients never block the UI. Every API call is
// string-in/string-out JSON; errors cross the boundary as "Exception: " followed by one JSON object,
// {"error":{code, codeNumber, message, data}} (src/ApiError.hpp) — we re-throw those as an Error whose
// message is the engine's message and whose .code / .codeNumber / .data carry the coded refusal: decide on
// .code, never on the text.
//
// createKirchhoff() builds one engine instance. Importing this module does nothing: no worker, no
// fetch, no global. Every location the engine reaches for is an option of the instance —
//   wasmUrl              the emscripten module (kirchhoff.js) the worker imports. Required.
//   kelvinUrl            base URL of the Kelvin shards + NDJSON catalogues (<kelvinUrl>/manifest.json,
//                        <kelvinUrl>/<family>.kidx|.ndjson). null disables Kelvin: the sourcing calls
//                        throw instead of fetching.
//   openMagneticsOrigin  the OpenMagnetics app the magnetic-adviser handoff opens.
//   telemetry            false (default) sends nothing; true forwards product events to the
//                        OpenConverters telemetry sink (telemetry.js — which itself stays inert until the
//                        host calls initTelemetry); a function (eventType, props) receives them instead.
//   onEngineError        (record) => void, called once per engine call that fails, BEFORE the call rejects:
//                        { fn, code, codeNumber, reason, message, data }. code / codeNumber / reason (data.reason)
//                        are the engine's coded refusal (src/ApiError.hpp), null when the failure carried no
//                        code (the worker threw: an embind argument error, a WASM trap). The app feeds its
//                        engine log panel from this. Default: none.
//   createWorker         () => Worker running src/worker.js. Required here: how the worker file is
//                        shipped is the bundle's business — the Kirchhoff app emits it as its own file
//                        (main.js), the package inlines it (lib/index.js supplies this default).
import { trackEvent } from './telemetry.js'
import { buildEmiFilterAcDeck, buildLisnReferenceDeck, insertionLossDb, EMI_PROBES } from './emiFilter.js'

// Injection key under which app.use(kh) provides the instance (see lib/context.js useKirchhoff()).
export const KIRCHHOFF_KEY = Symbol.for('kirchhoff.engine')

// Kelvin family per BOM kind (bom.js `kind`). Pure data, so it is a plain export too.
const KIND_TO_CATEGORY = {
  MOSFET: 'mosfet', Diode: 'diode', Capacitor: 'capacitor', Resistor: 'resistor',
  Controller: 'controller', IGBT: 'igbt', BJT: 'bjt', Varistor: 'varistor',
  // Magnetics also get a Kelvin catalog lookup (real off-the-shelf inductors/transformers), ALONGSIDE
  // the OpenMagnetics custom-design adviser. The selector ranks the whole catalog and returns matches
  // even when none fully meet the spec (see Kelvin select_magnetic).
  Inductor: 'magnetic', Transformer: 'magnetic',
}

export function kelvinCategoryFor(kind) {
  return KIND_TO_CATEGORY[kind] ?? null
}

export function createKirchhoff({
  wasmUrl,
  kelvinUrl = null,
  telemetry = false,
  openMagneticsOrigin = 'https://openmagnetics.com',
  onEngineError = null,
  createWorker = null,
} = {}) {
  if (typeof wasmUrl !== 'string' && !(wasmUrl instanceof URL))
    throw new Error('createKirchhoff: wasmUrl (the URL of kirchhoff.js) is required')
  if (kelvinUrl !== null && typeof kelvinUrl !== 'string' && !(kelvinUrl instanceof URL))
    throw new Error('createKirchhoff: kelvinUrl must be a URL string, or null to disable Kelvin')
  if (typeof createWorker !== 'function')
    throw new Error('createKirchhoff: createWorker (() => new Worker(…worker.js…)) is required')
  if (onEngineError !== null && typeof onEngineError !== 'function')
    throw new Error('createKirchhoff: onEngineError must be a function or null')
  // Absolute before it crosses into the worker, whose own base URL (a file under assets/, or a blob:)
  // is not the page's: a relative wasmUrl means relative to the page.
  const WASM_URL = typeof document !== 'undefined' ? new URL(String(wasmUrl), document.baseURI).href : String(wasmUrl)
  const KELVIN_BASE = kelvinUrl === null ? null : String(kelvinUrl).replace(/\/+$/, '')
  const OPENMAGNETICS_ORIGIN = openMagneticsOrigin

  const track = typeof telemetry === 'function'
    ? (eventType, props) => { try { telemetry(eventType, props) } catch (_) { /* telemetry must never break the app */ } }
    : telemetry === true ? trackEvent : () => {}

  let worker = null
  let seq = 0
  const pending = new Map()

  function getWorker() {
    if (!worker) {
      worker = createWorker()
      worker.onmessage = (ev) => {
        const { id, ok, result, error } = ev.data
        const p = pending.get(id)
        if (!p) return
        pending.delete(id)
        ok ? p.resolve(result) : p.reject(new Error(error))
      }
      worker.onerror = (e) => {
        for (const p of pending.values()) p.reject(new Error(e.message ?? 'engine worker crashed'))
        pending.clear()
      }
      // First message: where the engine lives. Messages are handled in order, so every call below
      // reaches a worker that already knows it.
      worker.postMessage({ id: 0, fn: '__config__', args: [WASM_URL] })
    }
    return worker
  }

  function rpc(fn, ...args) {
    return rpcTransfer([], fn, ...args)
  }

  // rpc that MOVES the listed ArrayBuffers to the worker instead of structured-cloning them (a
  // 200 MB shard cloned is another 200 MB copy made on the main thread). The caller's views onto a
  // transferred buffer are detached afterwards, so pass only buffers the page never touches again.
  function rpcTransfer(transfer, fn, ...args) {
    return new Promise((resolve, reject) => {
      const id = ++seq
      pending.set(id, { resolve, reject })
      getWorker().postMessage({ id, fn, args }, transfer)
    })
  }

  function unwrap(out) {
    if (typeof out === 'string' && out.startsWith('Exception: ')) {
      const { error } = JSON.parse(out.slice('Exception: '.length))
      throw Object.assign(new Error(error.message),
        { code: error.code, codeNumber: error.codeNumber, data: error.data })
    }
    return out
  }

  // Hands one failed engine call to the host's onEngineError. A listener that throws must not replace the
  // engine's own error (the caller still gets that one), so its failure is logged, not rethrown.
  function reportEngineError(fn, e) {
    if (!onEngineError) return
    try {
      onEngineError({ fn, code: e.code ?? null, codeNumber: e.codeNumber ?? null, reason: e.data?.reason ?? null,
                      message: e.message, data: e.data ?? null })
    } catch (listenerError) {
      console.error('[kirchhoff] onEngineError listener failed:', listenerError)
    }
  }

  async function call(fn, ...args) {
    try {
      return unwrap(await rpc(fn, ...args))
    } catch (e) {
      reportEngineError(fn, e)
      throw e
    }
  }

  // The analysis junction temperature [degC] the DATASHEET semiconductor models are lowered at — the trailing
  // argument of the engine's component_waveforms / extract_operating_point / generate_ngspice_circuit /
  // simulate_ngspice forms (src/libKirchhoff.cpp). The CALLER states it; there is no default: a finite number
  // states it, null states none (the engine then refuses every DATASHEET semiconductor with
  // SEMICONDUCTOR_CONVERSION_REFUSAL / JunctionTemperatureNotStated). Anything else — undefined included, i.e. a
  // caller that forgot it — is a caller bug and throws here.
  function junctionTemperatureArg(t) {
    if (t === null) return null
    if (typeof t === 'number' && Number.isFinite(t)) return t
    throw new Error(`junctionTemperature must be a finite number (degC) or null (not stated), got ${t === undefined ? 'undefined' : JSON.stringify(t)}`)
  }

  const callJson = async (fn, ...args) => JSON.parse(await call(fn, ...args))

  // Resolves once the WASM module is compiled and ready inside the worker.
  function loadEngine() {
    return rpc('__init__')
  }

  function processConverter(topology, spec, engine = 'analytical') {
    return callJson('process_converter', topology, JSON.stringify(spec), engine)
  }

  function topologyWaveforms(tas) {
    return callJson('topology_waveforms', JSON.stringify(tas))
  }

  // Per-component V/I (switches, diodes, caps, resistors) from one ngspice run, over ONE switching period:
  // `window` = { at: 'auto' | 'end' | 'inductorPeak' | 'linePhase', magnetic?, linePhaseDegrees? } (see the
  // engine's ComponentWaveforms.hpp; 'auto' = last period for DC input, inductor-current peak of the line
  // cycle for PFC / Vienna). Returns { engine, referencePeriod, window, components:[...] } or
  // { success:false } if no libngspice. junctionTemperature: see junctionTemperatureArg (required; null = not stated).
  function componentWaveforms(tas, fidelity, window, junctionTemperature) {
    return callJson('component_waveforms', JSON.stringify(tas), JSON.stringify(fidelity), JSON.stringify(window ?? {}),
                    junctionTemperatureArg(junctionTemperature))
  }

  // Add requirements-derived datasheet models (real Rds(on)/Vf) to every semiconductor so a
  // DATASHEET-fidelity sim renders real-conduction devices. Returns the realized TAS.
  function realizeTas(tas) {
    return callJson('realize_tas', JSON.stringify(tas))
  }

  // fidelity is the NGSPICE deck directive — base origin + optional per-component origin overrides
  // ({ origin, components: { T1: 'MKF_MODEL', ... } }), same shape generateNetlist/simulateNgspice take.
  // junctionTemperature: see junctionTemperatureArg (required; null = not stated).
  function extractOperatingPoint(tas, engine, magneticName, fidelity, junctionTemperature) {
    return callJson('extract_operating_point', JSON.stringify(tas), engine, magneticName, JSON.stringify(fidelity),
                    junctionTemperatureArg(junctionTemperature))
  }

  // ref names which magnetic to design (BOM ref == component name). '' → the main magnetic. Multi-magnetic
  // topologies (LLC/CLLC/CLLLC transformer + resonant inductor, SEPIC/Cuk/Zeta two inductors, PSFB/DAB)
  // need the ref so the drawer designs the magnetic the user actually opened, not always the main one.
  function mainMagneticInputs(tas, ref = '') {
    return callJson('main_magnetic_inputs', JSON.stringify(tas), ref)
  }

  // The MAS inputs KH emits carry only processed stats (waveform: null); OM's magnetic adviser needs a
  // real ≥2-point time-domain waveform and won't reliably reconstruct one from stats ("Waveform must have
  // at least 2 data points"). KH already computed the per-winding waveforms — splice them in, keyed by
  // winding index within each operating point. `windings` is the BOM row's `windings` (analyticalWaveforms
  // excitationsPerWinding). Mutates + returns `inputs`.
  function enrichMagneticWaveforms(inputs, windings) {
    if (!Array.isArray(windings) || !windings.length || !Array.isArray(inputs?.operatingPoints)) return inputs
    for (const op of inputs.operatingPoints) {
      const exs = op?.excitationsPerWinding
      if (!Array.isArray(exs)) continue
      for (let w = 0; w < exs.length && w < windings.length; w++) {
        for (const side of ['voltage', 'current']) {
          // Only splice a genuinely 'custom' shape (QRM valley-switching): MKF reconstructs the named shapes
          // (rectangular, flybackSecondaryWithDeadtime, …) from stats and splicing those breaks it. NOTE: the
          // JS reshape below is still an approximation — a full fix builds the waveform via MKF's own
          // WaveformProcessor in C++ (consistent waveform+processed+harmonics). See ABT #132.
          if (exs[w]?.[side]?.processed?.label !== 'custom') continue
          // Replace the whole side with ConverterAnalytical's version — MKF's WaveformProcessor already built
          // it consistently (waveform + harmonics + processed, canonical MAS format). Don't hand-reshape.
          const src = windings[w]?.[side]
          if (Array.isArray(src?.waveform?.data) && src.waveform.data.length >= 2) exs[w][side] = JSON.parse(JSON.stringify(src))  // strip Vue reactivity → structured-cloneable for postMessage
        }
      }
    }
    return inputs
  }

  // ── Magnetics: OpenMagnetics adviser handoff ────────────────────────────────────────────────────
  // Magnetics aren't catalog-matched — they're custom-designed by MKF's adviser. So instead of a
  // candidate table the drawer exports this component's MAS Inputs, opens the OpenMagnetics magnetic
  // adviser in a new tab, hands the Inputs over via a cross-origin postMessage handshake, and — when
  // the user picks one of the advised designs — receives the MAS magnetic back to bind into the TAS.
  // Origin of the OpenMagnetics app: the instance's openMagneticsOrigin option.
  // Open the OM adviser tab with these MAS Inputs and run one handoff round-trip. Two modes:
  //   'design' — the user picks ONE design in the OM UI; resolves with { mas }.
  //   'advise' — the adviser auto-runs headlessly, posts the WHOLE advise list and closes the tab;
  //              resolves with { advises: [{mas, scoringPerFilter, weightedTotalScoring}] }.
  // Rejects if the popup is blocked or the tab closes without a reply. `ref` labels the round-trip so
  // a stray message from an unrelated OM tab can't bind the wrong component. An OLD deployed OM that
  // predates 'advise' ignores the mode and behaves like 'design' (user picks there, single 'magnetic'
  // reply) — accepted in either mode so the flow degrades gracefully instead of hanging.
  function openMagneticsHandoff(ref, inputs, mode) {
    return new Promise((resolve, reject) => {
      // Open the OM home (it preloads the magnetic engine); the handoff bridge navigates to the adviser
      // once it has our inputs, so the adviser mounts with the MAS already loaded (no reset race).
      const omWin = window.open(`${OPENMAGNETICS_ORIGIN}/?handoff=kirchhoff`, '_blank')
      if (!omWin) return reject(new Error('pop-up blocked — allow pop-ups to use OpenMagnetics'))
      let settled = false
      const cleanup = () => { settled = true; window.removeEventListener('message', onMessage); clearInterval(poll) }
      function onMessage(ev) {
        if (ev.origin !== OPENMAGNETICS_ORIGIN || ev.data?.source !== 'openmagnetics') return
        if (ev.data.type === 'ready') {
          // Surface a structured-clone failure LOUDLY. A throw here (this is an event handler) would
          // otherwise die silently and the whole handoff would no-op with zero feedback — which is
          // exactly what a Vue reactive proxy in `inputs` once did. inputs must be plain cloneable data.
          try {
            omWin.postMessage({ source: 'kirchhoff', type: 'mas-inputs', ref, inputs, mode }, OPENMAGNETICS_ORIGIN)
          } catch (e) {
            cleanup()
            reject(new Error(`could not send MAS inputs to OpenMagnetics (non-cloneable data — a Vue reactive object? see enrichMagneticWaveforms): ${e.message}`))
          }
        } else if (ev.data.type === 'magnetic' && ev.data.ref === ref) {
          cleanup(); resolve({ mas: ev.data.mas, advises: [{ mas: ev.data.mas }], droppedInvalid: 0 })
        } else if (ev.data.type === 'magnetics' && ev.data.ref === ref) {
          cleanup(); resolve({ mas: ev.data.advises?.[0]?.mas ?? null, advises: ev.data.advises ?? [],
                               droppedInvalid: ev.data.droppedInvalid ?? 0 })
        }
      }
      window.addEventListener('message', onMessage)
      const poll = setInterval(() => {
        // The advise-mode tab closes itself right after posting — give an in-flight message a grace
        // tick to land before treating the close as an abort.
        if (omWin.closed && !settled)
          setTimeout(() => {
            if (!settled) { cleanup(); reject(new Error('OpenMagnetics tab closed without sending a design')) }
          }, 1500)
      }, 1000)
    })
  }

  // Interactive design round-trip — resolves with the single MAS the user chose in OM.
  async function designMagneticInOpenMagnetics(ref, inputs) {
    return (await openMagneticsHandoff(ref, inputs, 'design')).mas
  }

  // Headless adviser round-trip — resolves with { advises, droppedInvalid }: the advise LIST
  // (candidate-table material: each row a full MAS with its NGSPICE subcircuit attached, plus the
  // adviser's scoring) and how many adviser results were dropped for failing MKF's coil validity
  // filters (OM marks those with an "INVALID (failed validity filters): " reference prefix — they
  // are not buildable designs, so they are filtered, and the count says why the list is short).
  async function suggestMagneticsInOpenMagnetics(ref, inputs) {
    const INVALID_PREFIX = 'INVALID (failed validity filters): '
    const r = await openMagneticsHandoff(ref, inputs, 'advise')
    // Defensive re-filter: an OM deploy that predates the OM-side filter still marks them.
    const advises = r.advises.filter((a) => !(a?.mas?.magnetic?.manufacturerInfo?.reference ?? '').startsWith(INVALID_PREFIX))
    return { advises, droppedInvalid: (r.droppedInvalid ?? 0) + (r.advises.length - advises.length) }
  }

  // Bind an OM-advised magnetic (a full MAS) into the TAS component's data.magnetic, verbatim (already
  // schema-valid). Reuses Kelvin's bind_part — the envelope's first key ('magnetic') is the family slot.
  function bindMagnetic(tas, ref, mas) {
    const magnetic = mas?.magnetic ?? mas
    return callJson('bind_part', JSON.stringify(tas), ref, JSON.stringify({ magnetic }))
  }

  // junctionTemperature: see junctionTemperatureArg (required; null = not stated). The engine's LTspice export
  // has no junction-temperature form, so for flavor 'ltspice' it is checked but not passed.
  function generateNetlist(tas, flavor, fidelity, junctionTemperature) {
    const tj = junctionTemperatureArg(junctionTemperature)
    if (flavor === 'ltspice') return call('generate_ltspice_circuit', JSON.stringify(tas), JSON.stringify(fidelity))
    if (flavor !== 'ngspice') throw new Error(`generateNetlist: flavor must be 'ngspice' or 'ltspice', got ${JSON.stringify(flavor)}`)
    return call('generate_ngspice_circuit', JSON.stringify(tas), JSON.stringify(fidelity), tj)
  }

  // junctionTemperature: see junctionTemperatureArg (required; null = not stated).
  function simulateNgspice(tas, fidelity, junctionTemperature) {
    return callJson('simulate_ngspice', JSON.stringify(tas), JSON.stringify(fidelity), junctionTemperatureArg(junctionTemperature))
  }

  // A raw ngspice .ac deck through the engine's in-process libngspice (run_ngspice_ac). Resolves to
  // { success: true, error, frequenciesHz, vectors: { <name>: { re, im } } }; a failed run (or an engine
  // built without libngspice) REJECTS with ngspice's own error text rather than resolving success:false.
  async function runNgspiceAc(deck) {
    if (typeof deck !== 'string' || !deck.trim()) throw new Error('runNgspiceAc: deck text is required')
    const r = await callJson('run_ngspice_ac', deck)
    if (!r || r.success !== true) throw new Error(`ngspice .ac run failed: ${r?.error || 'no error text'}`)
    return r
  }

  // The EMI filter's insertion loss: builds the filter deck and the LISN reference deck (emiFilter.js),
  // runs both, and returns { frequenciesHz, ilDb, probe, decks: { filter, reference } }. Arguments are
  // buildEmiFilterAcDeck's ({ cias, models, lisn, mode, source, fStart, fStop, pointsPerDecade }) plus
  // `probe` (EMI_PROBES.line | EMI_PROBES.neutral) — required, like everything else here.
  async function emiFilterInsertionLoss({ cias, models, lisn, mode, source, fStart, fStop, pointsPerDecade, probe } = {}) {
    if (!Object.values(EMI_PROBES).includes(probe)) throw new Error(`emiFilterInsertionLoss: probe must be one of ${Object.values(EMI_PROBES).join(', ')}`)
    const filter = buildEmiFilterAcDeck({ cias, models, lisn, mode, source, fStart, fStop, pointsPerDecade })
    const reference = buildLisnReferenceDeck({ lisn, mode, source, fStart, fStop, pointsPerDecade })
    // libngspice is one engine instance: the worker serialises the two runs anyway
    const ref = await runNgspiceAc(reference)
    const filt = await runNgspiceAc(filter)
    return { ...insertionLossDb(ref, filt, probe), probe, decks: { filter, reference } }
  }

  // ── Kelvin component sourcing (real parts from the TAS DB) ──────────────────
  // Prebuilt per-family index shards (.kidx) are hosted next to the SPA (public/kelvin/) and
  // loaded into the WASM engine on first use of a category; selection then runs fully in-browser
  // over the shard (no backend). Candidates carry MPN / manufacturer / margins / evidence + the
  // record's byte span — the full datasheet envelope is fetched on demand (Range) only when binding.
  const _kelvinShards = new Map() // family -> Promise<meta>
  let _manifestPromise = null

  // Kelvin disabled (kelvinUrl: null) is a configuration, not a failure to paper over: anything that
  // would fetch a shard or a record throws, naming the option.
  function kelvinBase() {
    if (KELVIN_BASE === null) throw new Error('Kelvin is disabled for this Kirchhoff instance (createKirchhoff({ kelvinUrl: null })) — part sourcing needs a kelvinUrl')
    return KELVIN_BASE
  }

  // The deploy pairing record (per family: buildId + sourceSize) that kelvin-index writes beside the
  // shards. Fetched once with cache:'no-store' so a redeploy is seen immediately. Required — it drives
  // shard cache-busting and the bind-time version guard; a shards-without-manifest deploy is a bug we
  // surface rather than paper over.
  function kelvinManifest() {
    if (!_manifestPromise) {
      _manifestPromise = (async () => {
        const res = await fetch(`${kelvinBase()}/manifest.json`, { cache: 'no-store' })
        if (!res.ok) throw new Error(`Kelvin manifest not hosted (HTTP ${res.status}) — deploy manifest.json with the shards`)
        const m = await res.json()
        if (!m?.families) throw new Error('Kelvin manifest malformed (no families)')
        return m
      })()
    }
    return _manifestPromise
  }

  async function manifestEntry(category) {
    const m = await kelvinManifest()
    const e = m.families[category]
    if (!e) throw new Error(`Kelvin manifest has no entry for '${category}'`)
    return e
  }

  // Shard bytes, cache-busted by buildId in Cache Storage so they persist across reloads and a new
  // build (new buildId → new URL) orphans the stale entry (which we evict). Falls back to a plain
  // fetch where Cache Storage is unavailable (a non-secure context).
  // The shard layout this engine build reads, asked of the engine so it cannot
  // drift from the C++ constant.
  let _fmtPromise = null
  function shardFormatVersion() {
    if (!_fmtPromise) _fmtPromise = call('kelvin_shard_format_version')
    return _fmtPromise
  }

  async function fetchShardBytes(category, buildId) {
    // buildId hashes the serialized ROWS and nothing else, so a format bump that
    // leaves a family's rows byte-identical leaves its URL unchanged — while
    // .kidx is served "public, immutable" for a year. The browser then answers
    // from its own cache forever and the new engine rejects what it gets:
    // "unsupported shard format version 10", seen in production after v10 -> v11
    // on every family the bump did not touch. The version the engine expects is
    // part of what makes a response acceptable, so it goes in the URL.
    const fmt = await shardFormatVersion()
    const url = `${kelvinBase()}/${category}.kidx?b=${buildId}&v=${fmt}`
    if (typeof caches === 'undefined') {
      const res = await fetch(url)
      if (!res.ok) throw new Error(`Kelvin shard '${category}' not hosted (HTTP ${res.status})`)
      return new Uint8Array(await res.arrayBuffer())
    }
    const cache = await caches.open('kelvin-shards')
    const hit = await cache.match(url)
    if (hit) return new Uint8Array(await hit.arrayBuffer())
    for (const req of await cache.keys()) {            // drop older builds of this family
      if (req.url.includes(`/${category}.kidx?`) && req.url !== new Request(url).url)
        await cache.delete(req)
    }
    const res = await fetch(url)
    if (!res.ok) throw new Error(`Kelvin shard '${category}' not hosted (HTTP ${res.status})`)
    // The cache is an OPTIMISATION. Its failure must cost speed, never correctness:
    // the bytes are already in `res`, so a shard that cannot be cached still loads.
    // Unguarded, this put took the whole category down — Chrome refuses Cache entries
    // for large responses under some quota conditions, and every family above ~2 MB
    // (magnetic 12.5 MB, capacitor 31.7 MB) threw NetworkError here. On Kelvin, which
    // shares this loader, that showed as "0/12 shards" and no parts while the data sat
    // fetched and intact (Kelvin 3b5c32d, ABT #418).
    try {
      await cache.put(url, res.clone())
    } catch (e) {
      console.warn(`Kelvin shard '${category}' not cached (${e.name}); loading without cache`)
    }
    return new Uint8Array(await res.arrayBuffer())
  }

  function ensureShard(category) {
    if (!_kelvinShards.has(category)) {
      _kelvinShards.set(category, (async () => {
        const entry = await manifestEntry(category)
        const bytes = await fetchShardBytes(category, entry.buildId)
        // Transferred, not cloned: `bytes` wraps the buffer of fetchShardBytes' own arrayBuffer()
        // read (the Cache entry was written from res.clone(), a separate body), and nothing reads it
        // after this call.
        return JSON.parse(unwrap(await rpcTransfer([bytes.buffer], 'kelvin_load_shard', category, bytes)))
      })())
    }
    return _kelvinShards.get(category)
  }

  // The Kelvin search requirements for component `ref` of a TAS Kirchhoff designed: its seed without the
  // keys that stay in the TAS for the simulation (KelvinRequest.hpp, ABT #3693). This is what the part
  // drawer sends to selectCandidates; the raw seed is not a Kelvin request.
  function kelvinSeedRequest(tas, ref) {
    return callJson('kelvin_seed_request', JSON.stringify(tas), ref)
  }

  // Given a BOM row's kind + the Kelvin requirements (kelvinSeedRequest for a designed component; forwarded
  // to Kelvin untouched, so a key Kelvin does not read is refused) (+ converter context for controllers/HV
  // FETs), return a Kelvin SelectionResult ({candidates, rejections, ...}) or {error:'NoCandidates',...}.
  // Cap any single manufacturer at 20% of the candidate list so the ranked Pareto spans many vendors
  // (Kelvin's diversity policy — apply_mfr_policy; without it e.g. a flyback cap list comes back all
  // Panasonic). Kelvin defaults to no cap to stay parity-locked, so the consumer opts in here.
  const KELVIN_MAX_MFR_FRACTION = 0.2

  async function selectCandidates(kind, requirements, context = {}) {
    const category = kelvinCategoryFor(kind)
    if (!category) throw new Error(`no Kelvin category for kind '${kind}'`)
    await ensureShard(category)
    const options = { maxCandidates: 12, maxManufacturerFraction: KELVIN_MAX_MFR_FRACTION }
    if (context.switchingFrequency) options.switchingFrequency = context.switchingFrequency
    if (context.inputVoltage) options.inputVoltage = context.inputVoltage
    if (context.topology) options.topology = context.topology
    // Manufacturer controls (settings; GUI-wired later). The diversity cap defaults
    // to KELVIN_MAX_MFR_FRACTION above; an optional allowlist restricts to named vendors.
    if (context.maxManufacturerFraction != null) options.maxManufacturerFraction = context.maxManufacturerFraction
    if (context.manufacturerAllowlist) options.manufacturerAllowlist = context.manufacturerAllowlist
    return callJson('kelvin_select', category, JSON.stringify(requirements), JSON.stringify(options))
  }

  // Bind (Tier 2): pull the ONE chosen record out of the hosted NDJSON by its byte span and write it
  // into the TAS. Only that record crosses the wire — an HTTP Range read of a few KB, never the
  // ~hundreds-of-MB catalog. The static host must serve <category>.ndjson byte-identical to what the
  // shard was built from (same buildId) and honour Range (a 206). No backend, no API — the server just
  // hands back a file slice; bind_part runs in WASM. Returns the new (schema-valid) TAS object.
  async function bindPart(tas, ref, kind, candidate) {
    let envelope = candidate.envelope   // only set when a native RecordFetcher was injected — never in-browser
    if (envelope === undefined) {
      const category = kelvinCategoryFor(kind)
      if (!category) throw new Error(`no Kelvin category for kind '${kind}'`)
      const { srcOffset, srcLength } = candidate
      if (typeof srcOffset !== 'number' || typeof srcLength !== 'number') {
        throw new Error(`candidate '${candidate.mpn}' carries no byte span (srcOffset/srcLength) to fetch its record`)
      }
      const entry = await manifestEntry(category)
      const res = await fetch(`${kelvinBase()}/${category}.ndjson`,
        // cache: 'no-store' — never let the HTTP cache join in. Chrome keeps ranged reads as a sparse
        // cache entry and sends the NEXT range with If-Range: <cached ETag>. After a data deploy that ETag
        // is stale, so the server (correctly) answers 200 with the whole catalogue, and the 206 check
        // below refuses it: "host ignored Range" for every user who had range-read the file before.
        { headers: { Range: `bytes=${srcOffset}-${srcOffset + srcLength - 1}` }, cache: 'no-store' })
      // A 206 is a genuine ranged read. A 200 means the host IGNORED Range and would stream the whole
      // catalog — refuse without reading the body rather than download hundreds of MB into the tab.
      if (res.status !== 206) {
        throw new Error(res.ok
          ? `${category}.ndjson host ignored Range (HTTP ${res.status}) — enable byte-range serving`
          : `record fetch failed (HTTP ${res.status}) — is ${category}.ndjson hosted next to the shard?`)
      }
      // Version guard: the hosted NDJSON's total size (from Content-Range) MUST equal the size the shard
      // was indexed against (manifest.sourceSize). A mismatch means shard and catalog are from different
      // deploys, so this candidate's byte offsets could point at the wrong record — refuse the bind
      // rather than write a wrong part into the design.
      const total = Number(res.headers.get('Content-Range')?.split('/')[1])
      if (Number.isFinite(total) && total !== entry.sourceSize) {
        throw new Error(`${category}: shard/catalog version mismatch (NDJSON ${total} B vs shard-indexed ${entry.sourceSize} B) — redeploy shards + NDJSON + manifest together`)
      }
      envelope = JSON.parse(await res.text())
    }
    return callJson('bind_part', JSON.stringify(tas), ref, JSON.stringify(envelope))
  }

  // Cross-reference: given an ORIGINAL part's spec block and candidate spec blocks, return Kelvin's
  // deterministic scored substitutes. The blocks are the ranker's flat ones, e.g. for a MOSFET
  // {mpn, vds, id, rds_on, lifecycle_status}; every candidate must carry lifecycle_status (null when
  // its record states none). A selectCandidates candidate is NOT a spec block and is rejected by
  // name. A kind Kelvin has no ranking rules for (Controller) is rejected too. Result: {category, original_verified, candidates:
  // [{mpn, status, penalty, params, ...}]}, ranked best-first. Runs fully
  // in-browser over the WASM ranker, NO LLM (Kirchhoff's program-only mode; the
  // same authority Heaviside runs its LLM chooser over). `originalVerified=false`
  // applies the honesty cap (an unidentified original never yields 'recommended').
  function crossReference(kind, original, candidates, { originalVerified = true, maxResults = 12 } = {}) {
    const category = kelvinCategoryFor(kind)
    if (!category) throw new Error(`no Kelvin category for kind '${kind}'`)
    const options = { original_verified: originalVerified, max_results: maxResults }
    return callJson(
      'cross_reference_string',
      category,
      JSON.stringify(original),
      JSON.stringify(candidates),
      JSON.stringify(options),
    )
  }

  // The instance. Also a Vue plugin: app.use(kh) makes it injectable (useKirchhoff() / the components).
  const instance = {
    options: Object.freeze({ wasmUrl: WASM_URL, kelvinUrl: KELVIN_BASE, openMagneticsOrigin: OPENMAGNETICS_ORIGIN,
                             telemetry: telemetry !== false }),
    kelvinEnabled: KELVIN_BASE !== null,
    track,
    loadEngine, processConverter, topologyWaveforms, componentWaveforms, realizeTas, extractOperatingPoint,
    mainMagneticInputs, enrichMagneticWaveforms, designMagneticInOpenMagnetics, suggestMagneticsInOpenMagnetics,
    bindMagnetic, generateNetlist, simulateNgspice, runNgspiceAc, emiFilterInsertionLoss,
    kelvinCategoryFor, kelvinSeedRequest, selectCandidates, bindPart, crossReference,
    // Stop the worker (and with it the WASM heap). Pending calls reject; a later call starts a fresh worker.
    terminate() {
      if (!worker) return
      worker.terminate()
      worker = null
      for (const p of pending.values()) p.reject(new Error('Kirchhoff engine terminated'))
      pending.clear()
    },
    install(app) { app.provide(KIRCHHOFF_KEY, instance) },
  }
  return instance
}
