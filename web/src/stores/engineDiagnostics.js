// The engine log: every failed engine call, as the engine coded it, for the EngineLogPanel (ported from the
// OpenMagnetics WebFrontend's store of the same name, without its MKF settings and log collector — Kirchhoff's
// engine reports through its coded refusals, not a log).
//
// kh.js hands each failed call to createKirchhoff's onEngineError (main.js wires it to recordEngineError):
// { fn, code, codeNumber, reason, message, data }. The record is decided on the engine's code (and data.reason),
// never on its message text: the message is kept only to be read. Identical failures (same call, code, reason
// and message) are counted on one record, as the OpenMagnetics panel does. Always on: there is no setting that
// hides it, because a refusal nobody can see is how ABT #3548 stayed silent (a bound part's component run was
// refused while the part drawer covered the only banner that said so).
import { reactive } from 'vue'

const MAXIMUM_RECORDS = 2000

export const engineDiagnostics = reactive({
  records: [],
  nextRecordId: 1,
  panelOpen: false,
  // Failed calls, repeats included (the collapsed button's counter).
  get errorCount() {
    return this.records.filter((r) => r.level === 'ERROR').reduce((n, r) => n + r.count, 0)
  },
  clearRecords() {
    this.records.splice(0)
  },
})

function sameFailure(r, e) {
  return r.module === e.fn && r.code === e.code && r.codeNumber === e.codeNumber && r.reason === e.reason &&
    r.message === e.message
}

// One failed engine call (kh.js onEngineError).
export function recordEngineError(e) {
  if (typeof e?.fn !== 'string' || !e.fn) throw new Error('recordEngineError: the failed engine call (fn) is required')
  const code = e.code ?? null
  const existing = engineDiagnostics.records.find((r) => sameFailure(r, { ...e, code }))
  if (existing) {
    existing.count++
    existing.timestamp = Date.now()
    return existing
  }
  const record = {
    id: engineDiagnostics.nextRecordId++,
    timestamp: Date.now(),
    // Every failed call is an ERROR: the call produced no result. A coded refusal and a failure without a code
    // (the worker threw: an embind argument error, a WASM trap) alike; the engine reports no warnings here.
    level: 'ERROR',
    module: e.fn,
    code,
    codeNumber: e.codeNumber ?? null,
    reason: e.reason ?? null,
    message: String(e.message ?? ''),
    count: 1,
  }
  engineDiagnostics.records.push(record)
  if (engineDiagnostics.records.length > MAXIMUM_RECORDS)
    engineDiagnostics.records.splice(0, engineDiagnostics.records.length - MAXIMUM_RECORDS)
  return record
}
