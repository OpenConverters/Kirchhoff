// Node test for the analysis junction temperature at the WASM exports (Alf 2026-12-08: the CALLER states it, no
// default). generate_ngspice_circuit, simulate_ngspice, extract_operating_point and component_waveforms each have a
// second form (embind overload by argument count) whose LAST argument is the junction temperature [degC]: a number
// states it; null / undefined, and the forms without it, state none -> SAS refuses every DATASHEET semiconductor
// (code SEMICONDUCTOR_CONVERSION_REFUSAL, data.reason "JunctionTemperatureNotStated"). The C++ forms are
// tests/test_lowering_requests.cpp [paths]; the Python ones tests/test_junction_temperature.py.
//
// Real part: Vishay 1N5404 (TAS/data/diodes.ndjson, the record Kirchhoff's catalogue resolver matches) bound to D1
// of a 24 V -> 12 V / 24 W buck at 250 kHz. Needs the ngspice-enabled module (see test_libkirchhoff_ngspice.mjs):
//   node tests/wasm/test_libkirchhoff_tj.mjs [<build-dir>/kirchhoff.js]   (default ../../build-wasm-ng/kirchhoff.js)
// A missing catalogue FAILS the test, never skips it.
import fs from 'node:fs';
import readline from 'node:readline';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

const modulePath = process.argv[2] ? pathToFileURL(path.resolve(process.argv[2])).href : '../../build-wasm-ng/kirchhoff.js';
const { default: createKirchhoffModule } = await import(modulePath);
const PSMA = process.env.KIRCHHOFF_PSMA_ROOT || '/home/alf/PSMA';

// The match CatalogueResolver.cpp states_part_number makes.
function statesPartNumber(rec, pn) {
  const infos = [];
  for (const v of Object.values(rec)) {
    if (!v || typeof v !== 'object' || Array.isArray(v)) continue;
    if (v.manufacturerInfo && typeof v.manufacturerInfo === 'object') infos.push(v.manufacturerInfo);
    for (const v2 of Object.values(v))
      if (v2 && typeof v2 === 'object' && v2.manufacturerInfo && typeof v2.manufacturerInfo === 'object')
        infos.push(v2.manufacturerInfo);
  }
  return infos.some((mi) => mi.reference === pn || mi.datasheetInfo?.part?.partNumber === pn);
}

async function diodeRecord(pn) {
  const file = `${PSMA}/TAS/data/diodes.ndjson`;
  const found = [];
  const rl = readline.createInterface({ input: fs.createReadStream(file), crlfDelay: Infinity });
  for await (const line of rl) {
    if (!line.includes(pn)) continue;
    const rec = JSON.parse(line);
    if (statesPartNumber(rec, pn)) found.push(rec);
  }
  if (found.length !== 1) throw new Error(`${pn}: ${found.length} records in ${file}`);
  return found[0];
}

const M = await createKirchhoffModule();
let fails = 0;
const check = (name, cond) => { console.log(`${cond ? 'PASS' : 'FAIL'}  ${name}`); if (!cond) fails++; };

const spec = JSON.stringify({
  designRequirements: {
    inputVoltage: { minimum: 20, nominal: 24, maximum: 28 },
    switchingFrequency: { nominal: 250e3 },
    outputs: [{ name: 'out', voltage: { nominal: 12 } }],
  },
  operatingPoints: [{ name: 'op', inputVoltage: 24, ambientTemperature: 25, outputs: [{ name: 'out', power: 24 }] }],
});
const designed = M.design_tas('buck', spec);
check('design_tas(buck) ok', designed.startsWith('{'));
const tasDoc = JSON.parse(designed);
const diode = await diodeRecord('1N5404');
let bound = 0;
for (const st of tasDoc.topology.stages)
  for (const c of st.circuit?.components ?? []) if (c.name === 'D1') { c.data = diode; bound++; }
check('D1 bound to the 1N5404 record', bound === 1);
const tas = JSON.stringify(tasDoc);
const req = JSON.stringify({ origin: 'REQUIREMENTS' });

const PREFIX = 'Exception: ';
const refusedWithoutTj = (name, out) => {
  let ok = false;
  if (out.startsWith(PREFIX)) {
    const e = JSON.parse(out.slice(PREFIX.length)).error;
    ok = e.code === 'SEMICONDUCTOR_CONVERSION_REFUSAL' && e.data?.reason === 'JunctionTemperatureNotStated';
  }
  check(`${name}: refused JunctionTemperatureNotStated`, ok);
  if (!ok) console.log('   ', out.slice(0, 300));
};
// The parsed result, or null when it is not JSON (an api error string): its checks then FAIL instead of throwing.
const parsed = (out) => { try { return JSON.parse(out); } catch { return null; } };
const notRefused = (name, out) => {
  const ok = !out.startsWith(PREFIX);
  check(`${name}: lowered`, ok);
  if (!ok) console.log('   ', out.slice(0, 300));
  return out;
};

// generate_ngspice_circuit
refusedWithoutTj('generate_ngspice_circuit(tas, fid)', M.generate_ngspice_circuit(tas, req));
refusedWithoutTj('generate_ngspice_circuit(tas, fid, null)', M.generate_ngspice_circuit(tas, req, null));
const deck = notRefused('generate_ngspice_circuit(tas, fid, 25)', M.generate_ngspice_circuit(tas, req, 25));
check('the deck carries D1', !deck.startsWith(PREFIX) && deck.includes('D1'));

// simulate_ngspice (its refusal is the api envelope too: assembly runs inside guarded())
refusedWithoutTj('simulate_ngspice(tas, fid)', M.simulate_ngspice(tas, req));
refusedWithoutTj('simulate_ngspice(tas, fid, undefined)', M.simulate_ngspice(tas, req, undefined));
const sim = notRefused('simulate_ngspice(tas, fid, 25)', M.simulate_ngspice(tas, req, 25));
check('simulate_ngspice(tas, fid, 25) success', parsed(sim)?.success === true);

// extract_operating_point
refusedWithoutTj('extract_operating_point(tas, ngspice, "", fid)', M.extract_operating_point(tas, 'ngspice', '', req));
refusedWithoutTj('extract_operating_point(.., null)', M.extract_operating_point(tas, 'ngspice', '', req, null));
const op = notRefused('extract_operating_point(.., 25)', M.extract_operating_point(tas, 'ngspice', '', req, 25));
check('extract_operating_point(.., 25) has windings', (parsed(op)?.excitationsPerWinding || []).length >= 1);

// component_waveforms
refusedWithoutTj('component_waveforms(tas, fid, {})', M.component_waveforms(tas, req, '{}'));
refusedWithoutTj('component_waveforms(.., null)', M.component_waveforms(tas, req, '{}', null));
const cw = notRefused('component_waveforms(.., 25)', M.component_waveforms(tas, req, '{}', 25));
check('component_waveforms(.., 25) has components', (parsed(cw)?.components || []).length >= 1);

// A junction temperature that is not a number is a caller error (thrown, not lowered at some value).
let threw = false;
try { M.generate_ngspice_circuit(tas, req, '25'); } catch (e) { threw = true; }
check('a string junction temperature throws', threw);

console.log(fails === 0 ? '\nALL JUNCTION-TEMPERATURE WASM CHECKS PASSED' : `\n${fails} FAILED`);
process.exit(fails === 0 ? 0 : 1);
