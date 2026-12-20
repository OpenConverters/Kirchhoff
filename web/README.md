# Kirchhoff web — converter design bench

A static, fully client-side frontend for the Kirchhoff engine: pick one of the
24 implemented topologies, enter the spec, and SOLVE runs the analytical
engine **in WebAssembly in the browser** — no server, nothing leaves the page.

Visual identity: sibling of the Heaviside bench UI (same instrument
discipline — graticule, mono readouts, dark panels) but a different
instrument: amber-phosphor schematic-capture workstation instead of the aqua
CRT oscilloscope.

## Features

- **Topology picker** — all 24 engine topologies grouped by family, with
  working presets per topology (AC input + line frequency for PFC/Vienna,
  dual outputs for the isolated bucks…). Roadmap topologies shown greyed.
- **Spec form** — Vin range, outputs (multi-output supported), fs, and an
  advanced section: efficiency, isolation, ambient, extra operating points.
- **Schematic tab** — hand-drawn SVG power-path sketch (11 topologies so
  far), annotated with the designed values; every component is a clickable
  hotspot. MOSFET geometry ported from
  [chris-pikul/electronic-symbols](https://github.com/chris-pikul/electronic-symbols)
  (MIT).
- **BOM tab** — every TAS component with kind, stage, designed value and
  rating requirements; click for the full requirement set (this is exactly
  what a TAS-DB part matcher will consume later).
- **Waveforms tab** — a unified picker over **every component**: magnetics
  (per-winding current/voltage) *and* switches, diodes, capacitors and
  resistors (per-component V/I). Magnetic windings are synthesized 1:1 from
  the MAS processed descriptors (a JS port of MKF `WaveformProcessor::
  create_waveform`) or measured by ngspice; non-magnetic devices come from a
  single ngspice run (`component_waveforms`) that reads every device's
  terminal current via explicit `.save @dev[key]` lines and its voltage from the node
  differences — so a MOSFET shows its V_DS + switch current, a diode its V_AK
  + forward current, a cap its ripple voltage + current. Includes a MAS-Inputs
  JSON download for the MagneticAdviser, and the three export buttons below.
- **Click any part** (schematic hotspot or BOM row) → the drawer shows its
  requirements *and* its simulated waveforms.
- **Diagnostics tab** — CCM/DCM, duty, per-OP winding stress table,
  capacitor ratings, computed magnetics.
- **Netlist tab** — generate/copy/download the ngspice or LTspice deck of
  the exact design (fidelity: ideal / datasheet / MKF models), with stop
  time and max step overrides.

## Waveform export

The Waveforms tab exports what it draws, in two formats (`src/waveExport.js`):

- **⭳ CSV** — the selected target; **⭳ CSV all** — every magnetic winding plus
  every component an ngspice run has produced. Wide layout: one `time [s]`
  column, one column per signal, and a `provenance` row under the header saying
  whether each column is `sampled` or `synthesized`.
- **⭳ JSON** — the same set as PEAS/MAS operating points: each magnetic is a MAS
  `inputs/operatingPoint.json`, each two-terminal part a PEAS
  `twoTerminalOperatingPoint.json`, each MOSFET a PEAS
  `multiPortOperatingPoint.json` whose `drain` port carries the V_DS/I_D pair.

A CSV column header **is** the signal's path in the companion JSON
(`T1.excitationsPerWinding[0].current [A]`), so the two files name the same
thing the same way, in the schemas' own vocabulary.

Two honesty rules the format enforces:

- A **synthesized** column is the closed form of the `processed` descriptor
  evaluated on the file's time grid (exact for a piecewise-linear
  reconstruction) — never presented as simulated.
- A **sampled** signal on a different time base (a PFC line-cycle window beside
  a switching-cycle one) is *not* resampled and *not* dropped: it is omitted
  from the wide CSV, named in a `#` header line, and exported in full in the
  JSON.

The engine serialises unset optionals as explicit `null`, and a null is a
*present* property to a schema — `{ancillaryLabel: null, numberPeriods: null,
data, time}` matches neither branch of the waveform `oneOf`. The export strips
them, which is what makes it validate. Gates:

```bash
npm run test:unit                                        # the builders
npx playwright test --project=export                     # the downloaded bytes
PYTHONPATH=build-native python3 ../tests/test_export_schema.py   # PEAS/MAS validity
```

`web/scripts/buildExportJson.mjs` builds the same export outside the browser
(engine dump on stdin → JSON, or `--csv`), which is what the schema gate drives.

## Develop / build

```bash
npm install
npm run dev      # syncs kirchhoff.js from ../build-wasm-kh, serves on :5173
npm run build    # static site in dist/ — host anywhere
```

`public/kirchhoff.js` is the single-file Emscripten build (WASM embedded,
ngspice linked in, ~14 MB) copied from `../build-wasm-ng/` by the
`sync-wasm` script. To rebuild it:

```bash
source ~/emsdk/emsdk_env.sh
emcmake cmake -S .. -B ../build-wasm-ng -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DKIRCHHOFF_BUILD_PYBIND=OFF -DENABLE_NGSPICE=ON
cmake --build ../build-wasm-ng --target libKirchhoff -j3
```

The WASM ngspice is Kirchhoff's bundled one (`cmake/BundledNgspice.cmake`): the same ngspice 47 tarball
and `patches/ngspice/` as the native build (KLU + XSPICE), compiled with emconfigure, plus
`patches/ngspice-wasm/` (no XSPICE code-model plug-ins: WASM cannot dlopen). `NGSPICE_LIB` is a configure
error; a build dir configured with it before (ngspice 45.2) must be configured afresh.

## As a Vue 3 package

The bench's engine facade and three of its views ship as a library (`src/lib/index.js`, built with
`npm run build:lib` → `dist-lib/kirchhoff-vue.js` + `dist-lib/kirchhoff-vue.css`, Vue external). The
app itself is built on the same pieces.

```js
import { createKirchhoff, KhConverterForm, KhSchematic, KhWaveforms } from './dist-lib/kirchhoff-vue.js'
import './dist-lib/kirchhoff-vue.css'

const kh = createKirchhoff({
  wasmUrl: '/engine/kirchhoff.js',  // the single-file WASM build, served by the host (required)
  kelvinUrl: null,                  // Kelvin shard base URL; null = part sourcing disabled (calls throw)
  telemetry: false,                 // true → OpenConverters sink, or a function (event, props)
})
createApp(App).use(kh)              // provides the instance to the components (or pass :engine)
```

- `<KhConverterForm>` — topology dial/list, variant, spec, knobs, Solve. Props `state?` (a
  `useConverterForm()` object, when the host owns the form), `engine?`, `topology?`, `solver?`;
  emits `solved(result)`, `error(message)`.
- `<KhSchematic>` — props `topology`, `tas` or `result`, `bom?`, `variant?`, `selectable?:
  (component) => boolean` (component = BOM row: `{ ref, kind, … }`), `selectedRef?`; emits
  `select(ref)`. Parts the predicate rejects are faded and neither clickable nor focusable.
- `<KhWaveforms>` — props `componentRef`, `waves?` (a `componentWaveforms()` payload) or `tas?` (it
  then simulates), `periods?`, `fill?`; emits `loaded`, `error`.

Importing the package does nothing by itself — no worker, fetch, telemetry or window global. Every
rule in the stylesheet is scoped as `:where(.kh-root) …`, so put the components inside an element with
class `kh-root`. Colours and fonts are `--kh-*` custom properties declared on `.kh-root` (the default
set is the app's dark theme); override any of them on your wrapper, or add `kh-theme-wurth` next to
`kh-root` for the bundled light theme (Würth red `#e3000b` on white, `src/lib/themes/wurth.css`):

```html
<div class="kh-root kh-theme-wurth">…</div>
<style>.kh-root.my-brand { --kh-amber: #0055a4; --kh-amber-rgb: 0, 85, 164; }</style>
```

## Engines

Both engines run **in the browser**, inside a Web Worker (`src/worker.js`)
so multi-second transients never freeze the UI. **ngspice is the default**;
the transient runs `settlePeriods` (default 100) switching periods before
the `showPeriods` (default 5) displayed ones — both in Advanced, flowing to
the engine via `spec.config.tranStopTime` (DC topologies; PFC/Vienna manage
line-cycle-scale windows themselves). Slow converters (large output caps)
may need 400+ settle periods to fully converge.

- **analytical** — instant; full waveforms for every captured magnetic come
  from the engine's `analyticalWaveforms` (the `design_tas_full` /
  `process_converter` out-of-band capture), including the resonant /
  phase-shift `custom`-label families.
- **ngspice** — real libngspice-42 compiled to WASM and linked into
  `kirchhoff.js` (see `deps/ngspice-wasm/build-wasm.sh`). The engine
  dropdown runs the whole solve through the simulator (~1–5 s); the
  waveforms tab also has a per-magnetic "▶ ngspice this magnetic" button.
  The ngspice extraction rebuilds winding *currents* from the transient;
  voltages remain analytical.

## Component models (ideal vs datasheet-derived)

The **Component models** control (Simulation row) chooses how the ngspice
re-sims (component waveforms, per-magnetic, netlist) model each part:

- **ideal switches** — the default; ideal switch (Ron 0.01 Ω) + ideal diode.
- **datasheet-derived (real conduction)** — `realize_tas` adds a
  requirements-derived model to every MOSFET/diode: real Rds(on) / forward
  drop / ratings taken from the design's own requirements. No fabricated
  parasitics (Coss/Cj/body-diode aren't known without a sourced part, so
  they're omitted per the no-fallback rule) — it's an honest real-*conduction*
  model, a strict improvement over ideal for loss/stress, not a claim of a
  specific catalog part. A realized MOSFET shows its true ~Rds(on)·I on-state
  V_DS drop instead of the near-zero ideal one.
- **MKF magnetic models** — shown but disabled: real cores need the MKF
  MagneticAdviser core export (a separate integration).

`component_waveforms` handles both single-atom (ideal) and multi-atom real
device leaves (switch + Coss + body diode, cap + ESR) by matching the device's
own conduction branch in the saved device-current vectors.

## Known gaps / next steps

- **Real sourced parts / parasitics (Coss, Cj)**: need the TAS DB — the
  datasheet-derived models cover conduction only, not switching parasitics.
- **MKF magnetic models**: need the MagneticAdviser core export wired into KH.
- **TAS DB part suggestions**: the part drawer has the placeholder; the
  requirement JSON shown there is the intended query payload.
- Schematic sketches for the remaining topologies (acf, weinberg, psfb,
  pshb, src, cllc, clllc, isolated bucks, pfc, vienna, two-switch forward).
- Builders design from `operatingPoints[0]` only — extra operating points
  in the form are carried in the TAS but don't produce extra stress rows yet.
