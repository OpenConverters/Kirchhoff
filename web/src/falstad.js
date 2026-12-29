// CIAS-driven CircuitJS1 (Falstad) export: an animated "energy conversion in action" view of the
// solved design. Components, values and CONNECTIVITY all come from the TAS's inline CIAS bricks —
// the exact structure the ngspice deck is generated from — so the visual sim can never drift from
// the simulated circuit. The only hand-authored part is GEOMETRY (CIAS carries no coordinates and
// circuitjs1 has no netlist import: its text format is elements on a 16px grid). Every generation
// re-verifies the drawn wiring against the flattened CIAS nets and THROWS on any mismatch — the
// runtime equivalent of scripts/checkSchematicNets.mjs for the SVG schematic.
//
// Time scaling: circuitjs1 is a real-time toy simulator — at a real fsw (60 kHz–1 MHz) nothing is
// watchable. We apply a similarity transform: fsw/k with every L and C scaled *k. Duty, turns
// ratio, voltages, currents, ripple fractions and the CCM/DCM boundary are all invariant; the
// waveforms are identical, just stretched in time. Numbers still come from ngspice — this view is
// for intuition only.
//
// circuitjs1 is GPLv2 and a compiled GWT app; it is embedded as a SEPARATE page (iframe / new tab
// via the documented ?cct= URL parameter), never linked into this MIT bundle. It is SELF-HOSTED
// under /circuitjs/ (mirrored, no external hosts) so the bench has no runtime dependency on
// falstad.com; the canvas is themed to the KH phosphor palette via kh-theme.css + the color params.

import { flattenNets, ciasComponents, resolveDim, referenceNets } from './cias.js'

const VISUAL_HZ = 500 // what the design's fsw is scaled down to (watchable scope + current dots)

// Self-hosted CircuitJS1 host page (served from web/public/circuitjs/, deploys with the SPA).
const CIRCUITJS_BASE = 'circuitjs/circuitjs.html' // relative to the SPA base (served at site root)
// KH phosphor palette for the canvas: amber wires/current, warm/cool voltage polarity, near-black bg.
const KH_COLORS = {
  positiveColor: '%23ffd98a', negativeColor: '%237fd0ff', neutralColor: '%23c98a3a',
  currentColor: '%23ffb347', selectColor: '%23ffffff',
}
const khColorQuery = Object.entries(KH_COLORS).map(([k, v]) => `${k}=${v}`).join('&')

// ── per-topology placement maps: geometry ONLY (refdes -> falstad element + electrical pin coords).
// Pin coordinate contract per element type (16px grid):
//   c/r  two posts at the given endpoints
//   T    posts (x,y) (x,y+32) primary, (x2,y) (x2,y+32) secondary; flags 4 = secondary dot at bottom
//   f    flags 32 (body diode, no flip): gate at (x1,y1), drain (x2,y2-16), source (x2,y2+16)
//   d    anode at (x1,y1), cathode at (x2,y2)

// LLC and SRC share an identical half-bridge + series-resonant-tank primary and differ only in the
// secondary rectifier (RECTIFIER_3 variant axis). One layout handles BOTH variants of the axis:
//   • fullBridge   — T1 is a 2-winding transformer (`T`) into a 4-diode bridge DH1/DH2/DL1/DL2.
//   • centerTapped — T1 is a 3-winding custom transformer (`406`, one primary + two center-tapped
//                    secondaries) into a 2-diode full-wave rectifier D1/D2 (the DEFAULT variant).
// The engine emits DH*/DL* for full-bridge and D1/D2 for center-tapped, so each rectifier's diodes are
// `optional` and its wiring is gated by `needs`; the T1 pin-set + element line switch on how many
// secondary windings the design actually has (turnsRatios length: 1 = one secondary, ≥2 = center tap).
// currentDoubler is not laid out (its diodes are D1/D2 too but on a different secondary), so it degrades
// to the "no placement" skip. Coordinates: 16px grid; the two rectifiers share the Cout/Rload/vout rail.
// A layout may replace an un-convergeable FET bridge with ideal square-wave leg sources (`drive`,
// ABT#262). Anchor each source between its leg MID (post0) and the Vin+ RAIL (post1): CircuitJS1 sets
// V(post1) − V(post0) = source, so the mid sits at Vin − square. Feeding it the COMPLEMENT square
// (duty 1−D, phase φ − 2πD) makes the mid reproduce the physical leg exactly — 0..+Vin, high for a
// fraction D of the period — AND keeps the Vin source part of the circuit. Referencing the sources to
// gnd instead (the old form) drove every primary node to 0..−Vin and left the Vin+ rail on dead stubs.
const legSrc = (c, x, yMid, yBus, duty, phase = 0) =>
  `v ${x} ${yMid} ${x} ${yBus} 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} ${phase - 2 * Math.PI * duty} ${1 - duty}`

function LLC_LAYOUT() {
  const isCT = (q) => (q.req.turnsRatios?.length ?? 0) >= 2  // center-tapped: two secondary windings
  return {
    // Q1/Q2 (the totem-pole half-bridge) are NOT placed as MOSFETs — CircuitJS1 can't converge them
    // (ABT#262). They're consumed by `drive` below, which emits an ideal switch-node square source.
    place: {
      Chi:     { pins: { 1: [272, 112], 2: [272, 304] }, line: (q, c) => `c 272 112 272 304 0 ${c.C(q)} ${c.vin / 2}` },
      Clo:     { pins: { 1: [272, 304], 2: [272, 400] }, line: (q, c) => `c 272 304 272 400 0 ${c.C(q)} ${c.vin / 2}` },
      Rbal_hi: { pins: { 1: [336, 112], 2: [336, 304] }, line: (q, c) => `r 336 112 336 304 0 ${c.R(q)}` },
      Rbal_lo: { pins: { 1: [336, 304], 2: [336, 400] }, line: (q, c) => `r 336 304 336 400 0 ${c.R(q)}` },
      Cr:      { pins: { 1: [512, 208], 2: [624, 208] }, line: (q, c) => `c 512 208 624 208 0 ${c.C(q)} 0` },
      Lr:      { pins: { primary_start: [624, 208], primary_end: [720, 208] }, line: (q, c) => `l 624 208 720 208 0 ${c.Lm} 0` },
      T1: {
        // full-bridge: 2-winding T with a single secondary (816). center-tapped: 3-winding 406 whose
        // primary spans the left column (736: y..y+80) and the two secondaries stack on the right (848).
        pins: (q) => isCT(q)
          ? { primary_start: [736, 192], primary_end: [736, 272],
              secondary1_start: [848, 192], secondary1_end: [848, 224],
              secondary2_start: [848, 240], secondary2_end: [848, 272] }
          : { primary_start: [736, 208], primary_end: [736, 240],
              secondary1_start: [816, 208], secondary1_end: [816, 240] },
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
          return isCT(q)
            ? `406 736 192 848 192 0 ${c.L(q)} 0.999 1:${sec},${sec} 3 0 0 0`
            : `T 736 208 816 208 0 ${c.L(q)} ${sec} 0 0 0.999`
        },
      },
      // ── full-bridge secondary rectifier (DH*/DL*) — present only in the fullBridge variant ──
      DH1:  { optional: true, pins: { anode: [880, 208], cathode: [880, 160] }, line: () => 'd 880 208 880 160 2 default' },
      DH2:  { optional: true, pins: { anode: [976, 240], cathode: [976, 160] }, line: () => 'd 976 240 976 160 2 default' },
      DL1:  { optional: true, pins: { anode: [880, 400], cathode: [880, 288] }, line: () => 'd 880 400 880 288 2 default' },
      DL2:  { optional: true, pins: { anode: [976, 400], cathode: [976, 320] }, line: () => 'd 976 400 976 320 2 default' },
      // ── D1/D2 serve TWO variants, so their role/orientation is design-dependent (c.has('Lo1')):
      //   • center-tapped (DEFAULT): RECTIFY — anode at a secondary outer end, cathode → Vout rail.
      //   • current-doubler:         FREEWHEEL — cathode at a secondary end (the Lo node), anode → gnd.
      D1: { optional: true,
        pins: (q, c) => c.has('Lo1') ? { anode: [848, 336], cathode: [848, 208] } : { anode: [912, 192], cathode: [912, 160] },
        line: (q, c) => c.has('Lo1') ? 'd 848 336 848 208 2 default' : 'd 912 192 912 160 2 default' },
      D2: { optional: true,
        pins: (q, c) => c.has('Lo1') ? { anode: [816, 336], cathode: [816, 240] } : { anode: [976, 272], cathode: [976, 160] },
        line: (q, c) => c.has('Lo1') ? 'd 816 336 816 240 2 default' : 'd 976 272 976 160 2 default' },
      // ── current-doubler output stage: two inductors (Lo1 off secondary end A, Lo2 off end B) sum into
      // Cout; Rlb is a tiny series balance resistor in Lo2's leg. present only in the doubler variant.
      Lo1: { optional: true, pins: { primary_start: [880, 208], primary_end: [1008, 208] }, line: (q, c) => `l 880 208 1008 208 0 ${c.L(q)} 0` },
      Lo2: { optional: true, pins: { primary_start: [880, 272], primary_end: [1008, 272] }, line: (q, c) => `l 880 272 1008 272 0 ${c.L(q)} 0` },
      Rlb: { optional: true, pins: { 1: [1008, 272], 2: [1008, 208] }, line: (q, c) => `r 1008 272 1008 208 0 ${c.R(q)}` },
      Cout: { pins: { 1: [1040, 160], 2: [1040, 400] }, line: (q, c) => `c 1040 160 1040 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // ── common: Vin bus, half-bridge switch node, resonant tank, split-cap midpoint, gnd corner ──
      // Vin+ rail ends at the split-cap / balance-divider column (336): the run out to 448 existed only
      // to reach Q1's drain, and went with the FETs the ideal `drive` replaced (as did the Q1/Q2 post
      // stubs at 448/y=144,176,256,288 and the 336/384 spurs).
      [176, 112, 272, 112], [272, 112, 336, 112],
      [448, 208, 512, 208],
      [720, 208, 736, 208],                                   // Lr end → T1 primary-start approach
      [272, 304, 336, 304], [336, 304, 736, 304],             // split-cap midpoint rail → T1 primary_end drop
      [176, 400, 272, 400], [272, 400, 336, 400], [336, 400, 448, 400],
      [1040, 160, 1104, 160], [1040, 400, 1104, 400],         // Cout ↔ Rload rails (shared)
      // ── full-bridge secondary (needs DH1): T1 single secondary → 4-diode bridge → Vout/gnd rails ──
      { pts: [736, 240, 736, 304], needs: ['DH1'] },          // primary_end(240) → midpoint rail
      { pts: [816, 208, 880, 208], needs: ['DH1'] }, { pts: [880, 208, 880, 288], needs: ['DH1'] },
      { pts: [816, 240, 976, 240], needs: ['DH1'] }, { pts: [976, 240, 976, 320], needs: ['DH1'] },
      { pts: [880, 160, 976, 160], needs: ['DH1'] }, { pts: [976, 160, 1040, 160], needs: ['DH1'] },
      { pts: [448, 400, 880, 400], needs: ['DH1'] }, { pts: [880, 400, 976, 400], needs: ['DH1'] }, { pts: [976, 400, 1040, 400], needs: ['DH1'] },
      // ── center-tapped secondary (D1 present, no Lo1): 406 primary + two secondaries → D1/D2 → Vout ──
      { pts: [736, 208, 736, 192], needs: ['D1'], not: ['Lo1'] }, // Lr approach → 406 primary_start(192)
      { pts: [736, 272, 736, 304], needs: ['D1'], not: ['Lo1'] }, // 406 primary_end(272) → midpoint rail
      { pts: [848, 192, 912, 192], needs: ['D1'], not: ['Lo1'] }, // secondary1 outer end → D1 anode
      { pts: [848, 272, 976, 272], needs: ['D1'], not: ['Lo1'] }, // secondary2 outer end → D2 anode
      { pts: [848, 224, 848, 240], needs: ['D1'], not: ['Lo1'] }, // join the center tap (sec1_end + sec2_start)
      { pts: [848, 240, 808, 240], needs: ['D1'], not: ['Lo1'] }, { pts: [808, 240, 808, 400], needs: ['D1'], not: ['Lo1'] }, // tap → gnd
      { pts: [912, 160, 976, 160], needs: ['D1'], not: ['Lo1'] }, { pts: [976, 160, 1040, 160], needs: ['D1'], not: ['Lo1'] }, // D cathodes → Vout
      { pts: [448, 400, 808, 400], needs: ['D1'], not: ['Lo1'] }, { pts: [808, 400, 1040, 400], needs: ['D1'], not: ['Lo1'] }, // gnd rail
      // ── current-doubler secondary (needs Lo1): single-secondary T → two output inductors → Vout ──
      { pts: [736, 240, 736, 304], needs: ['Lo1'] },          // single-sec primary_end(240) → midpoint rail
      { pts: [816, 208, 848, 208], needs: ['Lo1'] }, { pts: [848, 208, 880, 208], needs: ['Lo1'] }, // node A: T1 sec_start → D1 cathode → Lo1 (chained, never overdrawn)
      { pts: [816, 240, 880, 240], needs: ['Lo1'] }, { pts: [880, 240, 880, 272], needs: ['Lo1'] }, // node B: T1 sec_end → Lo2 (D2 cathode is on the sec_end post)
      { pts: [1008, 208, 1008, 160], needs: ['Lo1'] }, { pts: [1008, 160, 1040, 160], needs: ['Lo1'] }, // Lo1 end / Rlb → Vout → Cout
      { pts: [816, 336, 848, 336], needs: ['Lo1'] }, { pts: [848, 336, 848, 400], needs: ['Lo1'] }, // D1/D2 anodes → gnd rail
      { pts: [448, 400, 848, 400], needs: ['Lo1'] }, { pts: [848, 400, 1040, 400], needs: ['Lo1'] },  // gnd rail (Cout return)
    ],
    synth: (c) => [
      { line: `v 176 400 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 400], [176, 112]], attach: { '176,112': ['Chi', '1'], '176,400': ['Clo', '2'] } },
      { line: 'g 176 400 176 416 0', posts: [[176, 400]] },
      { line: `r 1104 160 1104 400 0 ${c.rload}`, tag: 'Rload', posts: [[1104, 160], [1104, 400]], attach: { '1104,160': ['Cout', '1'], '1104,400': ['Cout', '2'] } },
      { line: '207 1040 160 1088 160 0 vout', posts: [[1040, 160]] },
    ],
    // Ideal half-bridge drive (ABT#262): the switch node (448,208) swings a 0..Vin square at fsw, duty D
    // against the Vin− rail (448,400) — the totem-pole's output — in place of the two un-convergeable
    // MOSFETs Q1/Q2. Tagged 'Q1' so the switch/overview scopes plot the switch-node waveform.
    // NOTE the sign: CircuitJS1 sets V(post1) − V(post0) = source, so with the − rail as post1 the drawn
    // node actually swings 0..−Vin. The series Cr blocks that DC, so the tank sees the right AC either
    // way; it is NOT re-anchored to Vin+ (which would make it 0..+Vin) because the Vin+ rail here already
    // carries the split caps, so nothing dangles, and flipping it would move this sim's operating point.
    drive: {
      fets: ['Q1', 'Q2'],
      sources: (c) => [
        { line: `v 448 208 448 400 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} 0 ${c.duty}`, posts: [[448, 208], [448, 400]], tag: 'Q1' },
      ],
    },
    scopeSets: {
      // rectifier scopes list ALL variants' parts; the absent ones are skipped (findIndex < 0).
      overview:  [['Q1', 'voltage'], ['D1', 'voltage'], ['DH1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lo1', 'both'], ['D1', 'voltage'], ['DH1', 'voltage'], { magI: [720, 208, 736, 208], magVtag: 'Q1' }, ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q2', 'both'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['D2', 'both'], ['DH1', 'both'], ['DL1', 'both'], ['Rload', 'voltage']],
      output:    [['Lo1', 'current'], ['Q1', 'voltage'], ['D1', 'voltage'], ['DH1', 'voltage'], ['Rload', 'both']],
    },
  }
}

// A transformer whose design carries ≥2 secondary turns-ratios is a center-tapped (dual-secondary) core,
// drawn with a 3-winding 406 Custom Transformer; a single ratio is one secondary (2-winding `T`).
const isCTr = (q) => (q.req.turnsRatios?.length ?? 0) >= 2

// Which side the active-clamp flyback's clamp leg is on, from the netlist: Cc pin 1 on the input rail (high)
// or on the switch node (low).
function acfClampSide(tas) {
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'inverter')
  const net = (st?.circuit?.connections ?? []).find((c) => c.endpoints.some((e) => e.component === 'Cc' && e.pin === '1'))
  if (net?.name === 'dc_pos') return 'high'
  if (net?.name === 'sw') return 'low'
  throw new Error(`active_clamp_flyback: cannot tell the clamp side (Cc pin 1 on net '${net?.name}')`)
}

// x: source 96 · Cin 128 · Qc drive 176 · clamp leg 240 · Csw 272 · Q1 drive 320 · primary / Q1 384 ·
// secondary 464. y: Vin rail 64, switch-node bus 144, GND 320.
function acfFlybackVisual(side) {
  const high = side === 'high'
  const xfmr = {
    pins: { primary_start: [384, 96], primary_end: [384, 128], secondary1_end: [464, 96], secondary1_start: [464, 128] },
    line: (q, c) => {
      const lp = resolveDim(q.req.magnetizingInductance, 'T1 magnetizing inductance')
      const lk = resolveDim(q.req.leakageInductance?.[0], 'T1 leakage inductance')
      return `T 384 96 464 96 4 ${c.Lm} ${1 / c.n} 0 0 ${Math.sqrt(1 - lk / lp)}`   // flags 4: flyback dots
    },
  }
  const clamp = high
    ? {
        Cc: { pins: { 1: [240, 64], 2: [240, 96] }, line: (q, c) => `c 240 64 240 96 0 ${c.C(q)} ${c.n * c.vout}` },
        Qc: { pins: { gate: [176, 112], drain: [240, 96], source: [240, 128] }, line: () => 'f 176 112 240 112 32 1.5 50' },
      }
    : {
        Cc: { pins: { 1: [240, 144], 2: [240, 208] }, line: (q, c) => `c 240 144 240 208 0 ${c.C(q)} ${c.vin + c.n * c.vout}` },
        Qc: { pins: { gate: [176, 224], drain: [240, 240], source: [240, 208] }, line: () => 'f 176 224 240 224 40 1.5 50' },
      }
  const clampWires = high
    ? [[96, 64, 128, 64], [128, 64, 240, 64], [240, 64, 384, 64],                            // Vin rail (Cc top on it)
       [240, 128, 240, 144], [176, 144, 240, 144], [240, 144, 272, 144]]                     // Qc source → bus
    : [[96, 64, 128, 64], [128, 64, 384, 64],                                                 // Vin rail
       [240, 144, 272, 144], [176, 208, 240, 208], [240, 240, 240, 320]]                    // Cc on the bus; Qc drain → GND
  const qcDrive = high
    ? (c) => ({ line: `v 176 144 176 112 0 2 ${c.fVis} 5 5 ${c.phaseShiftOf('Qc')} ${c.dutyOf('Qc')}`, posts: [[176, 144], [176, 112]],
                attach: { '176,112': ['Qc', 'gate'], '176,144': ['Qc', 'source'] } })
    : (c) => ({ line: `v 176 208 176 224 0 2 ${c.fVis} 5 5 ${c.phaseShiftOf('Qc')} ${c.dutyOf('Qc')}`, posts: [[176, 208], [176, 224]],
                attach: { '176,224': ['Qc', 'gate'], '176,208': ['Qc', 'source'] } })
  return {
    place: {
      Cin: { pins: { 1: [128, 64], 2: [128, 320] }, line: (q, c) => `c 128 64 128 320 0 ${c.C(q)} ${c.vin}` },
      ...clamp,
      Csw: { pins: { 1: [272, 144], 2: [272, 320] }, line: (q, c) => `c 272 144 272 320 0 ${c.C(q)} 0` },
      Q1: { pins: { gate: [320, 192], drain: [384, 176], source: [384, 208] }, line: () => 'f 320 192 384 192 32 1.5 50' },
      T1: xfmr,
      D1: { pins: { anode: [512, 96], cathode: [576, 96] }, line: () => 'd 512 96 576 96 2 default' },
      Cout: { pins: { 1: [624, 96], 2: [624, 320] }, line: (q, c) => `c 624 96 624 320 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      ...clampWires,
      [384, 64, 384, 96],                                                                    // Vin → primary start
      [384, 128, 384, 144], [384, 144, 384, 176], [272, 144, 384, 144],                      // primary end = drain = bus
      [384, 208, 384, 320],                                                                  // Q1 source → GND
      [96, 320, 128, 320], [128, 320, 240, 320], [240, 320, 272, 320], [272, 320, 320, 320],
      [320, 320, 384, 320], [384, 320, 464, 320], [464, 320, 624, 320], [624, 320, 704, 320], // GND rail
      [464, 96, 512, 96], [464, 128, 464, 320],                                              // secondary
      [576, 96, 624, 96], [624, 96, 704, 96],                                                // Vout rail
    ],
    synth: (c) => [
      { line: `v 96 320 96 64 0 0 40 ${c.vin} 0 0 0.5`, posts: [[96, 320], [96, 64]], attach: { '96,64': ['Cin', '1'], '96,320': ['Cin', '2'] } },
      { line: 'g 96 320 96 336 0', posts: [[96, 320]] },
      { line: `v 320 320 320 192 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q1')}`, posts: [[320, 320], [320, 192]], attach: { '320,192': ['Q1', 'gate'], '320,320': ['Cin', '2'] } },
      qcDrive(c),
      { line: `r 704 96 704 320 0 ${c.rload}`, tag: 'Rload', posts: [[704, 96], [704, 320]], attach: { '704,96': ['Cout', '1'], '704,320': ['Cout', '2'] } },
      { line: '207 704 96 752 96 0 vout', posts: [[704, 96]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['D1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['D1', 'voltage'], { magI: [384, 128, 384, 144], magVtag: 'Q1' }, ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Qc', 'both'], ['Rload', 'voltage']],
      rectifier: [['Q1', 'voltage'], ['D1', 'both'], ['Rload', 'voltage']],
      output:    [['Q1', 'voltage'], ['Qc', 'voltage'], ['Rload', 'both']],
    },
  }
}

// Hard-switched (symmetric PWM) half / full bridge (ABT #1434/#1435). The FETs are replaced by ideal drives, as for
// every other bridge (ABT#262): with real FETs CircuitJS1 fails to converge at the first low-side turn-off, when
// the primary current jumps onto the high-side body diode (checked live: "Convergence failed!" at 0.9·T). The
// primary voltage is kept exact — +Vb for D·T, 0, −Vb for D·T, 0 — only the zero state is a short across the
// primary instead of an open bridge (the rectifier clamps the winding to zero either way, so Vout is the same):
//   full bridge: two 0..Vin leg sources, leg B shifted by 2π·D (the overlap is the power interval);
//   half bridge: two stacked sources from GND, A = Vin/2 | Vin (Q1 on) and B = 0 | −Vin/2 (Q2 on), so the
//   switch node sits at Vin, Vin/2 or 0.
// The rectifier/output side reuses pshb's geometry (x ≥ 800) for all three secondaries; x0 is where the
// bridge's return rail ends and the secondary's begins.
// x: source 176 · split caps 272 · bleeders 336 · leg A 448 · leg B 560 · damper 744 · T1 800/880.
// y: Vin rail 112, switch node / primary start 272, midpoint / primary end 304, GND 480.
function hardBridgeVisual(full) {
  const x0 = full ? 560 : 448
  const T1 = {
    pins: (q) => isCTr(q)
      ? { primary_start: [800, 240], primary_end: [800, 320],
          secondary1_start: [880, 240], secondary1_end: [880, 272],
          secondary2_start: [880, 288], secondary2_end: [880, 320] }
      : { primary_start: [800, 272], primary_end: [800, 304], secondary1_start: [880, 272], secondary1_end: [880, 304] },
    line: (q, c) => {
      const sec = 1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
      return isCTr(q)
        ? `406 800 240 880 240 0 ${c.L(q)} 0.999 1:${sec},${sec} 3 0 0 0`
        : `T 800 272 880 272 0 ${c.L(q)} ${sec} 0 0 0.999`
    },
  }
  const bridge = full ? {} : {
    CsHi: { pins: { 1: [272, 112], 2: [272, 304] }, line: (q, c) => `c 272 112 272 304 0 ${c.C(q)} ${c.vin / 2}` },
    CsLo: { pins: { 1: [272, 304], 2: [272, 480] }, line: (q, c) => `c 272 304 272 480 0 ${c.C(q)} ${c.vin / 2}` },
    RbHi: { pins: { 1: [336, 112], 2: [336, 304] }, line: (q, c) => `r 336 112 336 304 0 ${c.R(q)}` },
    RbLo: { pins: { 1: [336, 304], 2: [336, 480] }, line: (q, c) => `r 336 304 336 480 0 ${c.R(q)}` },
  }
  const bridgeWires = full
    ? [[176, 112, 448, 112], [448, 112, 560, 112],
       [448, 272, 744, 272], [744, 272, 800, 272],                         // leg A mid → primary start (crosses leg B's source)
       [560, 304, 744, 304], [744, 304, 800, 304],                         // leg B mid → primary end
       [176, 480, 560, 480]]
    : [[176, 112, 272, 112], [272, 112, 336, 112],
       [448, 272, 744, 272], [744, 272, 800, 272],                         // switch node → primary start
       // the midpoint rail crosses the drive column at (448,304) with no vertex there (as pshb's does)
       [272, 304, 336, 304], [336, 304, 744, 304], [744, 304, 800, 304],
       [176, 480, 272, 480], [272, 480, 336, 480], [336, 480, 448, 480]]
  const r = (pts, more) => ({ pts, ...more })
  return {
    place: {
      ...bridge,
      T1,
      Crc_pri: { pins: { 1: [744, 272], 2: [744, 288] }, line: (q, c) => `c 744 272 744 288 0 ${c.C(q)} 0` },
      Rrc_pri: { pins: { 1: [744, 288], 2: [744, 304] }, line: (q, c) => `r 744 288 744 304 0 ${c.R(q)}` },
      Dr1: { pins: (q, c) => c.has('Lo2') ? { anode: [920, 430], cathode: [920, 272] } : { anode: [960, 272], cathode: [960, 176] },
             line: (q, c) => c.has('Lo2') ? 'd 920 430 920 272 2 default' : 'd 960 272 960 176 2 default' },
      Dr2: { pins: (q, c) => c.has('Lo2') ? { anode: [1000, 450], cathode: [1000, 304] } : { anode: [1056, 304], cathode: [1056, 176] },
             line: (q, c) => c.has('Lo2') ? 'd 1000 450 1000 304 2 default' : 'd 1056 304 1056 176 2 default' },
      Dr3: { optional: true, pins: { anode: [960, 480], cathode: [960, 336] }, line: () => 'd 960 480 960 336 2 default' },
      Dr4: { optional: true, pins: { anode: [1056, 480], cathode: [1056, 336] }, line: () => 'd 1056 480 1056 336 2 default' },
      Lo2: { optional: true, pins: { primary_start: [1120, 320], primary_end: [1184, 320] }, line: (q, c) => `l 1120 320 1184 320 0 ${c.L(q)} 0` },
      Rlb: { optional: true, pins: { 1: [1184, 224], 2: [1184, 144] }, line: (q, c) => `r 1184 224 1184 144 0 ${c.R(q)}` },
      Lout: { pins: { primary_start: [1120, 176], primary_end: [1248, 176] }, line: (q, c) => `l 1120 176 1248 176 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [1248, 176], 2: [1248, 480] }, line: (q, c) => `c 1248 176 1248 480 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      ...bridgeWires,
      [1248, 176, 1312, 176],
      r([960, 176, 1056, 176], { not: ['Lo2'] }), r([1056, 176, 1120, 176], { not: ['Lo2'] }),
      // full-bridge rectifier
      r([880, 272, 960, 272], { needs: ['Dr3'] }), r([960, 272, 960, 336], { needs: ['Dr3'] }),
      r([880, 304, 1056, 304], { needs: ['Dr3'] }), r([1056, 304, 1056, 336], { needs: ['Dr3'] }),
      r([x0, 480, 960, 480], { needs: ['Dr3'] }), r([960, 480, 1056, 480], { needs: ['Dr3'] }),
      r([1056, 480, 1248, 480], { needs: ['Dr3'] }), r([1248, 480, 1312, 480], { needs: ['Dr3'] }),
      // centre-tapped rectifier: the 406 primary spans 240..320, joined onto the 272/304 lanes
      r([800, 240, 800, 272], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }), r([800, 320, 800, 304], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([880, 240, 928, 240], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }), r([928, 240, 928, 272], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([928, 272, 960, 272], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([880, 320, 1056, 320], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }), r([1056, 320, 1056, 304], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([880, 272, 880, 288], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([880, 288, 820, 288], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }), r([820, 288, 820, 480], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([x0, 480, 820, 480], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }), r([820, 480, 1248, 480], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      r([1248, 480, 1312, 480], { needs: ['Dr1'], not: ['Dr3', 'Lo2'] }),
      // current doubler
      r([880, 272, 920, 272], { needs: ['Lo2'] }), r([920, 272, 1120, 272], { needs: ['Lo2'] }), r([1120, 272, 1120, 176], { needs: ['Lo2'] }),
      r([880, 304, 1000, 304], { needs: ['Lo2'] }), r([1000, 304, 1120, 304], { needs: ['Lo2'] }), r([1120, 304, 1120, 320], { needs: ['Lo2'] }),
      r([1184, 320, 1184, 224], { needs: ['Lo2'] }), r([1184, 144, 1248, 144], { needs: ['Lo2'] }), r([1248, 144, 1248, 176], { needs: ['Lo2'] }),
      r([920, 430, 920, 480], { needs: ['Lo2'] }), r([1000, 450, 1000, 480], { needs: ['Lo2'] }),
      r([x0, 480, 920, 480], { needs: ['Lo2'] }), r([920, 480, 1000, 480], { needs: ['Lo2'] }),
      r([1000, 480, 1248, 480], { needs: ['Lo2'] }), r([1248, 480, 1312, 480], { needs: ['Lo2'] }),
    ],
    synth: (c) => {
      return [
        { line: `v 176 480 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 480], [176, 112]],
          attach: full ? { '176,480': ['Cout', '2'] } : { '176,112': ['CsHi', '1'], '176,480': ['CsLo', '2'] } },
        { line: 'g 176 480 176 496 0', posts: [[176, 480]] },
        { line: `r 1312 176 1312 480 0 ${c.rload}`, tag: 'Rload', posts: [[1312, 176], [1312, 480]], attach: { '1312,176': ['Cout', '1'], '1312,480': ['Cout', '2'] } },
        { line: '207 1248 176 1296 176 0 vout', posts: [[1248, 176]] },
      ]
    },
    drive: {
      fets: full ? ['Q1', 'Q2', 'Q3', 'Q4'] : ['Q1', 'Q2'],
      sources: (c) => {
        if (full) {
          const theta = 2 * Math.PI * c.dutyOf('Q1')
          return [
            { line: legSrc(c, 448, 272, 112, 0.5), posts: [[448, 272], [448, 112]], tag: 'Q1' },
            { line: legSrc(c, 560, 304, 112, 0.5, theta), posts: [[560, 304], [560, 112]], tag: 'Q3' },
          ]
        }
        const d2 = c.dutyOf('Q2'), wrap = (a) => ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)
        return [
          { line: `v 448 480 448 384 0 2 ${c.fVis} ${c.vin / 4} ${(3 * c.vin) / 4} ${c.phaseShiftOf('Q1')} ${c.dutyOf('Q1')}`,
            posts: [[448, 480], [448, 384]], tag: 'Q1' },
          // 0 while Q2 is off (its off-window starts D·T after its turn-on), −Vin/2 while it is on
          { line: `v 448 384 448 272 0 2 ${c.fVis} ${c.vin / 4} ${-c.vin / 4} ${wrap(c.phaseShiftOf('Q2') - 2 * Math.PI * d2)} ${1 - d2}`,
            posts: [[448, 384], [448, 272]], tag: 'Q2' },
        ]
      },
    },
    scopeSets: {
      overview:  [['Q2', 'voltage'], ['Dr1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lout', 'both'], { magI: [744, 272, 800, 272], magVtag: 'Q2' }, ['Rload', 'voltage']],
      switch:    full ? [['Q1', 'both'], ['Q3', 'both'], ['Rload', 'voltage']] : [['Q1', 'both'], ['Q2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dr1', 'both'], ['Dr2', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  }
}

// LCC (ABT #1438): ideal 50 % leg drive(s) as for the LLC (ABT#262), the tank Lr → Cs, Cp across the primary (x 720)
// or the secondary (x 928), a 4-diode bridge and the capacitive tail. Which side Cp is on is read off the netlist.
// x: source 176 · split caps 272 · bleeders 336 · leg B 400 (full) · leg A 448 · Lr 512 · Cs 576 · T1 800/880.
// Flying-capacitor multilevel buck / boost (config.levels, ABT #1439). P = N−1 complementary pairs stack between the
// top rail (Vin for a buck, Vout for a boost) and ground with the switch node in the middle; Cf k joins the k-th
// inner nodes, nested to the left. A stacked pair has floating sources that CircuitJS1's `f` MOSFET cannot hold
// (ABT#262), so each switch is an ANALOG switch (dump 159) — ground-referenced control, exactly ngspice's SW —
// the body diodes are not in the drawn CIAS (cias.js folds them into their FET), but the deck drives each pair
// with a dead time, and an analog switch has no body diode: with both switches of a pair open the inductor
// current had nowhere to go but 10 GΩ, and Vout wandered tens of percent off. So each switch gets its TAS body
// diode (DH k / DL k, source → drain) drawn beside it, exactly the path ngspice's deck carries through the dead time.
// Every flying capacitor starts at k·Vtop/P, the output at Vout, the inductor at its
// mean current: the deck's own start, so the picture opens balanced (a boost has no natural balancing).
// x: left source/output column · Cf k at 384 − 64k · body diodes 416 · switches 448 (control +16, drive to +80) ·
// right: L1 576–640, then Cout/Rload (buck) or Vin (boost). Rows 64 apart: top 112, sw 112 + 64P, gnd 112 + 128P.
function fcmlPairs(tas) {
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'switchingCell')
  return (st?.circuit?.components ?? []).filter((c) => /^QH\d+$/.test(c.name)).length
}
function fcmlVisual(tas, boost) {
  const P = fcmlPairs(tas)
  if (P < 2) throw new Error(`fcml visual: expected at least two switch pairs, found ${P}`)
  const x0 = 448, xD = 416, xd = 384, xc = (k) => xd - 64 * k, xL = xd - 64 * P, Y0 = 112
  const yh = (k) => Y0 + (P - k) * 64            // hnode(k): k = P is the top rail, k = 0 the switch node
  const yl = (k) => Y0 + (P + k) * 64            // lnode(k): k = 0 the switch node, k = P ground
  const ysw = yh(0), yg = yl(P)
  const place = {}, wires = []
  const sw = (y1, y2) => ({ pins: { source: [x0, y1], drain: [x0, y2], gate: [x0 + 16, (y1 + y2) / 2] },
    line: () => `159 ${x0} ${y1} ${x0} ${y2} 0 0.01 1e10` })   // drawn upward: the control post lands at +16
  for (let k = 1; k <= P; k++) {
    place[`QH${k}`] = sw(yh(k - 1), yh(k))
    place[`QL${k}`] = sw(yl(k), yl(k - 1))
  }
  for (let k = 1; k < P; k++) {
    place[`Cf${k}`] = { pins: { 1: [xc(k), yh(k)], 2: [xc(k), yl(k)] },
      line: (q, c) => `c ${xc(k)} ${yh(k)} ${xc(k)} ${yl(k)} 0 ${c.C(q)} ${(k * (boost ? c.vout : c.vin)) / P}` }
    wires.push([xD, yh(k), xc(k), yh(k)], [xD, yl(k), xc(k), yl(k)])
  }
  // every node row reaches the body-diode column first (CircuitJS joins wires only at their ends)
  for (let k = 0; k <= P; k++) wires.push([x0, yh(k), xD, yh(k)], ...(k > 0 ? [[x0, yl(k), xD, yl(k)]] : []))
  wires.push([xD, Y0, xL, Y0], [xD, yg, xL, yg])                 // top rail and ground to the left column
  wires.push([x0, ysw, 576, ysw], [x0, yg, 704, yg])             // switch node and ground to the right
  const iL = (c) => (boost ? c.vout * c.vout / c.rload / c.vin : c.vout / c.rload)
  if (boost) {
    place.L1 = { pins: { primary_start: [640, ysw], primary_end: [576, ysw] }, line: (q, c) => `l 640 ${ysw} 576 ${ysw} 0 ${c.L(q)} ${iL(c)}` }
    place.Cout = { pins: { 1: [xL, Y0], 2: [xL, yg] }, line: (q, c) => `c ${xL} ${Y0} ${xL} ${yg} 0 ${c.C(q)} ${c.vout}` }
    wires.push([640, ysw, 704, ysw], [xL, Y0, xL - 64, Y0], [xL, yg, xL - 64, yg])
  } else {
    place.L1 = { pins: { primary_start: [576, ysw], primary_end: [640, ysw] }, line: (q, c) => `l 576 ${ysw} 640 ${ysw} 0 ${c.L(q)} ${iL(c)}` }
    place.Cout = { pins: { 1: [704, ysw], 2: [704, yg] }, line: (q, c) => `c 704 ${ysw} 704 ${yg} 0 ${c.C(q)} ${c.vout}` }
    wires.push([640, ysw, 704, ysw], [704, ysw, 768, ysw], [704, yg, 768, yg])
  }
  const top = `QH${P}`, bot = `QL${P}`
  return {
    place,
    wires,
    synth: (c) => {
      const out = []
      if (boost) {
        out.push({ line: `v 704 ${yg} 704 ${ysw} 0 0 40 ${c.vin} 0 0 0.5`, posts: [[704, yg], [704, ysw]], attach: { [`704,${ysw}`]: ['L1', 'primary_start'], [`704,${yg}`]: [bot, 'source'] } })
        out.push({ line: `g 704 ${yg} 704 ${yg + 16} 0`, posts: [[704, yg]] })
        out.push({ line: `r ${xL - 64} ${Y0} ${xL - 64} ${yg} 0 ${c.rload}`, tag: 'Rload', posts: [[xL - 64, Y0], [xL - 64, yg]], attach: { [`${xL - 64},${Y0}`]: ['Cout', '1'], [`${xL - 64},${yg}`]: ['Cout', '2'] } })
        out.push({ line: `207 ${xL - 64} ${Y0} ${xL - 112} ${Y0} 0 vout`, posts: [[xL - 64, Y0]] })
      } else {
        out.push({ line: `v ${xL} ${yg} ${xL} ${Y0} 0 0 40 ${c.vin} 0 0 0.5`, posts: [[xL, yg], [xL, Y0]], attach: { [`${xL},${Y0}`]: [top, 'drain'], [`${xL},${yg}`]: [bot, 'source'] } })
        out.push({ line: `g ${xL} ${yg} ${xL} ${yg + 16} 0`, posts: [[xL, yg]] })
        out.push({ line: `r 768 ${ysw} 768 ${yg} 0 ${c.rload}`, tag: 'Rload', posts: [[768, ysw], [768, yg]], attach: { [`768,${ysw}`]: ['Cout', '1'], [`768,${yg}`]: ['Cout', '2'] } })
        out.push({ line: `207 768 ${ysw} 816 ${ysw} 0 vout`, posts: [[768, ysw]] })
      }
      // one ground-referenced square drive per switch, off its own stimulus (duty, phase), and its body diode
      for (let k = 1; k <= P; k++) for (const [ref, y1, y2] of [[`QH${k}`, yh(k - 1), yh(k)], [`QL${k}`, yl(k), yl(k - 1)]]) {
        const ym = (y1 + y2) / 2
        out.push({ line: `d ${xD} ${y1} ${xD} ${y2} 2 default`, posts: [[xD, y1], [xD, y2]],
          attach: { [`${xD},${y1}`]: [ref, 'source'], [`${xD},${y2}`]: [ref, 'drain'] } })
        out.push({ line: `v ${x0 + 80} ${ym} ${x0 + 16} ${ym} 0 2 ${c.fVis} 5 5 ${c.phaseShiftOf(ref)} ${c.dutyOf(ref)}`,
          posts: [[x0 + 80, ym], [x0 + 16, ym]], attach: { [`${x0 + 16},${ym}`]: [ref, 'gate'] } })
        out.push({ line: `g ${x0 + 80} ${ym} ${x0 + 80} ${ym + 16} 0`, posts: [[x0 + 80, ym]] })
      }
      return out
    },
    scopeSets: {
      overview:  [['L1', 'current'], ...(P > 1 ? [['Cf1', 'voltage']] : []), ['Rload', 'voltage']],
      magnetic:  [['L1', 'both'], ['Rload', 'voltage']],
      switch:    [['QH1', 'both'], ['QL1', 'both'], ['Rload', 'voltage']],
      rectifier: [[boost ? 'QH1' : 'QL1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      output:    [['L1', 'current'], ['Rload', 'both']],
    },
  }
}

function lccParallelSide(tas) {
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'lccCell')
  const net = (st?.circuit?.connections ?? []).find((c) => c.endpoints.some((e) => e.component === 'Cp' && e.pin === '1'))
  if (net?.name === 'sec_a') return 'secondary'
  if (net?.name === 'pri_top') return 'primary'
  throw new Error(`lcc: cannot tell the parallel capacitor's side (Cp pin 1 on net '${net?.name}')`)
}
function lccVisual(tas) {
  const cpSec = lccParallelSide(tas) === 'secondary'
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'lccCell')
  const full = (st?.circuit?.components ?? []).some((c) => c.name === 'Q3')
  return {
    place: {
      ...(full ? {} : {
        CsHi: { pins: { 1: [272, 112], 2: [272, 304] }, line: (q, c) => `c 272 112 272 304 0 ${c.C(q)} ${c.vin / 2}` },
        CsLo: { pins: { 1: [272, 304], 2: [272, 480] }, line: (q, c) => `c 272 304 272 480 0 ${c.C(q)} ${c.vin / 2}` },
        RbHi: { pins: { 1: [336, 112], 2: [336, 304] }, line: (q, c) => `r 336 112 336 304 0 ${c.R(q)}` },
        RbLo: { pins: { 1: [336, 304], 2: [336, 480] }, line: (q, c) => `r 336 304 336 480 0 ${c.R(q)}` },
      }),
      Lr: { pins: { primary_start: [512, 272], primary_end: [576, 272] }, line: (q, c) => `l 512 272 576 272 0 ${c.L(q)} 0` },
      Cs: { pins: { 1: [576, 272], 2: [640, 272] }, line: (q, c) => `c 576 272 640 272 0 ${c.C(q)} 0` },
      T1: {
        pins: { primary_start: [800, 272], primary_end: [800, 304], secondary1_start: [880, 272], secondary1_end: [880, 304] },
        line: (q, c) => `T 800 272 880 272 0 ${c.L(q)} ${1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)} 0 0 0.999`,
      },
      Cp: cpSec
        ? { pins: { 1: [928, 272], 2: [928, 304] }, line: (q, c) => `c 928 272 928 304 0 ${c.C(q)} 0` }
        : { pins: { 1: [720, 272], 2: [720, 304] }, line: (q, c) => `c 720 272 720 304 0 ${c.C(q)} 0` },
      Dr1: { pins: { anode: [960, 272], cathode: [960, 176] }, line: () => 'd 960 272 960 176 2 default' },
      Dr2: { pins: { anode: [1056, 304], cathode: [1056, 176] }, line: () => 'd 1056 304 1056 176 2 default' },
      Dr3: { pins: { anode: [960, 480], cathode: [960, 336] }, line: () => 'd 960 480 960 336 2 default' },
      Dr4: { pins: { anode: [1056, 480], cathode: [1056, 336] }, line: () => 'd 1056 480 1056 336 2 default' },
      Cout: { pins: { 1: [1248, 176], 2: [1248, 480] }, line: (q, c) => `c 1248 176 1248 480 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      ...(full
        ? [[176, 112, 400, 112], [400, 112, 448, 112],
           [400, 304, 720, 304]]                                            // leg B mid → primary return
        : [[176, 112, 272, 112], [272, 112, 336, 112], [336, 112, 448, 112],
           [272, 304, 336, 304], [336, 304, 720, 304],                      // bus midpoint → primary return
           [176, 480, 272, 480], [272, 480, 336, 480]]),
      ...(full ? [[176, 480, 448, 480]] : [[336, 480, 448, 480]]),
      [448, 272, 512, 272],                                                 // leg A / switch node → Lr
      [640, 272, 720, 272], [720, 272, 800, 272], [720, 304, 800, 304],
      ...(cpSec ? [[880, 272, 928, 272], [928, 272, 960, 272], [880, 304, 928, 304], [928, 304, 1056, 304]]
                : [[880, 272, 960, 272], [880, 304, 1056, 304]]),
      [960, 272, 960, 336], [1056, 304, 1056, 336],
      [960, 176, 1056, 176], [1056, 176, 1248, 176], [1248, 176, 1312, 176],
      [448, 480, 960, 480], [960, 480, 1056, 480], [1056, 480, 1248, 480], [1248, 480, 1312, 480],
    ],
    synth: (c) => [
      { line: `v 176 480 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 480], [176, 112]],
        attach: full ? { '176,480': ['Cout', '2'] } : { '176,112': ['CsHi', '1'], '176,480': ['CsLo', '2'] } },
      { line: 'g 176 480 176 496 0', posts: [[176, 480]] },
      { line: `r 1312 176 1312 480 0 ${c.rload}`, tag: 'Rload', posts: [[1312, 176], [1312, 480]], attach: { '1312,176': ['Cout', '1'], '1312,480': ['Cout', '2'] } },
      { line: '207 1248 176 1296 176 0 vout', posts: [[1248, 176]] },
    ],
    drive: {
      fets: full ? ['Q1', 'Q2', 'Q3', 'Q4'] : ['Q1', 'Q2'],
      sources: (c) => [
        { line: legSrc(c, 448, 272, 112, 0.5), posts: [[448, 272], [448, 112]], tag: 'Q1' },
        ...(full ? [{ line: legSrc(c, 400, 304, 112, 0.5, Math.PI), posts: [[400, 304], [400, 112]], tag: 'Q3' }] : []),
      ],
    },
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Cp', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lr', 'both'], ['Cs', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Lr', 'current'], ['Rload', 'voltage']],
      rectifier: [['Dr1', 'both'], ['Dr3', 'both'], ['Rload', 'voltage']],
      output:    [['Cp', 'voltage'], ['Rload', 'both']],
    },
  }
}

const LAYOUTS = {
  flyback: {
    place: {
      Cin: { pins: { 1: [240, 128], 2: [240, 320] }, line: (q, c) => `c 240 128 240 320 0 ${c.C(q)} ${c.vin}` },
      // Diode clamp: the leakage's energy goes through Dclmp into Cclmp, and Rclmp burns it.
      Cclmp: { pins: { 2: [272, 128], 1: [272, 176] }, line: (q, c) => `c 272 128 272 176 0 ${c.C(q)} ${-c.n * c.vout}` },
      Rclmp: { pins: { 2: [296, 128], 1: [296, 176] }, line: (q, c) => `r 296 128 296 176 0 ${c.R(q)}` },
      Dclmp: { pins: { anode: [296, 224], cathode: [296, 176] }, line: () => 'd 296 224 296 176 2 default' },
      T1: {
        pins: { primary_start: [320, 128], primary_end: [320, 160], secondary1_end: [400, 128], secondary1_start: [400, 160] },
        line: (q, c) => `T 320 128 400 128 4 ${c.Lm} ${1 / c.n} 0 0 0.999`, // flags 4: secondary dot at bottom = secondary1_start, per the CIAS dot convention
      },
      Q1: { pins: { gate: [256, 240], drain: [320, 224], source: [320, 256] }, line: () => 'f 256 240 320 240 32 1.5 50' },
      D1: { pins: { anode: [448, 128], cathode: [512, 128] }, line: () => 'd 448 128 512 128 2 default' },
      Cout: { pins: { 1: [560, 128], 2: [560, 320] }, line: (q, c) => `c 560 128 560 320 0 ${c.C(q)} ${c.vout}` },
      // QRM only: the real drain-source resonant cap (valley ringing) — optional in the brick.
      Cres: { optional: true, pins: { 1: [352, 224], 2: [352, 320] }, line: (q, c) => `c 352 224 352 320 0 ${c.C(q)} 0`, wires: [[320, 224, 352, 224]] },
    },
    wires: [
      [160, 128, 240, 128], [240, 128, 272, 128], [272, 128, 296, 128], [296, 128, 320, 128], // VIN rail
      [272, 176, 296, 176], // clamp node
      [296, 224, 320, 224], // clamp diode -> drain
      [320, 160, 320, 224], // primary_end -> drain
      [320, 256, 320, 320], // source -> ground rail
      [400, 128, 448, 128], // secondary1_end -> diode anode
      [400, 160, 400, 320], // secondary1_start (dot) -> ground rail
      [512, 128, 560, 128], [560, 128, 640, 128], // VOUT rail
      [160, 320, 240, 320], [240, 320, 256, 320], [256, 320, 320, 320], // ground rail
      [320, 320, 352, 320], [352, 320, 400, 320], [400, 320, 560, 320], [560, 320, 640, 320],
    ],
    // Synthesized elements — dual of what the TAS assembler synthesizes around the CIAS bricks:
    // the input source, the load (Rload = Vout²/Pout, Flyback.cpp), the gate drive from
    // tas.simulation.stimulus, plus ground + a labeled vout node (JS-API readable).
    synth: (c) => [
      { line: `v 160 320 160 128 0 0 40 ${c.vin} 0 0 0.5`, posts: [[160, 320], [160, 128]], attach: { '160,128': ['Cin', '1'], '160,320': ['Cin', '2'] } },
      { line: 'g 160 320 160 336 0', posts: [[160, 320]] },
      { line: `v 256 320 256 240 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[256, 320], [256, 240]], attach: { '256,240': ['Q1', 'gate'], '256,320': ['Cin', '2'] } },
      { line: `r 640 128 640 320 0 ${c.rload}`, tag: 'Rload', posts: [[640, 128], [640, 320]], attach: { '640,128': ['Cout', '1'], '640,320': ['Cout', '2'] } },
      { line: '207 640 128 688 128 0 vout', posts: [[640, 128]] },
    ],
    // Named scope sets the UI can switch between. 'magnetic' puts the transformer's CURRENT + VOLTAGE
    // in the middle panel: CircuitJS1's transformer element reports no device current, so the primary
    // current is read from the wire in series with the primary (magI), overlaid with the drain voltage.
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['D1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['D1', 'voltage'], { magI: [320, 160, 320, 224], magVtag: 'Q1' }, ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['D1', 'voltage'], ['Rload', 'voltage']],
      rectifier: [['Q1', 'voltage'], ['D1', 'both'], ['Rload', 'voltage']],
      output:    [['Q1', 'voltage'], ['D1', 'voltage'], ['Rload', 'both']],
    },
  },

  // Two-switch flyback (ABT #1436): the flyback's transformer + rectifier, driven by Q1 (high side, floating
  // gate drive referenced to the primary start) and Q2 (low side), with the clamp diodes Dc1 (GND → primary
  // start) and Dc2 (primary end → Vin). Every tap point is a wire END: CircuitJS1 only joins at posts.
  two_switch_flyback: {
    place: {
      Cin: { pins: { 1: [160, 64], 2: [160, 320] }, line: (q, c) => `c 160 64 160 320 0 ${c.C(q)} ${c.vin}` },
      Dc2: { pins: { anode: [208, 208], cathode: [208, 64] }, line: () => 'd 208 208 208 64 2 default' },
      Dc1: { pins: { anode: [288, 320], cathode: [288, 256] }, line: () => 'd 288 320 288 256 2 default' },
      Q1: { pins: { gate: [256, 112], drain: [320, 96], source: [320, 128] }, line: () => 'f 256 112 320 112 32 1.5 50' },
      T1: {
        pins: { primary_start: [320, 160], primary_end: [320, 192], secondary1_end: [400, 160], secondary1_start: [400, 192] },
        line: (q, c) => `T 320 160 400 160 4 ${c.Lm} ${1 / c.n} 0 0 0.999`, // flags 4: secondary dot at the bottom, as flyback
      },
      Q2: { pins: { gate: [256, 240], drain: [320, 224], source: [320, 256] }, line: () => 'f 256 240 320 240 32 1.5 50' },
      // RC damper across the primary (hi → sw). Its cap averages the primary voltage, zero by volt-second balance.
      Cclmp: { pins: { 1: [304, 144], 2: [304, 176] }, line: (q, c) => `c 304 144 304 176 0 ${c.C(q)} 0` },
      Rclmp: { pins: { 1: [304, 176], 2: [304, 208] }, line: (q, c) => `r 304 176 304 208 0 ${c.R(q)}` },
      D1: { pins: { anode: [448, 160], cathode: [512, 160] }, line: () => 'd 448 160 512 160 2 default' },
      Cout: { pins: { 1: [560, 160], 2: [560, 320] }, line: (q, c) => `c 560 160 560 320 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 64, 160, 64], [160, 64, 208, 64], [208, 64, 320, 64], [320, 64, 320, 96],      // Vin rail -> Q1 drain
      [320, 128, 320, 144], [320, 144, 320, 160],                                            // Q1 source -> primary start
      [288, 256, 288, 144], [288, 144, 304, 144], [304, 144, 320, 144], [256, 144, 288, 144], // Dc1 + damper + Q1 gate ref
      [320, 192, 320, 208], [320, 208, 320, 224], [208, 208, 304, 208], [304, 208, 320, 208], // primary end -> Q2, Dc2, damper
      [320, 256, 320, 320],                                                                  // Q2 source -> ground
      [128, 320, 160, 320], [160, 320, 256, 320], [256, 320, 288, 320], [288, 320, 320, 320],
      [320, 320, 400, 320], [400, 320, 560, 320], [560, 320, 640, 320],                      // ground rail
      [400, 160, 448, 160], [400, 192, 400, 320],                                            // secondary
      [512, 160, 560, 160], [560, 160, 640, 160],                                            // Vout rail
    ],
    synth: (c) => [
      { line: `v 128 320 128 64 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 320], [128, 64]], attach: { '128,64': ['Cin', '1'], '128,320': ['Cin', '2'] } },
      { line: 'g 128 320 128 336 0', posts: [[128, 320]] },
      { line: `v 256 144 256 112 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q1')}`, posts: [[256, 144], [256, 112]], attach: { '256,112': ['Q1', 'gate'], '256,144': ['Q1', 'source'] } },
      { line: `v 256 320 256 240 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q2')}`, posts: [[256, 320], [256, 240]], attach: { '256,240': ['Q2', 'gate'], '256,320': ['Cin', '2'] } },
      { line: `r 640 160 640 320 0 ${c.rload}`, tag: 'Rload', posts: [[640, 160], [640, 320]], attach: { '640,160': ['Cout', '1'], '640,320': ['Cout', '2'] } },
      { line: '207 640 160 688 160 0 vout', posts: [[640, 160]] },
    ],
    scopeSets: {
      overview:  [['Q2', 'voltage'], ['D1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['D1', 'voltage'], { magI: [320, 192, 320, 208], magVtag: 'Q2' }, ['Rload', 'voltage']],
      switch:    [['Q2', 'both'], ['Dc2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Q2', 'voltage'], ['D1', 'both'], ['Rload', 'voltage']],
      output:    [['Q2', 'voltage'], ['D1', 'voltage'], ['Rload', 'both']],
    },
  },

  // Active-clamp flyback: Q1 low side, the clamp leg (Qc + Cc) high-side (Cc from Vin, Qc to the drain) or
  // low-side (Cc from the drain, Qc to GND — drawn flipped, flags 40, so its body diode points the CIAS way).
  // The designed leakage rides on the transformer's coupling, k = sqrt(1 − Lk/Lp); Csw is the drain node.
  // Qc's floating gate drive is referenced to its own source and carries the stimulus phase, so the clamp
  // runs complementary (or as the NC pulse) exactly as the deck does.
  active_clamp_flyback: (tas) => acfFlybackVisual(acfClampSide(tas)),
  half_bridge: hardBridgeVisual(false),
  full_bridge: hardBridgeVisual(true),
  lcc: (tas) => lccVisual(tas),

  // Non-isolated buck: high-side switch (Vin→sw), freewheel diode, LC filter. The high-side gate drive
  // is a FLOATING gate-source PWM (its reference wires to the switching node) so Vgs toggles regardless
  // of the source swinging to Vin — the standard toy-sim idiom for a high-side FET.
  buck: {
    place: {
      Q1:   { pins: { drain: [272, 192], source: [272, 224], gate: [208, 208] }, line: () => 'f 208 208 272 208 32 1.5 50' },
      // Freewheel path — a diode (default) OR a low-side synchronous-rectifier FET (Q2), never both.
      D1:   { optional: true, pins: { anode: [336, 336], cathode: [336, 224] }, line: () => 'd 336 336 336 224 2 default' },
      Q2:   { optional: true, pins: { drain: [336, 268], source: [336, 300], gate: [400, 284] }, line: () => 'f 400 284 336 284 32 1.5 50' },
      L1:   { pins: { primary_start: [400, 224], primary_end: [512, 224] }, line: (q, c) => `l 400 224 512 224 0 ${c.Lm} 0` },
      Cout: { pins: { 1: [576, 224], 2: [576, 336] }, line: (q, c) => `c 576 224 576 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 144, 272, 144], [272, 144, 272, 192],          // Vin rail -> Q1 drain
      [272, 224, 336, 224], [336, 224, 400, 224],           // sw rail: Q1 source -> (D1|Q2) -> L1 start
      [512, 224, 576, 224], [576, 224, 656, 224],           // Vout rail: L1 end -> Cout -> load
      [128, 336, 336, 336], [336, 336, 576, 336], [576, 336, 656, 336], // gnd rail
      [272, 224, 272, 288], [272, 288, 208, 288],           // sw -> Q1 gate-drive reference (floating Vgs)
      { pts: [336, 224, 336, 268], needs: ['Q2'] },         // SR: sw -> Q2 drain
      { pts: [336, 300, 336, 336], needs: ['Q2'] },         // SR: Q2 source -> gnd
    ],
    synth: (c) => [
      { line: `v 128 336 128 144 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 144]], attach: { '128,144': ['Q1', 'drain'], '128,336': ['Cout', '2'] } },
      { line: 'g 128 336 128 352 0', posts: [[128, 336]] },
      { line: `v 208 288 208 208 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[208, 288], [208, 208]], attach: { '208,208': ['Q1', 'gate'], '208,288': ['Q1', 'source'] } },
      // SR gate: complementary drive, ground-referenced (Q2 is low-side). needs Q2.
      { needs: ['Q2'], line: `v 400 352 400 284 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[400, 352], [400, 284]], attach: { '400,284': ['Q2', 'gate'], '400,352': ['Q2', 'source'] } },
      { needs: ['Q2'], line: 'w 400 352 336 352 0', posts: [[400, 352], [336, 352]], wire: true },
      { needs: ['Q2'], line: 'w 336 352 336 336 0', posts: [[336, 352], [336, 336]], wire: true },
      { line: `r 656 224 656 336 0 ${c.rload}`, tag: 'Rload', posts: [[656, 224], [656, 336]], attach: { '656,224': ['Cout', '1'], '656,336': ['Cout', '2'] } },
      { line: '207 656 224 704 224 0 vout', posts: [[656, 224]] },
    ],
    scopeSets: {
      overview:  [['L1', 'current'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      // L1 is a real inductor, so its own current + voltage both plot directly ('both').
      magnetic:  [['L1', 'both'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['Q2', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      output:    [['L1', 'current'], ['Rload', 'both']],
    },
    oneOf: [['D1', 'Q2']],   // freewheel: diode XOR synchronous FET
  },

  // Non-isolated boost: input inductor, LOW-side switch (sw→gnd), output diode to Vout. Low-side switch
  // ⇒ a plain ground-referenced gate drive (like flyback).
  boost: {
    place: {
      L1:   { pins: { primary_start: [192, 224], primary_end: [320, 224] }, line: (q, c) => `l 192 224 320 224 0 ${c.Lm} 0` },
      Q1:   { pins: { drain: [320, 272], source: [320, 304], gate: [256, 288] }, line: () => 'f 256 288 320 288 32 1.5 50' },
      // Rectifier: a diode (default) OR a high-side synchronous FET (Q2, source=sw, drain=Vout).
      D1:   { optional: true, pins: { anode: [320, 224], cathode: [448, 224] }, line: () => 'd 320 224 448 224 2 default' },
      Q2:   { optional: true, pins: { drain: [384, 144], source: [384, 176], gate: [320, 160] }, line: () => 'f 320 160 384 160 32 1.5 50' },
      Cout: { pins: { 1: [512, 224], 2: [512, 336] }, line: (q, c) => `c 512 224 512 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 224, 192, 224],                                 // Vin rail -> L1 start
      [320, 224, 320, 272],                                 // sw node (L1 end / rectifier) -> Q1 drain
      [320, 304, 320, 336],                                 // Q1 source -> gnd rail
      [448, 224, 512, 224], [512, 224, 592, 224],           // Vout rail: rectifier -> Cout -> load
      [128, 336, 256, 336], [256, 336, 320, 336], [320, 336, 512, 336], [512, 336, 592, 336], // gnd rail (split at 256 for the gate-drive tie)
      { pts: [384, 176, 384, 208], needs: ['Q2'] },         // SR source stub (split at 208 for the drive ref)
      { pts: [384, 208, 384, 224], needs: ['Q2'] },
      { pts: [384, 224, 320, 224], needs: ['Q2'] },         // SR source -> sw
      { pts: [384, 144, 448, 144], needs: ['Q2'] }, { pts: [448, 144, 448, 224], needs: ['Q2'] }, // SR drain -> Vout rail
    ],
    synth: (c) => [
      { line: `v 128 336 128 224 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 224]], attach: { '128,224': ['L1', 'primary_start'], '128,336': ['Cout', '2'] } },
      { line: 'g 128 336 128 352 0', posts: [[128, 336]] },
      { line: `v 256 336 256 288 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[256, 336], [256, 288]], attach: { '256,288': ['Q1', 'gate'], '256,336': ['Q1', 'source'] } },
      // SR gate: complementary + FLOATING (Q2 high-side), reference wired to its source (sw). needs Q2.
      { needs: ['Q2'], line: `v 320 208 320 160 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[320, 208], [320, 160]], attach: { '320,160': ['Q2', 'gate'], '320,208': ['Q2', 'source'] } },
      { needs: ['Q2'], line: 'w 320 208 384 208 0', posts: [[320, 208], [384, 208]], wire: true },
      { line: `r 592 224 592 336 0 ${c.rload}`, tag: 'Rload', posts: [[592, 224], [592, 336]], attach: { '592,224': ['Cout', '1'], '592,336': ['Cout', '2'] } },
      { line: '207 592 224 640 224 0 vout', posts: [[592, 224]] },
    ],
    scopeSets: {
      overview:  [['L1', 'current'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      // L1 is a real inductor, so its own current + voltage both plot directly ('both').
      magnetic:  [['L1', 'both'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['Q2', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      output:    [['L1', 'current'], ['Rload', 'both']],
    },
    oneOf: [['D1', 'Q2']],   // rectifier: diode XOR synchronous FET
  },

  // Inverting buck-boost (ABT #1433): Q1 high side (floating Vgs off the switch node, as buck), L1 from
  // the switch node DOWN to the ground rail, and the rectifier from the switch node DOWN to the NEGATIVE
  // output rail at the bottom. CircuitJS1's FET is vertical with the drain on top, which is exactly the
  // SR orientation needed (drain = sw, source = −Vout). The ground return runs round the far right and
  // underneath, so the −Vout rail and the ground rail never cross the rectifier column.
  inverting_buck_boost: {
    place: {
      Q1:   { pins: { drain: [272, 192], source: [272, 224], gate: [208, 208] }, line: () => 'f 208 208 272 208 32 1.5 50' },
      D1:   { optional: true, pins: { anode: [336, 416], cathode: [336, 224] }, line: () => 'd 336 416 336 224 2 default' },
      Q2:   { optional: true, pins: { gate: [272, 384], drain: [336, 368], source: [336, 400] }, line: () => 'f 272 384 336 384 32 1.5 50' },
      L1:   { pins: { primary_start: [400, 224], primary_end: [400, 336] }, line: (q, c) => `l 400 224 400 336 0 ${c.Lm} 0` },
      // pin 1 is the −Vout rail (bottom), pin 2 ground: initial V(post0)−V(post1) = Vout (negative).
      Cout: { pins: { 1: [576, 416], 2: [576, 336] }, line: (q, c) => `c 576 416 576 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 144, 272, 144], [272, 144, 272, 192],                       // Vin rail -> Q1 drain
      [272, 224, 336, 224], [336, 224, 400, 224],                       // sw rail: Q1 source -> rectifier -> L1
      [272, 224, 272, 288], [272, 288, 208, 288],                       // sw -> Q1 gate-drive reference (floating Vgs)
      [400, 336, 576, 336], [576, 336, 656, 336], [656, 336, 736, 336], // ground rail: L1 end -> Cout -> load
      [736, 336, 736, 480], [736, 480, 128, 480], [128, 480, 128, 336], // ground return round the outside
      [336, 416, 576, 416], [576, 416, 656, 416],                       // −Vout rail
      { pts: [336, 224, 336, 368], needs: ['Q2'] },                     // SR: sw -> Q2 drain
      { pts: [336, 400, 336, 416], needs: ['Q2'] },                     // SR: Q2 source -> −Vout
    ],
    synth: (c) => [
      { line: `v 128 336 128 144 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 144]], attach: { '128,144': ['Q1', 'drain'], '128,336': ['L1', 'primary_end'] } },
      { line: 'g 128 480 128 496 0', posts: [[128, 480]] },
      { line: `v 208 288 208 208 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[208, 288], [208, 208]], attach: { '208,208': ['Q1', 'gate'], '208,288': ['Q1', 'source'] } },
      // SR gate: complementary, referenced to Q2's own source (the −Vout rail). needs Q2.
      { needs: ['Q2'], line: `v 272 416 272 384 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[272, 416], [272, 384]], attach: { '272,384': ['Q2', 'gate'], '272,416': ['Q2', 'source'] } },
      { needs: ['Q2'], line: 'w 272 416 336 416 0', posts: [[272, 416], [336, 416]], wire: true },
      { line: `r 656 416 656 336 0 ${c.rload}`, tag: 'Rload', posts: [[656, 416], [656, 336]], attach: { '656,416': ['Cout', '1'], '656,336': ['Cout', '2'] } },
      { line: '207 656 416 704 416 0 vout', posts: [[656, 416]] },
    ],
    scopeSets: {
      overview:  [['L1', 'current'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['L1', 'both'], ['D1', 'voltage'], ['Q2', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['Q2', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      output:    [['L1', 'current'], ['Rload', 'both']],
    },
    oneOf: [['D1', 'Q2']],   // rectifier: diode XOR synchronous FET
  },

  // Non-isolated inverting Ćuk: input inductor L1, LOW-side switch (sw→common), an energy-transfer
  // coupling cap C1 (switch node → mid node), output inductor L2 (mid → Vout), a freewheel diode D1
  // (mid → common), a series-RC turn-off snubber across the diode node, and the output cap Cout. The
  // series power path lives on one rail at y=224: L1 (Vin→sw) — C1 (sw→mid) — L2 (mid→Vout); shared
  // endpoints at x=320 (switch node) and x=448 (mid node) tie the three in series, exactly as CIAS
  // wires them. Output is NEGATIVE (inverting) — the toy sim handles the sign; vout carries it.
  // Q1 is low-side (source at the common) ⇒ a plain ground-referenced gate drive (like boost/flyback).
  cuk: {
    place: {
      L1:     { pins: { primary_start: [192, 224], primary_end: [320, 224] }, line: (q, c) => `l 192 224 320 224 0 ${c.Lm} 0` },
      Q1:     { pins: { gate: [256, 288], drain: [320, 272], source: [320, 304] }, line: () => 'f 256 288 320 288 32 1.5 50' },
      // Coupling / energy-transfer cap: switch node (pin1) ↔ mid node (pin2). Steady-state V ≈ Vin−Vout.
      C1:     { pins: { 1: [320, 224], 2: [448, 224] }, line: (q, c) => `c 320 224 448 224 0 ${c.C(q)} ${c.vin - c.vout}` },
      L2:     { pins: { primary_start: [448, 224], primary_end: [576, 224] }, line: (q, c) => `l 448 224 576 224 0 ${c.Lm} 0` },
      // Freewheel diode: anode=mid node, cathode=common (conducts mid→common when Q1 is off).
      D1:     { pins: { anode: [496, 272], cathode: [496, 400] }, line: () => 'd 496 272 496 400 2 default' },
      // Series-RC diode snubber off the mid node: Rrc_sw (mid→snubber-mid) then Crc_sw (snubber-mid→common).
      Rrc_sw: { pins: { 1: [448, 320], 2: [448, 360] }, line: (q, c) => `r 448 320 448 360 0 ${c.R(q)}` },
      Crc_sw: { pins: { 1: [448, 360], 2: [448, 400] }, line: (q, c) => `c 448 360 448 400 0 ${c.C(q)} 0` },
      Cout:   { pins: { 1: [576, 224], 2: [576, 400] }, line: (q, c) => `c 576 224 576 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [320, 224, 320, 272],                                 // switch node: L1 end / C1 pin1 -> Q1 drain
      [320, 304, 320, 400],                                 // Q1 source -> common rail
      [448, 224, 448, 272],                                 // mid node: C1 pin2 / L2 start -> tee
      [448, 272, 496, 272],                                 // tee -> D1 anode
      [448, 272, 448, 320],                                 // tee -> Rrc_sw pin1 (snubber)
      [128, 224, 192, 224],                                 // Vin rail -> L1 start
      [576, 224, 640, 224],                                 // Vout rail: Cout pin1 -> load / label
      [128, 400, 256, 400], [256, 400, 320, 400],           // common rail (split at 256 for the gate-drive tie)
      [320, 400, 448, 400], [448, 400, 496, 400],
      [496, 400, 576, 400], [576, 400, 640, 400],
    ],
    synth: (c) => [
      { line: `v 128 400 128 224 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 400], [128, 224]], attach: { '128,224': ['L1', 'primary_start'], '128,400': ['Cout', '2'] } },
      { line: 'g 128 400 128 416 0', posts: [[128, 400]] },
      { line: `v 256 400 256 288 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[256, 400], [256, 288]], attach: { '256,288': ['Q1', 'gate'], '256,400': ['Q1', 'source'] } },
      { line: `r 640 224 640 400 0 ${c.rload}`, tag: 'Rload', posts: [[640, 224], [640, 400]], attach: { '640,224': ['Cout', '1'], '640,400': ['Cout', '2'] } },
      { line: '207 640 224 688 224 0 vout', posts: [[640, 224]] },
    ],
    scopeSets: {
      overview:  [['L1', 'current'], ['D1', 'voltage'], ['Rload', 'voltage']],
      // L1 is a real inductor, so its own current + voltage both plot directly ('both').
      magnetic:  [['L1', 'both'], ['D1', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      output:    [['L1', 'current'], ['Rload', 'both']],
    },
  },

  // Non-isolated SEPIC: input inductor L1, LOW-side switch Q1, coupling cap Cs, second inductor L2 to
  // ground, output diode D1 to Vout. Non-inverting step up/down: Vout ≈ D/(1-D)·Vin. Low-side switch ⇒
  // a plain ground-referenced gate drive (like boost).
  sepic: {
    place: {
      L1: { pins: { primary_start: [192, 224], primary_end: [320, 224] }, line: (q, c) => `l 192 224 320 224 0 ${c.Lm} 0` },
      Q1: { pins: { drain: [320, 272], source: [320, 304], gate: [256, 288] }, line: () => 'f 256 288 320 288 32 1.5 50' },
      Cs: { pins: { 1: [320, 224], 2: [448, 224] }, line: (q, c) => `c 320 224 448 224 0 ${c.C(q)} ${c.vin}` },
      L2: { pins: { primary_end: [448, 224], primary_start: [448, 336] }, line: (q, c) => `l 448 224 448 336 0 ${c.Lm} 0` },
      D1: { pins: { anode: [448, 224], cathode: [576, 224] }, line: () => 'd 448 224 576 224 2 default' },
      Cout: { pins: { 1: [640, 224], 2: [640, 336] }, line: (q, c) => `c 640 224 640 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 224, 192, 224],
      [320, 224, 320, 272],
      [320, 304, 320, 336],
      [576, 224, 640, 224], [640, 224, 704, 224],
      [128, 336, 256, 336], [256, 336, 320, 336], [320, 336, 448, 336], [448, 336, 640, 336], [640, 336, 704, 336],
    ],
    synth: (c) => [
      { line: `v 128 336 128 224 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 224]], attach: { '128,224': ['L1', 'primary_start'], '128,336': ['Cout', '2'] } },
      { line: 'g 128 336 128 352 0', posts: [[128, 336]] },
      { line: `v 256 336 256 288 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[256, 336], [256, 288]], attach: { '256,288': ['Q1', 'gate'], '256,336': ['Q1', 'source'] } },
      { line: `r 704 224 704 336 0 ${c.rload}`, tag: 'Rload', posts: [[704, 224], [704, 336]], attach: { '704,224': ['Cout', '1'], '704,336': ['Cout', '2'] } },
      { line: '207 704 224 752 224 0 vout', posts: [[704, 224]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['D1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['L1', 'both'], ['L2', 'both'], ['D1', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['D1', 'voltage'], ['Rload', 'voltage']],
      rectifier: [['Q1', 'voltage'], ['D1', 'both'], ['Rload', 'voltage']],
      output:    [['Q1', 'voltage'], ['D1', 'voltage'], ['Rload', 'both']],
    },
  },

  // Non-isolated ZETA: high-side switch (Vin→sw), coupling cap Cc (sw→mid), storage inductor L1
  // (sw→gnd), freewheel diode D1 (gnd→mid), output inductor L2 (mid→Vout), output cap. Non-inverting,
  // Vout = D/(1-D)·Vin. High-side switch ⇒ a FLOATING gate-source PWM whose reference wires to the
  // switching node (Q1 source), same idiom as buck Q1. D1 oriented ground→mid.
  zeta: {
    place: {
      Q1:   { pins: { gate: [208, 160], drain: [272, 144], source: [272, 176] }, line: () => 'f 208 160 272 160 32 1.5 50' },
      Cc:   { pins: { 1: [272, 176], 2: [400, 176] }, line: (q, c) => `c 272 176 400 176 0 ${c.C(q)} ${-c.vout}` },
      L1:   { pins: { primary_start: [272, 240], primary_end: [272, 336] }, line: (q, c) => `l 272 240 272 336 0 ${c.Lm} 0` },
      D1:   { pins: { anode: [400, 336], cathode: [400, 176] }, line: () => 'd 400 336 400 176 2 default' },
      L2:   { pins: { primary_start: [400, 176], primary_end: [528, 176] }, line: (q, c) => `l 400 176 528 176 0 ${c.Lm} 0` },
      Cout: { pins: { 1: [528, 176], 2: [528, 336] }, line: (q, c) => `c 528 176 528 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 144, 272, 144],
      [272, 176, 272, 240],
      [208, 240, 272, 240],
      [528, 176, 592, 176],
      [128, 336, 272, 336], [272, 336, 400, 336], [400, 336, 528, 336], [528, 336, 592, 336],
    ],
    synth: (c) => [
      { line: `v 128 336 128 144 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 144]], attach: { '128,144': ['Q1', 'drain'], '128,336': ['Cout', '2'] } },
      { line: 'g 128 336 128 352 0', posts: [[128, 336]] },
      { line: `v 208 240 208 160 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[208, 240], [208, 160]], attach: { '208,160': ['Q1', 'gate'], '208,240': ['Q1', 'source'] } },
      { line: `r 592 176 592 336 0 ${c.rload}`, tag: 'Rload', posts: [[592, 176], [592, 336]], attach: { '592,176': ['Cout', '1'], '592,336': ['Cout', '2'] } },
      { line: '207 592 176 640 176 0 vout', posts: [[592, 176]] },
    ],
    scopeSets: {
      overview:  [['L1', 'current'], ['L2', 'current'], ['D1', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['L1', 'both'], ['L2', 'both'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['L1', 'current'], ['Rload', 'voltage']],
      rectifier: [['D1', 'both'], ['L2', 'current'], ['Rload', 'voltage']],
      output:    [['L2', 'current'], ['Rload', 'both']],
    },
  },

  // Isolated buck-boost (flyback-type): a HIGH-side switch QS1 (Vin→sw) drives the transformer primary
  // (primary_start=sw, primary_end=common); a primary clamp Dpri→Cpri snubs the leakage spike. Energy
  // stored in T1 while QS1 is ON is released to the secondary while OFF (secondary OUT of phase ⇒ flags
  // 4, flyback dot convention), rectified by Dsec into Csec/Rsec. Rsec is the CIAS load. High-side switch
  // ⇒ a FLOATING gate-source PWM referenced to the switching node. Output +12 V.
  isolated_buck_boost: {
    place: {
      QS1:  { pins: { drain: [272, 128], source: [272, 160], gate: [208, 144] }, line: () => 'f 208 144 272 144 32 1.5 50' },
      T1: {
        pins: { primary_start: [352, 160], primary_end: [352, 192], secondary1_end: [432, 160], secondary1_start: [432, 192] },
        line: (q, c) => `T 352 160 432 160 4 ${c.Lm} ${1 / c.n} 0 0 0.999`,
      },
      Dpri: { pins: { anode: [320, 224], cathode: [320, 160] }, line: () => 'd 320 224 320 160 2 default' },
      Cpri: { pins: { 1: [320, 224], 2: [320, 336] }, line: (q, c) => `c 320 224 320 336 0 ${c.C(q)} 0` },
      Dsec: { pins: { anode: [480, 160], cathode: [544, 160] }, line: () => 'd 480 160 544 160 2 default' },
      Csec: { pins: { 1: [544, 160], 2: [544, 336] }, line: (q, c) => `c 544 160 544 336 0 ${c.C(q)} ${c.vout}` },
      Rsec: { pins: { 1: [608, 160], 2: [608, 336] }, line: (q, c) => `r 608 160 608 336 0 ${c.R(q)}` },
    },
    wires: [
      [128, 128, 272, 128],
      [272, 160, 320, 160], [320, 160, 352, 160],
      [352, 192, 352, 336],
      [432, 160, 480, 160],
      [432, 192, 432, 336],
      [544, 160, 608, 160],
      [272, 160, 272, 240], [272, 240, 208, 240],
      [128, 336, 320, 336], [320, 336, 352, 336],
      [352, 336, 432, 336], [432, 336, 544, 336], [544, 336, 608, 336],
    ],
    synth: (c) => [
      { line: `v 128 336 128 128 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 336], [128, 128]], attach: { '128,128': ['QS1', 'drain'], '128,336': ['Csec', '2'] } },
      { line: 'g 128 336 128 352 0', posts: [[128, 336]] },
      { line: `v 208 240 208 144 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[208, 240], [208, 144]], attach: { '208,144': ['QS1', 'gate'], '208,240': ['QS1', 'source'] } },
      { line: '207 608 160 656 160 0 vout', posts: [[608, 160]] },
    ],
    scopeSets: {
      overview:  [['QS1', 'voltage'], ['Dsec', 'voltage'], ['Rsec', 'voltage']],
      magnetic:  [['Dsec', 'voltage'], { magI: [320, 160, 352, 160], magVtag: 'QS1' }, ['Rsec', 'voltage']],
      switch:    [['QS1', 'both'], ['Dsec', 'voltage'], ['Rsec', 'voltage']],
      rectifier: [['QS1', 'voltage'], ['Dsec', 'both'], ['Rsec', 'voltage']],
      output:    [['QS1', 'voltage'], ['Dsec', 'voltage'], ['Rsec', 'both']],
    },
  },

  // Isolated buck (Fly-Buck): a complementary HALF-BRIDGE (QS1 high-side Vin→mid, QS2 low-side mid→gnd)
  // drives T1 primary through a DC-block cap Cpri. FORWARD-type (Dsec conducts while QS1 is on ⇒ secondary
  // IN PHASE, flags 0). 1:1 transformer, Vout ≈ D·Vin ≈ +12 V. QS1 high-side ⇒ FLOATING gate-source PWM
  // referenced to the mid node; QS2 low-side ⇒ ground-referenced complementary PWM. Load = CIAS Rsec.
  isolated_buck: {
    place: {
      QS1:  { pins: { gate: [208, 128], drain: [272, 112], source: [272, 144] }, line: () => 'f 208 128 272 128 32 1.5 50' },
      QS2:  { pins: { gate: [336, 224], drain: [272, 208], source: [272, 240] }, line: () => 'f 336 224 272 224 32 1.5 50' },
      T1: {
        pins: { primary_start: [400, 176], primary_end: [400, 208], secondary1_end: [496, 176], secondary1_start: [496, 208] },
        line: (q, c) => `T 400 176 496 176 0 ${c.Lm} ${1 / c.n} 0 0 0.999`,
      },
      Cpri: { pins: { 1: [400, 240], 2: [400, 400] }, line: (q, c) => `c 400 240 400 400 0 ${c.C(q)} ${c.vin * c.duty}` },
      Dsec: { pins: { anode: [560, 176], cathode: [624, 176] }, line: () => 'd 560 176 624 176 2 default' },
      Csec: { pins: { 1: [688, 176], 2: [688, 400] }, line: (q, c) => `c 688 176 688 400 0 ${c.C(q)} ${c.vout}` },
      Rsec: { pins: { 1: [752, 176], 2: [752, 400] }, line: (q, c) => `r 752 176 752 400 0 ${c.R(q)}` },
    },
    wires: [
      [128, 112, 272, 112],
      [272, 144, 272, 176], [272, 176, 272, 208],
      [272, 176, 400, 176],
      [208, 176, 272, 176],
      [400, 208, 400, 240],
      [496, 176, 560, 176],
      [272, 240, 272, 400],
      [496, 208, 496, 400],
      [336, 288, 336, 400],
      [624, 176, 688, 176], [688, 176, 752, 176],
      [128, 400, 272, 400], [272, 400, 336, 400], [336, 400, 400, 400],
      [400, 400, 496, 400], [496, 400, 688, 400], [688, 400, 752, 400],
    ],
    synth: (c) => [
      { line: `v 128 400 128 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 400], [128, 112]], attach: { '128,112': ['QS1', 'drain'], '128,400': ['Cpri', '2'] } },
      { line: 'g 128 400 128 416 0', posts: [[128, 400]] },
      { line: `v 208 176 208 128 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[208, 176], [208, 128]], attach: { '208,128': ['QS1', 'gate'], '208,176': ['QS1', 'source'] } },
      { line: `v 336 288 336 224 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[336, 288], [336, 224]], attach: { '336,224': ['QS2', 'gate'], '336,288': ['QS2', 'source'] } },
      { line: '207 752 176 800 176 0 vout', posts: [[752, 176]] },
    ],
    scopeSets: {
      overview:  [['QS1', 'voltage'], ['Dsec', 'voltage'], ['Rsec', 'voltage']],
      magnetic:  [['Dsec', 'voltage'], { magI: [272, 176, 400, 176], magVtag: 'QS1' }, ['Rsec', 'voltage']],
      switch:    [['QS1', 'both'], ['Dsec', 'voltage'], ['Rsec', 'voltage']],
      rectifier: [['QS1', 'voltage'], ['Dsec', 'both'], ['Rsec', 'voltage']],
      output:    [['QS1', 'voltage'], ['Dsec', 'voltage'], ['Rsec', 'both']],
    },
  },

  // Isolated two-switch forward: primary winding between HIGH-side Q1 (Vin→pri_top) and LOW-side Q2
  // (pri_bottom→gnd); both toggle on the SAME duty. Clamp diodes D1 (anode=gnd, cathode=pri_top) and D2
  // (anode=pri_bottom, cathode=Vin) recycle magnetizing energy during OFF. FORWARD-type (secondary IN
  // PHASE, flags 0): Dfwd conducts while the switches are ON. Secondary: T1 → Dfwd → Lout → Cout, with Dfw
  // freewheeling. Q1 high-side ⇒ FLOATING gate-source PWM; Q2 low-side ⇒ ground-ref PWM (separate drives).
  two_switch_forward: {
    place: {
      Q1:   { pins: { gate: [256, 128], drain: [320, 112], source: [320, 144] }, line: () => 'f 256 128 320 128 32 1.5 50' },
      Q2:   { pins: { gate: [264, 192], drain: [320, 176], source: [320, 208] }, line: () => 'f 264 192 320 192 32 1.5 50' },
      D1:   { pins: { anode: [224, 336], cathode: [224, 144] }, line: () => 'd 224 336 224 144 2 default' },
      D2:   { pins: { anode: [272, 176], cathode: [272, 96] }, line: () => 'd 272 176 272 96 2 default' },
      T1: {
        pins: { primary_start: [320, 144], primary_end: [320, 176], secondary1_start: [448, 144], secondary1_end: [448, 176] },
        line: (q, c) => `T 320 144 448 144 0 ${c.Lm} ${1 / c.n} 0 0 0.999`,
      },
      Dfwd: { pins: { anode: [448, 144], cathode: [576, 144] }, line: () => 'd 448 144 576 144 2 default' },
      Dfw:  { pins: { anode: [576, 336], cathode: [576, 144] }, line: () => 'd 576 336 576 144 2 default' },
      Lout: { pins: { primary_start: [576, 144], primary_end: [704, 144] }, line: (q, c) => `l 576 144 704 144 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [704, 144], 2: [704, 336] }, line: (q, c) => `c 704 144 704 336 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [176, 96, 272, 96], [272, 96, 320, 96], [320, 96, 320, 112],
      [224, 144, 256, 144], [256, 144, 320, 144],
      [272, 176, 320, 176],
      [320, 208, 320, 336],
      [448, 176, 448, 336],
      [704, 144, 768, 144],
      [176, 336, 224, 336], [224, 336, 264, 336], [264, 336, 320, 336],
      [320, 336, 448, 336], [448, 336, 576, 336], [576, 336, 704, 336], [704, 336, 768, 336],
    ],
    synth: (c) => [
      { line: `v 176 336 176 96 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 336], [176, 96]], attach: { '176,96': ['Q1', 'drain'], '176,336': ['Cout', '2'] } },
      { line: 'g 176 336 176 352 0', posts: [[176, 336]] },
      { line: `v 256 144 256 128 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[256, 144], [256, 128]], attach: { '256,128': ['Q1', 'gate'], '256,144': ['Q1', 'source'] } },
      { line: `v 264 336 264 192 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[264, 336], [264, 192]], attach: { '264,192': ['Q2', 'gate'], '264,336': ['Q2', 'source'] } },
      { line: `r 768 144 768 336 0 ${c.rload}`, tag: 'Rload', posts: [[768, 144], [768, 336]], attach: { '768,144': ['Cout', '1'], '768,336': ['Cout', '2'] } },
      { line: '207 704 144 752 144 0 vout', posts: [[704, 144]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Dfwd', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lout', 'both'], ['Dfwd', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dfwd', 'both'], ['Dfw', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  // Isolated LLC resonant half-bridge (DEFAULT = full-bridge secondary rectifier). Q1 (high-side) / Q2
  // (low-side) form a half-bridge across the Vin bus; a split DC-block divider (Chi/Clo + balance Rbal)
  // fixes the midpoint at Vin/2. The SW node drives a SERIES tank Cr→Lr→T1 primary_start; T1 primary_end
  // returns to the split-cap midpoint. Secondary feeds a 4-diode full-wave bridge (DH1/DH2→Vout,
  // DL1/DL2→gnd) — rectifies both half-cycles so dot phase isn't critical (flags 0). NOTE: ctx picks the
  // FIRST magnetic (Lr) as the timescale driver so ctx.n=1; the step-down ratio is read from T1's own
  // turnsRatios. High-side Q1 floating drive; low-side Q2 ground-ref; complementary ~50/50.
  llc: LLC_LAYOUT('llc'),

  // Isolated SRC (series-resonant) half-bridge — identical structure to LLC (series Cr-Lr tank, full-bridge rect) (DEFAULT = full-bridge secondary rectifier). Q1 (high-side) / Q2
  // (low-side) form a half-bridge across the Vin bus; a split DC-block divider (Chi/Clo + balance Rbal)
  // fixes the midpoint at Vin/2. The SW node drives a SERIES tank Cr→Lr→T1 primary_start; T1 primary_end
  // returns to the split-cap midpoint. Secondary feeds a 4-diode full-wave bridge (DH1/DH2→Vout,
  // DL1/DL2→gnd) — rectifies both half-cycles so dot phase isn't critical (flags 0). NOTE: ctx picks the
  // FIRST magnetic (Lr) as the timescale driver so ctx.n=1; the step-down ratio is read from T1's own
  // turnsRatios. High-side Q1 floating drive; low-side Q2 ground-ref; complementary ~50/50.
  src: LLC_LAYOUT('src'),

  // Non-isolated four-switch buck-boost (FSBB): a BUCK leg (Q1 high-side Vin→sw1, Q2 low-side sw1→gnd)
  // and a BOOST leg (Q3 high-side sw2→Vout, Q4 low-side sw2→gnd) bridged by a single inductor L between
  // the two switch nodes. Each leg has an RC turn-off snubber (Crc_sw→Rrc_sw). Body diodes D1-D4 and
  // numerical-aid caps Csw1/Csw2 are NOT listed comps — ignored. No CIAS load resistor ⇒ synthesize
  // Rload. Each switch runs on its OWN stimulus duty (c.dutyOf): Q1≈0.93 / Q2≈0.05 (buck pair), Q3=1.00,
  // Q4=0.00 ⇒ synchronous BUCK, L conducting to Vout through the always-on Q3. Q1 & Q3 HIGH-side (floating
  // drives referenced to their sw node); Q2 & Q4 LOW-side (ground-ref).
  fsbb: {
    place: {
      Q1:      { pins: { gate: [208, 192], drain: [272, 176], source: [272, 208] }, line: () => 'f 208 192 272 192 32 1.5 50' },
      Q2:      { pins: { gate: [400, 256], drain: [336, 240], source: [336, 272] }, line: () => 'f 400 256 336 256 32 1.5 50' },
      Q4:      { pins: { gate: [848, 256], drain: [784, 240], source: [784, 272] }, line: () => 'f 848 256 784 256 32 1.5 50' },
      Q3:      { pins: { gate: [976, 192], drain: [912, 176], source: [912, 208] }, line: () => 'f 976 192 912 192 32 1.5 50' },
      L:       { pins: { primary_start: [464, 208], primary_end: [720, 208] }, line: (q, c) => `l 464 208 720 208 0 ${c.Lm} 0` },
      Crc_sw1: { pins: { 1: [464, 208], 2: [464, 336] }, line: (q, c) => `c 464 208 464 336 0 ${c.C(q)} 0` },
      Rrc_sw1: { pins: { 1: [464, 336], 2: [464, 416] }, line: (q, c) => `r 464 336 464 416 0 ${c.R(q)}` },
      Crc_sw2: { pins: { 1: [720, 208], 2: [720, 336] }, line: (q, c) => `c 720 208 720 336 0 ${c.C(q)} 0` },
      Rrc_sw2: { pins: { 1: [720, 336], 2: [720, 416] }, line: (q, c) => `r 720 336 720 416 0 ${c.R(q)}` },
      Cout:    { pins: { 1: [1040, 128], 2: [1040, 416] }, line: (q, c) => `c 1040 128 1040 416 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [128, 128, 272, 128], [272, 128, 272, 176],
      [272, 208, 336, 208], [336, 208, 464, 208],
      [336, 208, 336, 240],
      [336, 272, 336, 416],
      [272, 208, 272, 272], [272, 272, 208, 272],
      [720, 208, 784, 208], [784, 208, 912, 208],
      [784, 208, 784, 240],
      [784, 272, 784, 416],
      [912, 176, 912, 128], [912, 128, 1040, 128],
      [1040, 128, 1104, 128],
      [912, 208, 912, 272], [912, 272, 976, 272],
      [128, 416, 336, 416], [336, 416, 400, 416], [400, 416, 464, 416],
      [464, 416, 720, 416], [720, 416, 784, 416], [784, 416, 848, 416],
      [848, 416, 1040, 416], [1040, 416, 1104, 416],
    ],
    synth: (c) => [
      { line: `v 128 416 128 128 0 0 40 ${c.vin} 0 0 0.5`, posts: [[128, 416], [128, 128]], attach: { '128,128': ['Q1', 'drain'], '128,416': ['Cout', '2'] } },
      { line: 'g 128 416 128 432 0', posts: [[128, 416]] },
      { line: `v 208 272 208 192 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q1')}`, posts: [[208, 272], [208, 192]], attach: { '208,192': ['Q1', 'gate'], '208,272': ['Q1', 'source'] } },
      { line: `v 400 416 400 256 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q2')}`, posts: [[400, 416], [400, 256]], attach: { '400,256': ['Q2', 'gate'], '400,416': ['Q2', 'source'] } },
      { line: `v 848 416 848 256 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q4')}`, posts: [[848, 416], [848, 256]], attach: { '848,256': ['Q4', 'gate'], '848,416': ['Q4', 'source'] } },
      { line: `v 976 272 976 192 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q3')}`, posts: [[976, 272], [976, 192]], attach: { '976,192': ['Q3', 'gate'], '976,272': ['Q3', 'source'] } },
      { line: `r 1104 128 1104 416 0 ${c.rload}`, tag: 'Rload', posts: [[1104, 128], [1104, 416]], attach: { '1104,128': ['Cout', '1'], '1104,416': ['Cout', '2'] } },
      { line: '207 1040 128 1088 128 0 vout', posts: [[1040, 128]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Q3', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['L', 'both'], ['Q1', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q2', 'both'], ['L', 'current'], ['Rload', 'voltage']],
      rectifier: [['Q3', 'both'], ['Q4', 'both'], ['L', 'current'], ['Rload', 'voltage']],
      output:    [['L', 'current'], ['Rload', 'both']],
    },
  },

  ahb: {
    // Q1/Q2 half-bridge → ideal switch-node drive (ABT#262; CircuitJS1 can't converge the totem pole).
    place: {
      // DC-block: Cb|1 = Vin bus, Cb|2 = primary-end node (net2). Steady-state V ≈ Vin·(1−D).
      Cb:   { pins: { 1: [680, 112], 2: [680, 160] }, line: (q, c) => `c 680 112 680 160 0 ${c.C(q)} ${c.vin * (1 - c.duty)}` },
      // T1: 2-winding transformer (full-bridge / current-doubler, single secondary) OR a 3-winding 406
      // Custom Transformer (center-tapped: one primary spanning the left column + two stacked secondaries).
      // The deck puts T1's DOTTED primary terminal (primary_start) on the switch node and primary_end on
      // Cb|2, so the winding sees +(Vin − Vcb) while Q1 conducts. Here the switch node is the lower primary
      // post (y 192/208) and Cb|2 the upper one, so the labels sit bottom = start, top = end, and the
      // coupling is flipped to match: flags 4 (secondary dot at the bottom) on the `T`, a -1 primary coil
      // on the 406. Either way V(sw − Cb|2) drives +V(secondary1_start − secondary1_end), as in the deck.
      T1: {
        pins: (q) => isCTr(q)
          ? { primary_start: [736, 208], primary_end: [736, 128],
              secondary1_start: [816, 128], secondary1_end: [816, 160],
              secondary2_start: [816, 176], secondary2_end: [816, 208] }
          : { primary_start: [736, 192], primary_end: [736, 160], secondary1_start: [816, 160], secondary1_end: [816, 192] },
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
          return isCTr(q)
            ? `406 736 128 816 128 0 ${c.L(q)} 0.999 -1:${sec},${sec} 3 0 0 0`
            : `T 736 160 816 160 4 ${c.L(q)} ${sec} 0 0 0.999`
        },
      },
      // Dr1/Dr2 RECTIFY (full-bridge & center-tapped: anode on a secondary leg, cathode → rectified rail)
      // or FREEWHEEL (current-doubler, c.has('Lo2'): cathode on the secondary/Lo node, anode → gnd).
      Dr1: { pins: (q, c) => c.has('Lo2') ? { anode: [816, 300], cathode: [816, 160] } : { anode: [880, 160], cathode: [880, 96] },
             line: (q, c) => c.has('Lo2') ? 'd 816 300 816 160 2 default' : 'd 880 160 880 96 2 default' },
      Dr2: { pins: (q, c) => c.has('Lo2') ? { anode: [848, 300], cathode: [848, 192] } : { anode: [976, 192], cathode: [976, 96] },
             line: (q, c) => c.has('Lo2') ? 'd 848 300 848 192 2 default' : 'd 976 192 976 96 2 default' },
      // Dr3/Dr4 — the LOW legs of the 4-diode bridge, present only in the fullBridge variant.
      Dr3:  { optional: true, pins: { anode: [880, 400], cathode: [880, 288] }, line: () => 'd 880 400 880 288 2 default' },
      Dr4:  { optional: true, pins: { anode: [976, 400], cathode: [976, 288] }, line: () => 'd 976 400 976 288 2 default' },
      // Current-doubler second output inductor Lo2 + tiny balance resistor Rlb (Lout is the first inductor,
      // present in every variant). Lo2 off secondary leg B, summing into Vout alongside Lout.
      Lo2:  { optional: true, pins: { primary_start: [1040, 192], primary_end: [1104, 192] }, line: (q, c) => `l 1040 192 1104 192 0 ${c.L(q)} 0` },
      // Rlb (Lo2's series balance resistor) climbs its OWN column and reaches Vout over the top at y=64:
      // on x=1168 it was drawn on top of Cout, and y=96 between 1040 and 1168 is Lout's own body.
      Rlb:  { optional: true, pins: { 1: [1104, 144], 2: [1104, 96] }, line: (q, c) => `r 1104 144 1104 96 0 ${c.R(q)}` },
      Lout: { pins: { primary_start: [1040, 96], primary_end: [1168, 96] }, line: (q, c) => `l 1040 96 1168 96 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [1168, 96], 2: [1168, 400] }, line: (q, c) => `c 1168 96 1168 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // ── common: Vin bus, sw node, primary net2, gnd rail, Vout→Rload ──
      // The Q1/Q2 post stubs (448 at y=144/176/256/288, the 384 spurs) went with the FETs the ideal
      // `drive` replaced.
      [176, 112, 448, 112], [448, 112, 680, 112],
      [448, 192, 736, 192],
      [680, 160, 736, 160],
      [176, 400, 448, 400],
      [1168, 96, 1232, 96],                                   // Vout (Cout|1) → Rload
      // rectified rail → Lout: both RECTIFYING variants (full-bridge & center-tapped), never the doubler.
      { pts: [880, 96, 976, 96], not: ['Lo2'] }, { pts: [976, 96, 1040, 96], not: ['Lo2'] },
      // ── full-bridge (needs Dr3): T1 single secondary → 4-diode bridge → rail; Dr3/Dr4 anodes → gnd ──
      { pts: [816, 160, 880, 160], needs: ['Dr3'] }, { pts: [880, 160, 880, 288], needs: ['Dr3'] },
      { pts: [816, 192, 976, 192], needs: ['Dr3'] }, { pts: [976, 192, 976, 288], needs: ['Dr3'] },
      { pts: [448, 400, 880, 400], needs: ['Dr3'] }, { pts: [880, 400, 976, 400], needs: ['Dr3'] },
      { pts: [976, 400, 1168, 400], needs: ['Dr3'] }, { pts: [1168, 400, 1232, 400], needs: ['Dr3'] },
      // ── center-tapped (Dr1 present, no Dr3/Lo2): 406 primary bridges → net2 / sw; outer ends → Dr1/Dr2;
      //    center tap → gnd; Dr cathodes reuse the common rectified rail → Lout ──
      { pts: [736, 128, 736, 160], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [736, 208, 736, 192], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [816, 128, 848, 128], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [848, 128, 848, 160], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [848, 160, 880, 160], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },   // approach Dr1's anode sideways, not down through its body
      { pts: [816, 208, 976, 208], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [976, 208, 976, 192], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [816, 160, 816, 176], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, // join the center tap
      { pts: [816, 176, 744, 176], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [744, 176, 744, 400], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [448, 400, 744, 400], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [744, 400, 1168, 400], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [1168, 400, 1232, 400], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      // ── current-doubler (needs Lo2): single-secondary T → Lout off leg A, Lo2 off leg B; Dr1/Dr2 freewheel ──
      { pts: [816, 160, 1040, 96], needs: ['Lo2'] },          // leg A (Dr1 cathode) → Lout start
      { pts: [816, 192, 848, 192], needs: ['Lo2'] }, { pts: [848, 192, 1040, 192], needs: ['Lo2'] }, // leg B → Dr2 cathode → Lo2 start (chained)
      { pts: [1104, 192, 1104, 144], needs: ['Lo2'] }, { pts: [1104, 96, 1104, 64], needs: ['Lo2'] },  // Lo2 end → Rlb → over the top → Vout
      { pts: [1104, 64, 1168, 64], needs: ['Lo2'] }, { pts: [1168, 64, 1168, 96], needs: ['Lo2'] },
      { pts: [816, 300, 816, 400], needs: ['Lo2'] }, { pts: [848, 300, 848, 400], needs: ['Lo2'] }, // Dr1/Dr2 anodes → gnd
      { pts: [448, 400, 816, 400], needs: ['Lo2'] }, { pts: [816, 400, 848, 400], needs: ['Lo2'] }, { pts: [848, 400, 1168, 400], needs: ['Lo2'] }, { pts: [1168, 400, 1232, 400], needs: ['Lo2'] },
    ],
    synth: (c) => [
      { line: `v 176 400 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 400], [176, 112]], attach: { '176,112': ['Cb', '1'], '176,400': ['Cout', '2'] } },
      { line: 'g 176 400 176 416 0', posts: [[176, 400]] },
      { line: `r 1232 96 1232 400 0 ${c.rload}`, tag: 'Rload', posts: [[1232, 96], [1232, 400]], attach: { '1232,96': ['Cout', '1'], '1232,400': ['Cout', '2'] } },
      { line: '207 1168 96 1216 96 0 vout', posts: [[1168, 96]] },
    ],
    // Ideal half-bridge drive (ABT#262): switch node (448,192) swings a 0..Vin square at fsw, duty D
    // against the Vin− rail (448,400), in place of the un-convergeable MOSFETs Q1/Q2. Tagged 'Q1'.
    // Referenced to the − rail (see the llc note on the sign): the Vin+ rail here already carries Cb, so
    // the drawing has nothing dangling, and re-anchoring would move this sim's operating point.
    drive: {
      fets: ['Q1', 'Q2'],
      sources: (c) => [
        { line: `v 448 192 448 400 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} 0 ${c.duty}`, posts: [[448, 192], [448, 400]], tag: 'Q1' },
      ],
    },
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Dr1', 'voltage'], ['Rload', 'voltage']],
      // Lout is a real inductor, so its own current + voltage both plot directly ('both').
      magnetic:  [['Lout', 'both'], ['Dr1', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dr1', 'both'], ['Dr3', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  acf: {
    place: {
      // flag 8 flips the symbol: source up on Vin, drain on the clamp node, so that its body diode charges Cc.
      Sc:    { pins: { gate: [208, 192], source: [272, 176], drain: [272, 208] }, line: () => 'f 208 192 272 192 40 1.5 50' },
      Q1:    { pins: { gate: [288, 192], drain: [352, 176], source: [352, 208] }, line: () => 'f 288 192 352 192 32 1.5 50' },
      Cc:    { pins: { 1: [272, 288], 2: [352, 288] }, line: (q, c) => `c 272 288 352 288 0 ${c.C(q)} ${c.vin * c.duty / (1 - c.duty)}` },
      T1: {
        pins: { primary_start: [448, 208], primary_end: [448, 240], secondary1_start: [544, 208], secondary1_end: [544, 240] },
        line: (q, c) => `T 448 208 544 208 0 ${c.Lm} ${1 / c.n} 0 0 0.999`,
      },
      SRfwd: { pins: { gate: [512, 208], drain: [576, 192], source: [576, 224] }, line: () => 'f 512 208 576 208 32 1.5 50' },
      SRfw:  { pins: { gate: [704, 208], drain: [640, 192], source: [640, 224] }, line: () => 'f 704 208 640 208 32 1.5 50' },
      Lout:  { pins: { primary_start: [640, 192], primary_end: [768, 192] }, line: (q, c) => `l 640 192 768 192 0 ${c.L(q)} 0` },
      Cout:  { pins: { 1: [768, 192], 2: [768, 352] }, line: (q, c) => `c 768 192 768 352 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      [176, 128, 208, 128], [208, 128, 272, 128], [272, 128, 352, 128], // Vin rail
      [272, 176, 272, 128],                                 // Sc source -> Vin
      [352, 176, 352, 128],                                 // Q1 drain -> Vin
      [272, 208, 272, 288],                                 // Sc drain -> Cc pin1 (clamp node)
      [352, 208, 352, 288],                                 // Q1 source -> Cc pin2 (switch node)
      [352, 208, 448, 208],                                 // sw rail: Q1 source -> T1 primary_start
      [448, 240, 448, 352],                                 // T1 primary_end -> gnd
      [544, 208, 544, 224], [544, 224, 576, 224],           // T1 secondary1_start -> SRfwd source (net3)
      [544, 240, 544, 352],                                 // T1 secondary1_end -> gnd
      [576, 192, 640, 192],                                 // SRfwd drain -> rectified node (Lout / SRfw drain)
      [640, 224, 640, 352],                                 // SRfw source -> gnd
      [768, 192, 816, 192],                                 // Vout rail: Cout pin1 -> Rload
      [176, 352, 448, 352], [448, 352, 544, 352], [544, 352, 640, 352],
      [640, 352, 704, 352], [704, 352, 768, 352], [768, 352, 816, 352], // gnd rail
    ],
    synth: (c) => [
      { line: `v 176 352 176 128 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 352], [176, 128]], attach: { '176,128': ['Q1', 'drain'], '176,352': ['Cout', '2'] } },
      { line: 'g 176 352 176 368 0', posts: [[176, 352]] },
      // Q1 main switch — HIGH-side, FLOATING drive referenced to its source (sw node), duty D.
      { line: `v 288 320 288 192 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[288, 320], [288, 192]], attach: { '288,192': ['Q1', 'gate'], '288,320': ['Q1', 'source'] } },
      { line: 'w 288 320 352 320 0', posts: [[288, 320], [352, 320]], wire: true },
      { line: 'w 352 320 352 288 0', posts: [[352, 320], [352, 288]], wire: true },
      // Sc clamp switch — drive referenced to its source (Vin), COMPLEMENTARY (1−D).
      { line: `v 208 128 208 192 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[208, 128], [208, 192]], attach: { '208,192': ['Sc', 'gate'], '208,128': ['Sc', 'source'] } },
      // SRfwd forward SR — source is the swinging secondary node ⇒ FLOATING drive, IN PHASE with Q1 (duty D).
      { line: `v 512 320 512 208 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[512, 320], [512, 208]], attach: { '512,208': ['SRfwd', 'gate'], '512,320': ['SRfwd', 'source'] } },
      { line: 'w 512 320 576 320 0', posts: [[512, 320], [576, 320]], wire: true },
      { line: 'w 576 320 576 224 0', posts: [[576, 320], [576, 224]], wire: true },
      // SRfw freewheel SR — source is gnd ⇒ GROUND-referenced drive, complementary (1−D).
      { line: `v 704 288 704 208 0 2 ${c.fVis} 5 5 0 ${1 - c.duty}`, posts: [[704, 288], [704, 208]], attach: { '704,208': ['SRfw', 'gate'], '704,288': ['SRfw', 'source'] } },
      { line: 'w 704 288 704 352 0', posts: [[704, 288], [704, 352]], wire: true },
      { line: `r 816 192 816 352 0 ${c.rload}`, tag: 'Rload', posts: [[816, 192], [816, 352]], attach: { '816,192': ['Cout', '1'], '816,352': ['Cout', '2'] } },
      { line: '207 816 192 864 192 0 vout', posts: [[816, 192]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['SRfwd', 'voltage'], ['Rload', 'voltage']],
      // Lout is a real inductor, so its own current + voltage both plot directly ('both').
      magnetic:  [['Lout', 'both'], ['SRfwd', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Sc', 'both'], ['Rload', 'voltage']],
      rectifier: [['SRfwd', 'both'], ['SRfw', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  // Isolated 3-level NPC phase-shifted (half) bridge (DEFAULT = full-bridge secondary rectifier). Four
  // switches S1..S4 form a VERTICAL stack across the DC bus (S1 drain=Vin, S4 source=gnd); the split-cap
  // divider CsHi/CsLo pins the bus midpoint (net1) at Vin/2. The three inner junctions are net2 (S1src/
  // S2drain), net3 (S2src/S3drain — the FLYING switching node) and net4 (S3src/S4drain); NPC clamp diodes
  // DC1 (mid→net2) and DC2 (net4→mid) tie the outer junctions to the midpoint. The primary tank hangs
  // between the flying node and the midpoint: net3 → Lr → T1 primary_start (net5), T1 primary_end → mid,
  // with a series-RC damper (Crc_pri→Rrc_pri) from net5 back to mid. S1..S3 have SWINGING sources ⇒
  // FLOATING gate drives referenced to each own source; S4 is low-side (ground-referenced). Each FET runs
  // on its OWN phase-shift stimulus duty (c.dutyOf). Secondary is a 4-diode full bridge (Dr1..Dr4) → Lout
  // → Cout. NOTE: ctx picks the FIRST magnetic (Lr) as the timescale driver so ctx.n=1; the step-down
  // ratio is read from T1's own turnsRatios. The mid rail (y=304) and the net8 secondary leg both CROSS a
  // switching column without a shared vertex — a crossing is NOT a junction (same idiom as the llc mid
  // rail crossing the Q2 leg), so they carry no short.
  pshb: {
    place: {
      // DC-bus split divider: CsHi = Vin→mid, CsLo = mid→gnd; midpoint (net1) sits at Vin/2.
      CsHi: { pins: { 1: [272, 112], 2: [272, 304] }, line: (q, c) => `c 272 112 272 304 0 ${c.C(q)} ${c.vin / 2}` },
      CsLo: { pins: { 1: [272, 304], 2: [272, 480] }, line: (q, c) => `c 272 304 272 480 0 ${c.C(q)} ${c.vin / 2}` },
      // Vertical switch stack S1..S4 → ideal flying-node drive (ABT#262; CircuitJS1 can't converge the
      // stacked source-followers). Consumed by `drive` below; a 0..Vin square approximates the NPC
      // 3-level flying node (net3) at its fundamental — the tank amplitude (±Vin/2 vs mid) is preserved.
      // (The NPC clamp diodes DC1/DC2 are consumed by `drive` — see the note there — so they carry no
      // placement: restoring the real S1..S4 stack must restore their geometry with it.)
      // Resonant/leakage inductor: flying node (net3) → net5.
      Lr: { pins: { primary_start: [640, 272], primary_end: [736, 272] }, line: (q, c) => `l 640 272 736 272 0 ${c.Lm} 0` },
      // 2-winding transformer (full-bridge / current-doubler) or 3-winding 406 (center-tapped, dual sec).
      T1: {
        pins: (q) => isCTr(q)
          ? { primary_start: [800, 240], primary_end: [800, 320],
              secondary1_start: [880, 240], secondary1_end: [880, 272],
              secondary2_start: [880, 288], secondary2_end: [880, 320] }
          : { primary_start: [800, 272], primary_end: [800, 304], secondary1_start: [880, 272], secondary1_end: [880, 304] },
        // 3-level NOTE: unlike the other bridges (which use c.L(q), the transformer's OWN large
        // magnetizing inductance), pshb's T1 uses c.Lm (the resonant-inductor-scaled value). The real NPC
        // clamps the flying node to the bus mid during its ZERO level via DC1/DC2; a single 2-level ideal
        // source (`drive` below) can't reproduce that and over-drives with the true (large) Lm. The smaller
        // c.Lm acts as the effective shunt that stands in for the mid-clamp, landing Vout at design. (ABT#262)
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
          return isCTr(q)
            ? `406 800 240 880 240 0 ${c.Lm} 0.999 1:${sec},${sec} 3 0 0 0`
            : `T 800 272 880 272 0 ${c.Lm} ${sec} 0 0 0.999`
        },
      },
      // Series-RC primary damper across the tank: Crc_pri (net5→net6) then Rrc_pri (net6→mid).
      Crc_pri: { pins: { 1: [744, 272], 2: [744, 288] }, line: (q, c) => `c 744 272 744 288 0 ${c.C(q)} 0` },
      Rrc_pri: { pins: { 1: [744, 288], 2: [744, 304] }, line: (q, c) => `r 744 288 744 304 0 ${c.R(q)}` },
      // Dr1/Dr2 RECTIFY (full-bridge & center-tapped) or FREEWHEEL (current-doubler, c.has('Lo2')).
      Dr1: { pins: (q, c) => c.has('Lo2') ? { anode: [920, 430], cathode: [920, 272] } : { anode: [960, 272], cathode: [960, 176] },
             line: (q, c) => c.has('Lo2') ? 'd 920 430 920 272 2 default' : 'd 960 272 960 176 2 default' },
      Dr2: { pins: (q, c) => c.has('Lo2') ? { anode: [1000, 450], cathode: [1000, 304] } : { anode: [1056, 304], cathode: [1056, 176] },
             line: (q, c) => c.has('Lo2') ? 'd 1000 450 1000 304 2 default' : 'd 1056 304 1056 176 2 default' },
      // Dr3/Dr4 — the LOW legs of the 4-diode bridge, present only in the fullBridge variant.
      Dr3: { optional: true, pins: { anode: [960, 480], cathode: [960, 336] }, line: () => 'd 960 480 960 336 2 default' },
      Dr4: { optional: true, pins: { anode: [1056, 480], cathode: [1056, 336] }, line: () => 'd 1056 480 1056 336 2 default' },
      // Current-doubler second inductor Lo2 + balance resistor Rlb (Lout is the first, all variants).
      Lo2:  { optional: true, pins: { primary_start: [1120, 320], primary_end: [1184, 320] }, line: (q, c) => `l 1120 320 1184 320 0 ${c.L(q)} 0` },
      // Rlb climbs its own column and reaches Vout over the top (y=144): on x=1248 it was drawn on top
      // of Cout, and y=176 between 1120 and 1248 is Lout's own body.
      Rlb:  { optional: true, pins: { 1: [1184, 224], 2: [1184, 144] }, line: (q, c) => `r 1184 224 1184 144 0 ${c.R(q)}` },
      Lout: { pins: { primary_start: [1120, 176], primary_end: [1248, 176] }, line: (q, c) => `l 1120 176 1248 176 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [1248, 176], 2: [1248, 480] }, line: (q, c) => `c 1248 176 1248 480 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // Vin bus (net0): source top → CsHi top. (The run out to the S1 drain column went with the stack.)
      [176, 112, 272, 112],
      // The S1..S4 column (448 at y=128…448), the gate-drive helper spurs (384) and the clamp ties all
      // went with the stack the ideal `drive` replaces — none of them reached a placed part any more.
      // Mid rail (net1): divider mid → damper → T1 primary_end. Crosses the flying column at
      // (448,304) with NO vertex there — a crossing, not a junction, so no short (as in the llc mid rail).
      [272, 304, 336, 304], [336, 304, 744, 304], [744, 304, 800, 304],
      // Primary tank: flying node (net3) → Lr → net5 → T1 primary_start; net5 also feeds the RC damper.
      [448, 272, 640, 272], [736, 272, 744, 272], [744, 272, 800, 272],
      // Vout rail (common).
      [1248, 176, 1312, 176],
      // gnd-left (common): source gnd ─ CsLo bottom ─ S4 source.
      [176, 480, 272, 480], [272, 480, 448, 480],
      // rectified rail → Lout: rectifying variants only (full-bridge & center-tapped).
      { pts: [960, 176, 1056, 176], not: ['Lo2'] }, { pts: [1056, 176, 1120, 176], not: ['Lo2'] },
      // ── full-bridge (needs Dr3): secondary legs → 4-diode bridge; gnd rail through Dr3/Dr4 ──
      { pts: [880, 272, 960, 272], needs: ['Dr3'] }, { pts: [960, 272, 960, 336], needs: ['Dr3'] },
      { pts: [880, 304, 1056, 304], needs: ['Dr3'] }, { pts: [1056, 304, 1056, 336], needs: ['Dr3'] },
      { pts: [448, 480, 960, 480], needs: ['Dr3'] }, { pts: [960, 480, 1056, 480], needs: ['Dr3'] }, { pts: [1056, 480, 1248, 480], needs: ['Dr3'] }, { pts: [1248, 480, 1312, 480], needs: ['Dr3'] },
      // ── center-tapped (Dr1, no Dr3/Lo2): 406 primary bridges; outer ends → Dr1/Dr2 anodes; tap → gnd ──
      { pts: [800, 240, 800, 272], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [800, 320, 800, 304], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      // sec1 outer end → Dr1's ANODE sideways at x=928: dropping down x=960 drew the wire through Dr1.
      { pts: [880, 240, 928, 240], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [928, 240, 928, 272], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [928, 272, 960, 272], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [880, 320, 1056, 320], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [1056, 320, 1056, 304], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [880, 272, 880, 288], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [880, 288, 820, 288], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [820, 288, 820, 480], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [448, 480, 820, 480], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [820, 480, 1248, 480], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [1248, 480, 1312, 480], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      // ── current-doubler (needs Lo2): single-secondary T → Lout off leg A, Lo2 off leg B; Dr1/Dr2 freewheel ──
      { pts: [880, 272, 920, 272], needs: ['Lo2'] }, { pts: [920, 272, 1120, 272], needs: ['Lo2'] }, { pts: [1120, 272, 1120, 176], needs: ['Lo2'] },
      { pts: [880, 304, 1000, 304], needs: ['Lo2'] }, { pts: [1000, 304, 1120, 304], needs: ['Lo2'] }, { pts: [1120, 304, 1120, 320], needs: ['Lo2'] },
      { pts: [1184, 320, 1184, 224], needs: ['Lo2'] }, { pts: [1184, 144, 1248, 144], needs: ['Lo2'] }, { pts: [1248, 144, 1248, 176], needs: ['Lo2'] },
      { pts: [920, 430, 920, 480], needs: ['Lo2'] }, { pts: [1000, 450, 1000, 480], needs: ['Lo2'] },
      { pts: [448, 480, 920, 480], needs: ['Lo2'] }, { pts: [920, 480, 1000, 480], needs: ['Lo2'] }, { pts: [1000, 480, 1248, 480], needs: ['Lo2'] }, { pts: [1248, 480, 1312, 480], needs: ['Lo2'] },
    ],
    synth: (c) => [
      { line: `v 176 480 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 480], [176, 112]], attach: { '176,112': ['CsHi', '1'], '176,480': ['CsLo', '2'] } },
      { line: 'g 176 480 176 496 0', posts: [[176, 480]] },
      { line: `r 1312 176 1312 480 0 ${c.rload}`, tag: 'Rload', posts: [[1312, 176], [1312, 480]], attach: { '1312,176': ['Cout', '1'], '1312,480': ['Cout', '2'] } },
      { line: '207 1248 176 1296 176 0 vout', posts: [[1248, 176]] },
    ],
    // Ideal 3-level drive (ABT#262): flying node net3 (448,272) swings a 0..Vin square at fsw, duty D
    // against the gnd rail (448,480), in place of the S1..S4 stack. Tagged 'S1'. Referenced to gnd (see
    // the llc note on the sign): the Vin+ rail here already carries CsHi so nothing dangles, and this
    // sim's Lm stand-in below is tuned around this drive. The NPC CLAMP DIODES DC1/DC2 are consumed too: their far ends are
    // the stack's inner nodes (net2/net4), which the single ideal source does not reproduce — drawn,
    // they would hang off a wire stub with nothing on the other end. The mid-clamp they provide is
    // already stood in for by T1's c.Lm shunt (see the T1 note above).
    drive: {
      fets: ['S1', 'S2', 'S3', 'S4', 'DC1', 'DC2'],
      sources: (c) => [
        { line: `v 448 272 448 480 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} 0 ${c.duty}`, posts: [[448, 272], [448, 480]], tag: 'S1' },
      ],
    },
    scopeSets: {
      overview:  [['S1', 'voltage'], ['Dr1', 'voltage'], ['Rload', 'voltage']],
      // Lr (resonant/leakage) and Lout (output choke) are real inductors, so their own I+V plot directly.
      magnetic:  [['Lr', 'both'], ['Lout', 'both'], ['Rload', 'voltage']],
      switch:    [['S1', 'both'], ['S4', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dr1', 'both'], ['Dr3', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  cllc: {
    // ABT#262: BOTH bridges are un-convergeable FET totem-poles. Primary Q1-Q4 → two antiphase ideal leg
    // drives (`drive` below). Secondary synchronous-rectifier Qa-Qd → a passive DIODE bridge (a SR FET
    // conducts exactly when its body diode would, so a diode is the faithful rectifier and it converges;
    // the SR only trades diode drop for efficiency, irrelevant to a visual sim).
    place: {
      // ── primary resonant tank Cr1 → Lr1 → T1 primary ──────────────────────────────────────────
      Cr1: { pins: { 1: [336, 256], 2: [400, 256] }, line: (q, c) => `c 336 256 400 256 0 ${c.C(q)} 0` },
      Lr1: { pins: { primary_start: [608, 256], primary_end: [720, 256] }, line: (q, c) => `l 608 256 720 256 0 ${c.L(q)} 0` },
      T1: {
        pins: { primary_start: [800, 256], primary_end: [800, 288], secondary1_start: [880, 256], secondary1_end: [880, 288] },
        line: (q, c) => `T 800 256 880 256 0 ${c.Lm} ${1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)} 0 0 0.999`,
      },
      // ── secondary resonant tank Lr2 → Cr2 (mirror of the primary) ─────────────────────────────
      Lr2: { pins: { primary_start: [944, 256], primary_end: [1056, 256] }, line: (q, c) => `l 944 256 1056 256 0 ${c.L(q)} 0` },
      Cr2: { pins: { 1: [1184, 256], 2: [1248, 256] }, line: (q, c) => `c 1184 256 1248 256 0 ${c.C(q)} 0` },
      // the SR current-sense shunt the engine puts in series with the secondary tank (since 8acee60):
      // Cr2.2 (senseP) → Rsense → leg-a mid (node_c)
      Rsense: { pins: { 1: [1248, 256], 2: [1312, 256] }, line: (q, c) => `r 1248 256 1312 256 0 ${c.R(q)}` },
      // ── secondary full bridge — SR FETs drawn as their rectifying diodes (anode=source net, cathode=
      //    drain net; leg mids net8/net7 → Vout, gnd → leg mids). Pin names stay drain/source (CIAS nets).
      Qc: { pins: { drain: [1120, 160], source: [1120, 192] }, line: () => 'd 1120 192 1120 160 2 default' },
      Qd: { pins: { drain: [1120, 304], source: [1120, 336] }, line: () => 'd 1120 336 1120 304 2 default' },
      Qa: { pins: { drain: [1312, 160], source: [1312, 192] }, line: () => 'd 1312 192 1312 160 2 default' },
      Qb: { pins: { drain: [1312, 304], source: [1312, 336] }, line: () => 'd 1312 336 1312 304 2 default' },
      Cout: { pins: { 1: [1440, 96], 2: [1440, 432] }, line: (q, c) => `c 1440 96 1440 432 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // NO drawn Vin branch on this one: with both legs replaced by ideal sources nothing is left for a
      // DC bus to feed, and re-anchoring the sources to a Vin+ rail (as psfb/clllc/dab do) measurably
      // slows this tank's start-up — it overshoots to ~1.33x design before settling. The leg sources
      // carry the bus voltage themselves (0..Vin against the gnd rail); see `drive` below.
      // (the Q1..Q4 leg columns and every gate-drive reference tie went with the FETs the ideal `drive`
      // replaced — with no FET to reference, each of those stubs ended on nothing)
      // primary tank rail: net1 → Cr1, Cr1|2(net3) crosses leg2 to Lr1, Lr1(net4) → T1.primary_start
      [272, 256, 336, 256], [400, 256, 608, 256], [720, 256, 800, 256],
      // net2 wrap: leg2 mid → T1.primary_end (routed clear of the tank rail)
      [480, 240, 768, 240], [768, 240, 768, 288], [768, 288, 800, 288],
      // ── secondary side (mirror) ──────────────────────────────────────────────────────────────
      // secondary tank: T1.secondary1_start(net5) → Lr2, Lr2|end(net6) crosses leg-c to Cr2, Cr2|2 → Rsense → leg-a
      [880, 256, 944, 256], [1056, 256, 1184, 256],
      // leg-c vertical: Qc source → net8 (= T1.secondary1_end) → Qd drain → … → gnd
      [1120, 192, 1120, 240], [1120, 240, 1120, 304], [1120, 336, 1120, 384], [1120, 384, 1120, 432],
      // net8 wrap: leg-c mid → T1.secondary1_end
      [1120, 240, 912, 240], [912, 240, 912, 288], [912, 288, 880, 288],
      // leg-a vertical: Qa source → net7 (leg mid) → Qb drain → … → gnd
      [1312, 192, 1312, 256], [1312, 256, 1312, 304], [1312, 336, 1312, 384], [1312, 384, 1312, 432],
      // (the secondary SR FETs are drawn as their equivalent diodes, so they carry no gate-drive
      // reference ties either)
      // Vout bus (net9): both high-side drains → Cout
      [1120, 96, 1120, 160], [1120, 96, 1312, 96], [1312, 96, 1312, 160], [1312, 96, 1440, 96],
      // ground rail (net10): spans both bridges' low-side sources + Cout bottom
      [176, 432, 272, 432], [272, 432, 480, 432], [480, 432, 1120, 432],
      [1120, 432, 1312, 432], [1312, 432, 1440, 432], [1440, 432, 1472, 432],
      // Rload tie
      [1440, 96, 1472, 96],
    ],
    synth: (c) => [
      // ground reference only (see the wires note: this layout draws no separate Vin branch)
      { line: 'g 176 432 176 448 0', posts: [[176, 432]] },
      // load across Vout + JS-API-readable vout node
      { line: `r 1472 96 1472 432 0 ${c.rload}`, tag: 'Rload', posts: [[1472, 96], [1472, 432]], attach: { '1472,96': ['Cout', '1'], '1472,432': ['Cout', '2'] } },
      { line: '207 1440 96 1488 96 0 vout', posts: [[1440, 96]] },
    ],
    // Ideal primary full-bridge drive (ABT#262): leg1 mid (272,256) and leg2 mid (480,240) each swing a
    // 0..Vin square at fsw against the gnd rail (…,432), antiphase (leg2 lags π) — the diagonal switching
    // a full bridge produces, so the series tank sees ±Vin. Resonant ⇒ Vout is set by the tank+turns at
    // fr. (Sign note as in llc: the drawn nodes actually swing 0..−Vin; Cr1/Cr2 block the DC.)
    drive: {
      fets: ['Q1', 'Q2', 'Q3', 'Q4'],
      sources: (c) => [
        { line: `v 272 256 272 432 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} 0 0.5`, posts: [[272, 256], [272, 432]], tag: 'Q1' },
        { line: `v 480 240 480 432 0 2 ${c.fVis} ${c.vin / 2} ${c.vin / 2} ${Math.PI} 0.5`, posts: [[480, 240], [480, 432]], tag: 'Q3' },
      ],
    },
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Qa', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Qa', 'voltage'], { magI: [720, 256, 800, 256], magVtag: 'Q1' }, ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q3', 'both'], ['Rload', 'voltage']],
      rectifier: [['Qa', 'both'], ['Qc', 'both'], ['Rload', 'voltage']],
      output:    [['Q1', 'voltage'], ['Qa', 'voltage'], ['Rload', 'both']],
    },
  },

  psfb: {
    // QA/QB (leg A) + QC/QD (leg C) → two ideal phase-shifted leg drives (ABT#262; the full-bridge FETs
    // don't converge). The phase between the legs — not duty — transfers power; see `drive` below.
    place: {
      Lr:      { pins: { primary_start: [504, 336], primary_end: [632, 336] }, line: (q, c) => `l 504 336 632 336 0 ${c.Lm} 0` },
      // 2-winding transformer (full-bridge / current-doubler) or 3-winding 406 (center-tapped, dual sec).
      T1: {
        pins: (q) => isCTr(q)
          ? { primary_start: [680, 304], primary_end: [680, 384],
              secondary1_start: [760, 304], secondary1_end: [760, 336],
              secondary2_start: [760, 352], secondary2_end: [760, 384] }
          : { primary_start: [680, 336], primary_end: [680, 368], secondary1_start: [760, 336], secondary1_end: [760, 368] },
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
          return isCTr(q)
            ? `406 680 304 760 304 0 ${c.L(q)} 0.999 1:${sec},${sec} 3 0 0 0`
            : `T 680 336 760 336 0 ${c.L(q)} ${sec} 0 0 0.999`
        },
      },
      Crc_pri: { optional: true, pins: { 1: [632, 336], 2: [632, 368] }, line: (q, c) => `c 632 336 632 368 0 ${c.C(q)} 0` },
      Rrc_pri: { optional: true, pins: { 1: [632, 368], 2: [632, 400] }, line: (q, c) => `r 632 368 632 400 0 ${c.R(q)}` },
      // Dr1/Dr2 RECTIFY (full-bridge & center-tapped) or FREEWHEEL (current-doubler, c.has('Lo2')).
      Dr1: { pins: (q, c) => c.has('Lo2') ? { anode: [800, 470], cathode: [800, 336] } : { anode: [824, 336], cathode: [824, 288] },
             line: (q, c) => c.has('Lo2') ? 'd 800 470 800 336 2 default' : 'd 824 336 824 288 2 default' },
      Dr2: { pins: (q, c) => c.has('Lo2') ? { anode: [880, 490], cathode: [880, 368] } : { anode: [920, 368], cathode: [920, 288] },
             line: (q, c) => c.has('Lo2') ? 'd 880 490 880 368 2 default' : 'd 920 368 920 288 2 default' },
      // Dr3/Dr4 (2nd diode leg) + Rbsa/Rbsb (secondary bleeds) exist ONLY in the fullBridge secondary.
      Dr3:  { optional: true, pins: { anode: [824, 528], cathode: [824, 416] }, line: () => 'd 824 528 824 416 2 default' },
      Dr4:  { optional: true, pins: { anode: [920, 528], cathode: [920, 448] }, line: () => 'd 920 528 920 448 2 default' },
      Rbsa: { optional: true, pins: { 1: [792, 336], 2: [792, 528] }, line: (q, c) => `r 792 336 792 528 0 ${c.R(q)}` },
      Rbsb: { optional: true, pins: { 1: [888, 368], 2: [888, 528] }, line: (q, c) => `r 888 368 888 528 0 ${c.R(q)}` },
      // current-doubler second inductor + balance resistor (Lout is the first, present in all variants).
      // Lo2 + Rlb (current-doubler only) climb the x=1048 lane and join Vout at LOUT'S OWN END post —
      // on x=1112 Rlb was drawn straight down Cout's body, and any approach along y=288 between 984 and
      // 1112 runs through Lout's coil.
      Lo2:  { optional: true, pins: { primary_start: [984, 400], primary_end: [1048, 400] }, line: (q, c) => `l 984 400 1048 400 0 ${c.L(q)} 0` },
      Rlb:  { optional: true, pins: { 1: [1048, 400], 2: [1048, 288] }, line: (q, c) => `r 1048 400 1048 288 0 ${c.R(q)}` },
      Lout: { pins: { primary_start: [984, 288], primary_end: [1048, 288] }, line: (q, c) => `l 984 288 1048 288 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [1112, 288], 2: [1112, 528] }, line: (q, c) => `c 1112 288 1112 528 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // ── common: primary full-bridge, phase-shift tank, low-side gnd, gnd-left, Vout→Rload ──
      // Vin+ rail feeds the top of BOTH leg drives (see `drive`): the ideal sources hang from it down
      // to the leg mids, so the rail is a real connection. The old QA/QB/QC/QD post stubs
      // (448/560 at y=144,176,256,288 and the 336→528 drops) are GONE — with the FETs replaced by the
      // ideal drive they connected nothing, so CircuitJS1 flagged them as bad connections and the
      // 336→528 drops were drawn straight through the drive-source symbol.
      [176, 112, 448, 112], [448, 112, 560, 112],
      [448, 208, 504, 208], [504, 208, 504, 336],
      [560, 208, 600, 208], [600, 208, 600, 400],
      [600, 400, 632, 400], [632, 400, 680, 400],
      // the return drop meets T1's primary_end where THAT variant's transformer puts it (368 on the
      // 2-winding T, 384 on the center-tapped 406) — one wire, never two stacked on the same column.
      { pts: [680, 400, 680, 368], not: ['Dr3'], needs: ['Lo2'] }, { pts: [680, 400, 680, 368], needs: ['Dr3'] },
      { pts: [680, 400, 680, 384], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      [632, 336, 680, 336],                                   // Lr end → T1 primary_start junction
      [176, 528, 448, 528], [448, 528, 560, 528],
      [1048, 288, 1112, 288], [1112, 288, 1176, 288],         // Lout end → Cout|1 (Vout) → Rload
      // rectified rail → Lout: rectifying variants only (full-bridge & center-tapped).
      { pts: [824, 288, 920, 288], not: ['Lo2'] }, { pts: [920, 288, 984, 288], not: ['Lo2'] },
      // ── full-bridge (needs Dr3): secondary legs → 4-diode bridge + bleeds; gnd rail through Dr3/Dr4 ──
      { pts: [760, 336, 792, 336], needs: ['Dr3'] }, { pts: [792, 336, 824, 336], needs: ['Dr3'] }, { pts: [824, 336, 824, 416], needs: ['Dr3'] },
      { pts: [760, 368, 888, 368], needs: ['Dr3'] }, { pts: [888, 368, 920, 368], needs: ['Dr3'] }, { pts: [920, 368, 920, 448], needs: ['Dr3'] },
      { pts: [560, 528, 792, 528], needs: ['Dr3'] }, { pts: [792, 528, 824, 528], needs: ['Dr3'] }, { pts: [824, 528, 888, 528], needs: ['Dr3'] },
      { pts: [888, 528, 920, 528], needs: ['Dr3'] }, { pts: [920, 528, 1112, 528], needs: ['Dr3'] }, { pts: [1112, 528, 1176, 528], needs: ['Dr3'] },
      // ── center-tapped (Dr1, no Dr3/Lo2): 406 primary bridges; outer ends → Dr1/Dr2 anodes; tap → gnd ──
      { pts: [680, 304, 680, 336], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [760, 304, 792, 304], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [792, 304, 792, 336], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [792, 336, 824, 336], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },   // reach Dr1's anode sideways, not through its body
      { pts: [760, 384, 920, 384], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [920, 384, 920, 368], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [760, 336, 760, 352], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [760, 352, 700, 352], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [700, 352, 700, 528], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      { pts: [560, 528, 700, 528], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [700, 528, 1112, 528], needs: ['Dr1'], not: ['Dr3', 'Lo2'] }, { pts: [1112, 528, 1176, 528], needs: ['Dr1'], not: ['Dr3', 'Lo2'] },
      // ── current-doubler (needs Lo2): single-secondary T → Lout off leg A, Lo2 off leg B; Dr1/Dr2 freewheel ──
      { pts: [760, 336, 800, 336], needs: ['Lo2'] }, { pts: [800, 336, 984, 336], needs: ['Lo2'] }, { pts: [984, 336, 984, 288], needs: ['Lo2'] },
      { pts: [760, 368, 880, 368], needs: ['Lo2'] }, { pts: [880, 368, 984, 368], needs: ['Lo2'] }, { pts: [984, 368, 984, 400], needs: ['Lo2'] },
      { pts: [800, 470, 800, 528], needs: ['Lo2'] }, { pts: [880, 490, 880, 528], needs: ['Lo2'] },
      { pts: [560, 528, 800, 528], needs: ['Lo2'] }, { pts: [800, 528, 880, 528], needs: ['Lo2'] }, { pts: [880, 528, 1112, 528], needs: ['Lo2'] }, { pts: [1112, 528, 1176, 528], needs: ['Lo2'] },
    ],
    synth: (c) => [
      // Primary DC input (Vin bus → gnd). Both posts are real junctions: Vin− on the gnd rail, Vin+ on
      // the top rail that the two ideal leg drives hang from.
      { line: `v 176 528 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 528], [176, 112]], attach: { '176,528': ['Cout', '2'] } },
      { line: 'g 176 528 176 544 0', posts: [[176, 528]] },
      { line: `r 1176 288 1176 528 0 ${c.rload}`, tag: 'Rload', posts: [[1176, 288], [1176, 528]], attach: { '1176,288': ['Cout', '1'], '1176,528': ['Cout', '2'] } },
      { line: '207 1112 288 1160 288 0 vout', posts: [[1112, 288]] },
    ],
    // Ideal phase-shifted full-bridge drive (ABT#262): leg-A mid (448,208) and leg-C mid (560,208) are
    // each a 0..Vin square at fsw (50% duty); the phase, not duty, sets the tank volt-seconds.
    // Buck-derived, so Vout = Vin·(Ns/Np)·D_eff with D_eff = θ/π → θ = π·Vout·(Np/Ns)/Vin;
    // deriving θ from the design (vs a fixed guess) lands the output at design Vout. Replaces QA/QB/QC/QD.
    // Each source hangs from the Vin+ rail DOWN to its leg mid via legSrc, so both mids swing 0..+Vin
    // against gnd like real legs — and the Vin source is part of the circuit instead of a floating
    // decoration. (Referenced to gnd instead, the mids swung 0..−Vin and Vin+ hung on two dead stubs.)
    drive: {
      fets: ['QA', 'QB', 'QC', 'QD'],
      sources: (c) => {
        // Vout = Vin·(Ns/Np)·D_eff / rect, where rect=2 for the current-doubler (it halves the output
        // voltage to double the current) and 1 for full-bridge/center-tapped. So D_eff (=θ/π) scales by
        // `rect` to keep the output at design Vout across variants. Doubler ⇒ Lo2 present.
        const rect = c.has('Lo2') ? 2 : 1
        const theta = Math.min(Math.PI, Math.max(0.05, Math.PI * c.vout * c.nOut * rect / c.vin))
        return [
          { line: legSrc(c, 448, 208, 112, 0.5), posts: [[448, 208], [448, 112]], tag: 'QA' },
          { line: legSrc(c, 560, 208, 112, 0.5, theta), posts: [[560, 208], [560, 112]], tag: 'QC' },
        ]
      },
    },
    scopeSets: {
      overview:  [['QA', 'voltage'], ['Dr1', 'voltage'], ['Rload', 'voltage']],
      // Lout is a real inductor (own current+voltage 'both'); the transformer PRIMARY current is read from
      // the Lr→T1 wire (CircuitJS1 transformers report no device current), overlaid with QA's node voltage.
      magnetic:  [['Lout', 'both'], { magI: [632, 336, 680, 336], magVtag: 'QA' }, ['Rload', 'voltage']],
      switch:    [['QA', 'both'], ['QC', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dr1', 'both'], ['Dr3', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  // Isolated CLLLC resonant converter — a FULL bridge on BOTH sides with a resonant tank each side. The
  // primary full bridge Q1(HS)/Q2(LS) (left leg) + Q3(HS)/Q4(LS) (right leg) drives, diagonally, a
  // primary tank Cr1→Lr1 in series with the T1 magnetizing/primary. The secondary is a synchronous-
  // rectifier full bridge QE(HS)/QF(LS) + QG(HS)/QH(LS) with its OWN resonant tank Lr2→Cr2 (+ a tiny
  // series sense resistor Rsense) between T1 secondary and the bridge midpoint, feeding Cout. The two
  // legs of each bridge share a diagonal gate net (Q1/Q4/QE/QH share net12; Q2/Q3/QF/QG share net13),
  // but every FET gets its OWN drive here: the four HIGH-side FETs (Q1,Q3,QE,QG) get FLOATING drives
  // referenced to their swinging source node; the four LOW-side FETs (Q2,Q4,QF,QH) are ground-ref.
  // Diagonal 1 (Q1,Q4,QE,QH) runs at duty; diagonal 2 (Q2,Q3,QF,QG) complementary (1−duty). The
  // SECONDARY SR four (QE–QH) are driven π out of phase (phaseShift = Math.PI) with their primary
  // diagonal — in phase they short the tank and collapse Vout (like cllc: ~0.4 V); π-shifted they
  // rectify to the full +Vout. The magnetics are placed on an overhead lane (y=64): the two resonant
  // branches never touch the bridge legs they pass over (falstad joins only at shared endpoints). ctx
  // picks the first magnetic (Lr1) as the timescale driver so ctx.n=1; every L uses c.L(q) and T1's
  // step-down ratio is read from its own turnsRatios. Vout ≈ Vin·Ns/Np ≈ +48 V at resonance (positive).
  clllc: {
    // ABT#262 (as cllc): primary Q1-Q4 → two antiphase ideal leg drives; secondary SR QE-QH → diode bridge.
    place: {
      // Primary tank on the overhead lane: net1 → Cr1 → Lr1 → T1.primary_start (net4). Seed Cr1 at 0.
      Cr1: { pins: { 1: [352, 64], 2: [448, 64] }, line: (q, c) => `c 352 64 448 64 0 ${c.C(q)} 0` },
      Lr1: { pins: { primary_start: [448, 64], primary_end: [544, 64] }, line: (q, c) => `l 448 64 544 64 0 ${c.L(q)} 0` },
      T1: {
        pins: { primary_start: [608, 192], primary_end: [608, 224], secondary1_start: [688, 192], secondary1_end: [688, 224] },
        line: (q, c) => `T 608 192 688 192 0 ${c.L(q)} ${1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)} 0 0 0.999`,
      },
      // Secondary tank on the overhead lane: T1.secondary1_start (net5) → Lr2 → Cr2 → Rsense → net8.
      Lr2: { pins: { primary_start: [688, 64], primary_end: [784, 64] }, line: (q, c) => `l 688 64 784 64 0 ${c.L(q)} 0` },
      Cr2: { pins: { 1: [784, 64], 2: [880, 64] }, line: (q, c) => `c 784 64 880 64 0 ${c.C(q)} 0` },
      Rsense: { pins: { 1: [880, 64], 2: [976, 64] }, line: (q, c) => `r 880 64 976 64 0 ${c.R(q)}` },
      // SECONDARY full bridge — SR FETs drawn as their rectifying diodes (near leg QG/QH → net9, far leg
      // QE/QF → net8; leg mids → Vout, gnd → leg mids). Pin names stay drain/source (CIAS nets).
      QG: { pins: { drain: [816, 144], source: [816, 176] }, line: () => 'd 816 176 816 144 2 default' },
      QH: { pins: { drain: [816, 256], source: [816, 288] }, line: () => 'd 816 288 816 256 2 default' },
      QE: { pins: { drain: [1008, 144], source: [1008, 176] }, line: () => 'd 1008 176 1008 144 2 default' },
      QF: { pins: { drain: [1008, 256], source: [1008, 288] }, line: () => 'd 1008 288 1008 256 2 default' },
      Cout: { pins: { 1: [1120, 112], 2: [1120, 400] }, line: (q, c) => `c 1120 112 1120 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // net0 (Vin+ bus): Vsource → the top of both ideal leg drives.
      [160, 112, 304, 112], [304, 112, 480, 112],
      // net1 (left mid): the ideal leg-1 drive → up to the overhead lane → Cr1.1.
      [304, 208, 352, 208], [352, 208, 352, 64],
      // net2 (right mid): the ideal leg-2 drive → across to T1 primary_end.
      [480, 208, 544, 208], [544, 208, 544, 224], [544, 224, 608, 224],
      // net4: Lr1 primary_end → down to T1 primary_start.
      [544, 64, 608, 64], [608, 64, 608, 192],
      // net5: T1 secondary1_start → up to Lr2 primary_start.
      [688, 192, 688, 64],
      // net8 (far mid): Rsense.2 → down to QE source / QF drain hub.
      [976, 64, 976, 208], [976, 208, 1008, 208], [1008, 176, 1008, 208], [1008, 208, 1008, 256],
      // net9 (near mid): QG source ─ QH drain ─ across to T1 secondary1_end.
      [816, 176, 816, 208], [816, 208, 816, 256], [816, 208, 752, 208], [752, 208, 752, 224], [752, 224, 688, 224],
      // net10 (Vout+ bus): QG drain ─ QE drain ─ Cout.1.
      [816, 144, 816, 112], [816, 112, 1008, 112], [1008, 112, 1008, 144], [1008, 112, 1120, 112],
      // net11 (common gnd rail): Vsource− ─ QH/QF sources ─ Cout.2. (Q2/Q4's source drops went with the
      // FETs the ideal `drive` replaced.)
      [160, 400, 304, 400], [304, 400, 480, 400], [480, 400, 816, 400],
      [816, 288, 816, 336], [816, 336, 816, 400], [816, 400, 1008, 400],
      [1008, 288, 1008, 336], [1008, 336, 1008, 400], [1008, 400, 1120, 400],
      // (no gate-drive reference ties: the primary FETs are replaced by the ideal `drive` and the
      // secondary SR FETs are drawn as their equivalent diodes — every one of those stubs ended on air)
      // Rload leads off the Vout bus.
      [1120, 112, 1200, 112], [1120, 400, 1200, 400],
    ],
    synth: (c) => [
      { line: `v 160 400 160 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[160, 400], [160, 112]], attach: { '160,400': ['Cout', '2'] } },
      { line: 'g 160 400 160 416 0', posts: [[160, 400]] },
      { line: `r 1200 112 1200 400 0 ${c.rload}`, tag: 'Rload', posts: [[1200, 112], [1200, 400]], attach: { '1200,112': ['Cout', '1'], '1200,400': ['Cout', '2'] } },
      { line: '207 1120 112 1168 112 0 vout', posts: [[1120, 112]] },
    ],
    // Ideal primary full-bridge drive (ABT#262): leg1 mid (304,208) phase 0, leg2 mid (480,208) antiphase
    // (π), 0..Vin at fsw, each hung off the Vin+ bus (…,112) via legSrc. The series tank sees ±Vin;
    // resonant ⇒ Vout set at fr.
    drive: {
      fets: ['Q1', 'Q2', 'Q3', 'Q4'],
      sources: (c) => [
        { line: legSrc(c, 304, 208, 112, 0.5), posts: [[304, 208], [304, 112]], tag: 'Q1' },
        { line: legSrc(c, 480, 208, 112, 0.5, Math.PI), posts: [[480, 208], [480, 112]], tag: 'Q3' },
      ],
    },
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['QE', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['QE', 'voltage'], { magI: [544, 64, 608, 64], magVtag: 'Q1' }, ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q3', 'both'], ['Rload', 'voltage']],
      rectifier: [['QE', 'both'], ['QG', 'both'], ['Rload', 'voltage']],
      output:    [['Q1', 'voltage'], ['QE', 'voltage'], ['Rload', 'both']],
    },
  },

  // Isolated Dual Active Bridge (DAB): a full bridge on the PRIMARY (leg A = QA/QB, leg C = QC/QD) drives
  // T1 through a series tank inductor Lr; a full
  // bridge on the SECONDARY (leg E = QE/QF, leg G = QG/QH) is the active/synchronous rectifier into Cout.
  // Primary & secondary share the SAME ground (net8), so one gnd rail spans the whole width. Each FET
  // carries a gate-bias divider Rbias*_hi/lo (bus→mid, mid→gnd — negligible current, geometry only). Body
  // diodes DA-DH and snubber caps Csn* are auto-added (NOT listed comps) — never placed. QA,QC,QE,QG are
  // HIGH-side (floating drives referenced to their own leg-mid); QB,QD,QF,QH are LOW-side (source=gnd,
  // ground-referenced). Each bridge's two legs run ANTI-phase (real ±Vin/±Vsec square-wave across the AC
  // port); the SECONDARY four are π out of phase from the primary so each SR FET conducts on the half-cycle
  // its body diode would (in phase they short the tank and collapse Vout, per the verified cllc note).
  // ctx picks the FIRST magnetic (Lr) as the timescale driver so ctx.n=1; the step-down ratio is read from
  // T1's OWN turnsRatios (like LLC/cllc/psfb). Vout ≈ Vin·Ns/Np (buck-type via the 8.33 ratio) ⇒ POSITIVE
  // ~48 V. No CIAS load resistor ⇒ synthesize Rload. (Falstad wires join ONLY at shared endpoints, so the
  // long net2/net6 return runs may cross a leg or bias lane mid-span without forming a node.)
  dab: {
    // ABT#262 (as cllc): primary QA-QD → two antiphase ideal leg drives; secondary SR QE-QH → diode bridge.
    // (A DAB's secondary FETs conduct exactly on their body-diode half-cycle here, so a diode is faithful.)
    place: {
      // Series tank inductor (net1 → net4) — a plain inductor, so c.L(q) (its own scaled L).
      Lr: { pins: { primary_start: [720, 208], primary_end: [784, 208] }, line: (q, c) => `l 720 208 784 208 0 ${c.L(q)} 0` },
      // Transformer: primary net4(start)→net2(end), secondary net5(start)→net6(end). Ratio from T1's own turnsRatios.
      T1: {
        pins: { primary_start: [784, 208], primary_end: [784, 240], secondary1_start: [848, 208], secondary1_end: [848, 240] },
        line: (q, c) => `T 784 208 848 208 0 ${c.Lm} ${1 / resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)} 0 0 0.999`,
      },
      // ── secondary full bridge — SR FETs drawn as their rectifying diodes (leg E → net5, leg G → net6;
      //    leg mids → Vout, gnd → leg mids). Pin names stay drain/source (CIAS nets). ──
      QE: { pins: { drain: [944, 144], source: [944, 176] }, line: () => 'd 944 176 944 144 2 default' },
      QF: { pins: { drain: [944, 256], source: [944, 288] }, line: () => 'd 944 288 944 256 2 default' },
      QG: { pins: { drain: [1136, 144], source: [1136, 176] }, line: () => 'd 1136 176 1136 144 2 default' },
      QH: { pins: { drain: [1136, 256], source: [1136, 288] }, line: () => 'd 1136 288 1136 256 2 default' },
      Cout: { pins: { 1: [1264, 112], 2: [1264, 400] }, line: (q, c) => `c 1264 112 1264 400 0 ${c.C(q)} ${c.vout}` },
      // ── gate-bias dividers (bus→mid, mid→gnd) — one dedicated x-lane per leg ──
      RbiasA_hi: { pins: { 1: [656, 112], 2: [656, 208] }, line: (q, c) => `r 656 112 656 208 0 ${c.R(q)}` },
      RbiasA_lo: { pins: { 1: [656, 208], 2: [656, 400] }, line: (q, c) => `r 656 208 656 400 0 ${c.R(q)}` },
      RbiasC_hi: { pins: { 1: [448, 112], 2: [448, 208] }, line: (q, c) => `r 448 112 448 208 0 ${c.R(q)}` },
      RbiasC_lo: { pins: { 1: [448, 208], 2: [448, 400] }, line: (q, c) => `r 448 208 448 400 0 ${c.R(q)}` },
      RbiasE_hi: { pins: { 1: [1008, 112], 2: [1008, 208] }, line: (q, c) => `r 1008 112 1008 208 0 ${c.R(q)}` },
      RbiasE_lo: { pins: { 1: [1008, 208], 2: [1008, 400] }, line: (q, c) => `r 1008 208 1008 400 0 ${c.R(q)}` },
      RbiasG_hi: { pins: { 1: [1200, 112], 2: [1200, 208] }, line: (q, c) => `r 1200 112 1200 208 0 ${c.R(q)}` },
      RbiasG_lo: { pins: { 1: [1200, 208], 2: [1200, 400] }, line: (q, c) => `r 1200 208 1200 400 0 ${c.R(q)}` },
    },
    wires: [
      // primary Vin bus (net0): Vin → QC drain → RbiasC_hi → QA drain → RbiasA_hi.
      [176, 112, 384, 112], [384, 112, 448, 112], [448, 112, 592, 112], [592, 112, 656, 112],
      // leg C (net2): the ideal drive at (384,208) → RbiasC divider mid, and down the short spine to the
      // T1 primary_end return. (The QC/QD spine + source drops went with the FETs the drive replaced.)
      [384, 208, 448, 208], [384, 208, 384, 240],
      // leg A (net1): the ideal drive at (592,208) → RbiasA mid → Lr primary_start.
      [592, 208, 656, 208], [656, 208, 720, 208],
      // net2 return: leg C mid (384,240) → T1 primary_end (784,240) (crosses leg A / lanes at interior points only).
      [384, 240, 784, 240],
      // secondary Vout bus (net7): QE drain → RbiasE_hi → QG drain → RbiasG_hi → Cout → Rload.
      [944, 112, 1008, 112], [1008, 112, 1136, 112], [1136, 112, 1200, 112], [1200, 112, 1264, 112], [1264, 112, 1328, 112],
      [944, 112, 944, 144], [1136, 112, 1136, 144],
      // leg E spine (net5): QE source → QF drain (split at 208).
      [944, 176, 944, 208], [944, 208, 944, 256],
      [848, 208, 944, 208], [944, 208, 1008, 208],            // T1 sec1_start → leg E mid → RbiasE mid
      [944, 288, 944, 336], [944, 336, 944, 400],             // QF source → gnd (split at 336 for QF drive)
      // leg G spine (net6): QG source → QH drain (split at 208/240).
      [1136, 176, 1136, 208], [1136, 208, 1136, 240], [1136, 240, 1136, 256],
      [1136, 208, 1200, 208],                                 // leg G mid → RbiasG mid
      [848, 240, 1136, 240],                                  // T1 sec1_end → leg G mid
      [1136, 288, 1136, 336], [1136, 336, 1136, 400],         // QH source → gnd (split at 336 for QH drive)
      // COMMON gnd rail (net8): spans primary & secondary; taps every leg source and bias-lo pin.
      [176, 400, 384, 400], [384, 400, 448, 400], [448, 400, 592, 400], [592, 400, 656, 400], [656, 400, 944, 400],
      [944, 400, 1008, 400], [1008, 400, 1136, 400], [1136, 400, 1200, 400], [1200, 400, 1264, 400], [1264, 400, 1328, 400],
      // (no gate-drive reference ties: the primary FETs are replaced by the ideal `drive`, the secondary
      // SR FETs are drawn as their equivalent diodes — none of those stubs reached a placed part)
    ],
    synth: (c) => [
      { line: `v 176 400 176 112 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 400], [176, 112]], attach: { '176,400': ['Cout', '2'] } },
      { line: 'g 176 400 176 416 0', posts: [[176, 400]] },
      { line: `r 1328 112 1328 400 0 ${c.rload}`, tag: 'Rload', posts: [[1328, 112], [1328, 400]], attach: { '1328,112': ['Cout', '1'], '1328,400': ['Cout', '2'] } },
      { line: '207 1264 112 1312 112 0 vout', posts: [[1264, 112]] },
    ],
    // Ideal primary full-bridge drive (ABT#262): leg A mid (592,208) phase 0, leg C mid (384,208) antiphase
    // (π), 0..Vin at fsw, each hung off the Vin+ bus (…,112) via legSrc. The series tank sees ±Vin;
    // secondary diode bridge rectifies to
    // Vout ≈ Vin·Ns/Np. (The DAB's phase-shift-controlled bidirectional flow degrades to a diode rectifier
    // in the visual sim — faithful for the default forward-power operating point.)
    drive: {
      fets: ['QA', 'QB', 'QC', 'QD'],
      sources: (c) => [
        { line: legSrc(c, 592, 208, 112, 0.5), posts: [[592, 208], [592, 112]], tag: 'QA' },
        { line: legSrc(c, 384, 208, 112, 0.5, Math.PI), posts: [[384, 208], [384, 112]], tag: 'QC' },
      ],
    },
    scopeSets: {
      overview:  [['QA', 'voltage'], ['QE', 'voltage'], ['Rload', 'voltage']],
      // T1 reports no device current ⇒ read the primary/tank current from the wire feeding Lr, overlaid with QA's node voltage.
      magnetic:  [['QE', 'voltage'], { magI: [656, 208, 720, 208], magVtag: 'QA' }, ['Rload', 'voltage']],
      switch:    [['QA', 'both'], ['QB', 'both'], ['Rload', 'voltage']],
      rectifier: [['QE', 'both'], ['QG', 'both'], ['Rload', 'voltage']],
      output:    [['QA', 'voltage'], ['QE', 'voltage'], ['Rload', 'both']],
    },
  },

  // Single-switch FORWARD converter — the first topology needing a 3-WINDING transformer, drawn with
  // CircuitJS1's Custom Transformer (dump type 406). T1 has: winding0 = primary (Q1 drives it from Vin),
  // winding1 = reset/demagnetizing winding (on the PRIMARY side, 1:1, returns magnetizing energy to Vin
  // through Ddemag each cycle), winding2 = power secondary (turns ratio 1.86 ⇒ step-down). The 406 line is
  // `406 x1 y1 x2 y1 flags baseInductance couplingCoef "p0,p1:s0" coilCount cur…`, where the description
  // encodes turns per coil (‘,’ separates coils, ‘:’ splits primary-side from secondary-side, sign = dot
  // polarity) and `baseInductance` is the 1-turn inductance (so primary turns=1 ⇒ base = ctx.Lm). The six
  // posts land, in order, at: primary_start (x1,y1) primary_end (x1,y1+32) secondary1_start (x1,y1+48)
  // secondary1_end (x1,y1+80) secondary2_start (x2,y1) secondary2_end (x2,y1+80) — measured live and mapped
  // to the CIAS pin names below. Reset winding wound in phase (+1) so its far end swings above Vin only on
  // the OFF interval (forward-biasing Ddemag → energy back to the bus); secondary in phase (+) so Dfwd
  // conducts during the ON interval. Q1 is HIGH-side (source = primary_start swings) ⇒ floating gate drive
  // referenced to its own source. Verified live: Vout ≈ Vin·D·Ns/Np = 48·0.5·(1/1.86) ≈ +12 V.
  forward: {
    place: {
      Q1: { pins: { gate: [432, 176], drain: [496, 160], source: [496, 192] }, line: () => 'f 432 176 496 176 32 1.5 50' },
      T1: {
        pins: {
          primary_start: [608, 192], primary_end: [608, 224],
          secondary1_start: [608, 240], secondary1_end: [608, 272],
          secondary2_start: [720, 192], secondary2_end: [720, 272],
        },
        // base inductance = ctx.Lm (primary turns = 1); demag turns from ratios[0] (1:1); secondary turns
        // = 1/ratios[1] (ratios[1] = Np/Ns). Secondary is wound in ANTI-phase (negative turns) so that with
        // CircuitJS1's post ordering (start post = non-dot end) Dfwd is forward-biased on the ON interval —
        // verified live: positive secondary → 0 V (Dfwd blocked), negative secondary → +11.8 V.
        line: (q, c) => {
          const demag = resolveDim(q.req.turnsRatios[0], `${q.ref} turnsRatios[0]`)
          const sec = 1 / resolveDim(q.req.turnsRatios[1], `${q.ref} turnsRatios[1]`)
          return `406 608 192 720 192 0 ${c.Lm} 0.999 1,${demag}:${-sec} 3 0 0 0`
        },
      },
      // Reset diode: anode = demag far end (secondary1_end / net2), cathode = Vin bus (net0). Returns the
      // magnetizing energy to the input during the OFF interval.
      Ddemag: { pins: { anode: [544, 272], cathode: [544, 96] }, line: () => 'd 544 272 544 96 2 default' },
      // Diode clamp on primary_start: holds it at -Vclamp while the reset winding's leakage takes the current over.
      Dclmp: { pins: { anode: [520, 288], cathode: [520, 192] }, line: () => 'd 520 288 520 192 2 default' },
      Cclmp: { pins: { 1: [520, 288], 2: [520, 400] }, line: (q, c) => `c 520 288 520 400 0 ${c.C(q)} ${-c.vin}` },
      Rclmp: { pins: { 1: [568, 288], 2: [568, 400] }, line: (q, c) => `r 568 288 568 400 0 ${c.R(q)}` },
      // Forward rectifier: anode = secondary2_start (shared coord, net3), cathode = rectified rail (net4).
      Dfwd: { pins: { anode: [720, 192], cathode: [848, 192] }, line: () => 'd 720 192 848 192 2 default' },
      // Freewheel diode: anode = gnd (net6), cathode = rectified rail (net4).
      Dfw: { pins: { anode: [848, 320], cathode: [848, 192] }, line: () => 'd 848 320 848 192 2 default' },
      Lout: { pins: { primary_start: [848, 192], primary_end: [976, 192] }, line: (q, c) => `l 848 192 976 192 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [976, 192], 2: [976, 400] }, line: (q, c) => `c 976 192 976 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // net0 (Vin+ bus): source top → Q1 drain, → Ddemag cathode.
      [176, 96, 496, 96], [496, 96, 496, 160], [496, 96, 544, 96],
      // net1: Q1 source → T1 primary_start.
      [496, 192, 520, 192], [520, 192, 608, 192],
      // clamp node: Dclmp anode, Cclmp, Rclmp.
      [520, 288, 568, 288],
      // net2: T1 secondary1_end (demag far end) → Ddemag anode.
      [544, 272, 608, 272],
      // net4: Dfwd cathode / Dfw cathode / Lout start all share (848,192) — Vout rail out at net5.
      [976, 192, 1040, 192],
      // net6 (gnd rail): primary_end + secondary1_start + secondary2_end + Dfw anode + Cout bottom.
      [608, 224, 608, 240],           // join primary_end ↔ secondary1_start (both gnd)
      [608, 240, 608, 400],           // down to the gnd rail
      [720, 272, 720, 400],           // secondary2_end → gnd rail
      [848, 320, 848, 400],           // Dfw anode → gnd rail
      [176, 400, 520, 400], [520, 400, 568, 400], [568, 400, 608, 400], [608, 400, 720, 400], [720, 400, 848, 400], [848, 400, 976, 400], [976, 400, 1040, 400],
    ],
    synth: (c) => [
      { line: `v 176 400 176 96 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 400], [176, 96]], attach: { '176,96': ['Q1', 'drain'], '176,400': ['Cout', '2'] } },
      { line: 'g 176 400 176 416 0', posts: [[176, 400]] },
      // Q1 high-side: floating gate drive referenced to its own source (primary_start node).
      { line: `v 432 240 432 176 0 2 ${c.fVis} 5 5 0 ${c.duty}`, posts: [[432, 240], [432, 176]], attach: { '432,176': ['Q1', 'gate'], '432,240': ['Q1', 'source'] } },
      { line: 'w 432 240 496 240 0', posts: [[432, 240], [496, 240]], wire: true },
      { line: 'w 496 240 496 192 0', posts: [[496, 240], [496, 192]], wire: true },
      { line: `r 1040 192 1040 400 0 ${c.rload}`, tag: 'Rload', posts: [[1040, 192], [1040, 400]], attach: { '1040,192': ['Cout', '1'], '1040,400': ['Cout', '2'] } },
      { line: '207 976 192 1024 192 0 vout', posts: [[976, 192]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Dfwd', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lout', 'both'], ['Dfwd', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Ddemag', 'voltage'], ['Rload', 'voltage']],
      rectifier: [['Dfwd', 'both'], ['Dfw', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  push_pull: {
    place: {
      // Both switches are LOW-side (source = gnd), drains up to the two outer primary ends.
      Q1: { pins: { gate: [356, 300], drain: [420, 284], source: [420, 316] }, line: () => 'f 356 300 420 300 32 1.5 50' },
      Q2: { pins: { gate: [228, 332], drain: [292, 316], source: [292, 348] }, line: () => 'f 228 332 292 332 32 1.5 50' },
      T1: {
        pins: {
          primary_start: [512, 160], primary_end: [512, 192],
          secondary1_start: [512, 208], secondary1_end: [512, 240],
          secondary2_start: [640, 160], secondary2_end: [640, 192],
          secondary3_start: [640, 208], secondary3_end: [640, 240],
        },
        // base inductance = ctx.Lm (each primary half = 1 turn); each secondary half = 1/ratios[1]
        // turns (ratios[1] = Np/Ns ⇒ step-down). All four coils wound in phase (+) as a clean start.
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[1], `${q.ref} turnsRatios[1]`)
          return `406 512 160 640 160 0 ${c.Lm} 0.999 1,1:${sec},${sec} 4 0 0 0 0`
        },
      },
      // One diode clamp per switch, from its drain to Vin+: they take the energy of the leakage between the halves.
      Dclmp1: { pins: { anode: [376, 160], cathode: [376, 112] }, line: () => 'd 376 160 376 112 2 default' },
      Cclmp1: { pins: { 1: [344, 112], 2: [344, 208] }, line: (q, c) => `c 344 112 344 208 0 ${c.C(q)} ${c.vin}` },
      Rclmp1: { pins: { 1: [312, 112], 2: [312, 208] }, line: (q, c) => `r 312 112 312 208 0 ${c.R(q)}` },
      Dclmp2: { pins: { anode: [260, 240], cathode: [260, 288] }, line: () => 'd 260 240 260 288 2 default' },
      Cclmp2: { pins: { 1: [228, 288], 2: [228, 208] }, line: (q, c) => `c 228 288 228 208 0 ${c.C(q)} ${c.vin}` },
      Rclmp2: { pins: { 1: [200, 288], 2: [200, 208] }, line: (q, c) => `r 200 288 200 208 0 ${c.R(q)}` },
      // Center-tapped full-wave rectifier: anodes at the outer secondary ends (n4/n5), cathodes join
      // the rectified rail (n6) → Lout → Cout.
      Dtop: { pins: { anode: [704, 160], cathode: [816, 160] }, line: () => 'd 704 160 816 160 2 default' },
      Dbot: { pins: { anode: [704, 240], cathode: [816, 240] }, line: () => 'd 704 240 816 240 2 default' },
      Lout: { pins: { primary_start: [816, 200], primary_end: [944, 200] }, line: (q, c) => `l 816 200 944 200 0 ${c.L(q)} 0` },
      Cout: { pins: { 1: [944, 200], 2: [944, 400] }, line: (q, c) => `c 944 200 944 400 0 ${c.C(q)} ${c.vout}` },
    },
    wires: [
      // primary: Vin+ into the center tap (n0); FET drains on the two outer ends.
      [176, 208, 200, 208], [200, 208, 228, 208], [228, 208, 312, 208], [312, 208, 344, 208], [344, 208, 512, 208], // Vin+ -> primary center tap (secondary1_start, n0)
      [512, 192, 512, 208],                                  // join the two center-tap posts (primary_end + secondary1_start, n0)
      [420, 160, 420, 284], [420, 160, 512, 160], [376, 160, 420, 160], // n1: Q1 drain -> primary_start
      [292, 240, 292, 316], [292, 240, 512, 240], [260, 240, 292, 240], // n2: Q2 drain -> secondary1_end
      [312, 112, 344, 112], [344, 112, 376, 112],            // clamp 1 node
      [200, 288, 228, 288], [228, 288, 260, 288],            // clamp 2 node
      [420, 316, 420, 400],                                  // Q1 source -> gnd
      [292, 348, 292, 400],                                  // Q2 source -> gnd
      // secondary: center-tapped full-wave rectifier into Lout/Cout.
      [640, 160, 704, 160],                                  // secondary2_start (n4) -> Dtop anode
      [640, 240, 704, 240],                                  // secondary3_end (n5) -> Dbot anode
      [816, 160, 816, 200], [816, 200, 816, 240],            // rectified rail n6 (Dtop cath / Lout start / Dbot cath)
      [944, 200, 1008, 200],                                 // Vout node n7 (Lout end == Cout|1) -> Rload
      [640, 192, 640, 208], [640, 208, 760, 208], [760, 208, 760, 400], // secondary center tap (n8) -> gnd
      // ground rail (n8), split at every tap.
      [176, 400, 228, 400], [228, 400, 292, 400], [292, 400, 356, 400], [356, 400, 420, 400],
      [420, 400, 760, 400], [760, 400, 944, 400], [944, 400, 1008, 400],
    ],
    synth: (c) => [
      // Vin feeds the primary center tap (n0); return is gnd (n8 = Cout|2).
      { line: `v 176 400 176 208 0 0 40 ${c.vin} 0 0 0.5`, posts: [[176, 400], [176, 208]], attach: { '176,208': ['T1', 'secondary1_start'], '176,400': ['Cout', '2'] } },
      { line: 'g 176 400 176 416 0', posts: [[176, 400]] },
      // Q1 / Q2 low-side, ground-referenced gate drives. Push-pull ⇒ 180° apart: Q2 phase = π. (Both in
      // phase energises the two half-primaries together — no alternating flux, not push-pull; anti-phase
      // is the correct, pedagogical waveform. Verified live: anti-phase → +11.4 V, alternating switch nodes.)
      { line: `v 356 400 356 300 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('Q1')}`, posts: [[356, 400], [356, 300]], attach: { '356,300': ['Q1', 'gate'], '356,400': ['Q1', 'source'] } },
      { line: `v 228 400 228 332 0 2 ${c.fVis} 5 5 ${Math.PI} ${c.dutyOf('Q2')}`, posts: [[228, 400], [228, 332]], attach: { '228,332': ['Q2', 'gate'], '228,400': ['Q2', 'source'] } },
      { line: `r 1008 200 1008 400 0 ${c.rload}`, tag: 'Rload', posts: [[1008, 200], [1008, 400]], attach: { '1008,200': ['Cout', '1'], '1008,400': ['Cout', '2'] } },
      { line: '207 944 200 992 200 0 vout', posts: [[944, 200]] },
    ],
    scopeSets: {
      overview:  [['Q1', 'voltage'], ['Dtop', 'voltage'], ['Rload', 'voltage']],
      magnetic:  [['Lout', 'both'], ['Dtop', 'voltage'], ['Rload', 'voltage']],
      switch:    [['Q1', 'both'], ['Q2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dtop', 'both'], ['Dbot', 'both'], ['Lout', 'current'], ['Rload', 'voltage']],
      output:    [['Lout', 'current'], ['Rload', 'both']],
    },
  },

  weinberg: {
    place: {
      L1: {
        pins: {
          primary_start: [384, 176], primary_end: [384, 208],
          secondary1_start: [464, 176], secondary1_end: [464, 208],
        },
        line: (q, c) => `406 384 176 464 176 0 ${c.L(q)} 0.999 1:1 2 0 0`,
      },
      T1: {
        pins: {
          primary_start: [640, 176], primary_end: [640, 208],
          secondary1_start: [640, 224], secondary1_end: [640, 256],
          secondary2_start: [768, 176], secondary2_end: [768, 208],
          secondary3_start: [768, 224], secondary3_end: [768, 256],
        },
        // base inductance = ctx.Lm (primary turns = 1); the two secondary coils have turns sec =
        // 1/ratios[1] (ratios[1] = Np/Ns). Primary halves are 1,1 (ratios[0] = 1). All-positive to start.
        line: (q, c) => {
          const sec = 1 / resolveDim(q.req.turnsRatios[1], `${q.ref} turnsRatios[1]`)
          return `406 640 176 768 176 0 ${c.Lm} 0.999 1,1:${sec},${sec} 4 0 0 0 0`
        },
      },
      // DC-resistance sense resistors from each L1 winding far end to a T1 primary center tap.
      Rdcra: { pins: { 1: [496, 208], 2: [592, 208] }, line: (q, c) => `r 496 208 592 208 0 ${c.R(q)}` },
      Rdcrb: { pins: { 1: [496, 272], 2: [592, 272] }, line: (q, c) => `r 496 272 592 272 0 ${c.R(q)}` },
      // Full-wave secondary rectifier: each diode anode shares its T1 secondary outer-end coord.
      Dpos: { pins: { anode: [768, 208], cathode: [896, 208] }, line: () => 'd 768 208 896 208 2 default' },
      Dneg: { pins: { anode: [768, 224], cathode: [896, 224] }, line: () => 'd 768 224 896 224 2 default' },
      Cout: { pins: { 1: [960, 208], 2: [960, 400] }, line: (q, c) => `c 960 208 960 400 0 ${c.C(q)} ${c.vout}` },
      // Low-side push-pull switches: drain up to a T1 primary outer end, source down to the GND rail.
      S1: { pins: { gate: [336, 288], drain: [400, 272], source: [400, 304] }, line: () => 'f 336 288 400 288 32 1.5 50' },
      S2: { pins: { gate: [704, 336], drain: [640, 320], source: [640, 352] }, line: () => 'f 704 336 640 336 32 1.5 50' },
    },
    wires: [
      // n0 (Vin tap): L1 primary_start ↔ secondary1_start, fed by Vin at (256,176).
      [256, 176, 384, 176], [384, 176, 464, 176],
      // n1: L1 primary_end → Rdcra|1 (detour below y=208 to skip L1 secondary1_end's post).
      [384, 208, 384, 240], [384, 240, 496, 240], [496, 240, 496, 208],
      // n7: Rdcra|2 → T1 primary_end.
      [592, 208, 640, 208],
      // n2: L1 secondary1_end → Rdcrb|1.
      [464, 208, 464, 272], [464, 272, 496, 272],
      // n8: Rdcrb|2 → T1 secondary1_start.
      [592, 272, 592, 224], [592, 224, 640, 224],
      // n9: T1 primary_start (top) routed up-and-over to S1 drain.
      [640, 176, 640, 120], [640, 120, 400, 120], [400, 120, 400, 272],
      // n10: T1 secondary1_end (bottom) → S2 drain.
      [640, 256, 640, 320],
      // n15 (Vout): Dpos|cathode ↔ Dneg|cathode ↔ Cout|1 ↔ Rload.
      [896, 208, 896, 224], [896, 208, 960, 208], [960, 208, 1088, 208],
      // n16 (GND): switch sources, secondary center tap (both T1 GND ends), down to the GND rail.
      [400, 304, 400, 400],           // S1 source → rail
      [640, 352, 640, 400],           // S2 source → rail
      [768, 256, 768, 400],           // T1 secondary3_end (center tap) → rail
      [768, 176, 816, 176], [816, 176, 816, 400], // T1 secondary2_start (center tap) around to rail
      // GND rail (endpoints at every tap x so each lands on a node).
      [256, 400, 336, 400], [336, 400, 400, 400], [400, 400, 640, 400], [640, 400, 704, 400],
      [704, 400, 768, 400], [768, 400, 816, 400], [816, 400, 960, 400], [960, 400, 1088, 400],
    ],
    synth: (c) => [
      { line: `v 256 400 256 176 0 0 40 ${c.vin} 0 0 0.5`, posts: [[256, 400], [256, 176]], attach: { '256,176': ['L1', 'primary_start'], '256,400': ['Cout', '2'] } },
      { line: 'g 256 400 256 416 0', posts: [[256, 400]] },
      // Low-side push-pull gate drives, ground-referenced, 180° apart (S2 phase = π).
      { line: `v 336 400 336 288 0 2 ${c.fVis} 5 5 0 ${c.dutyOf('S1')}`, posts: [[336, 400], [336, 288]], attach: { '336,288': ['S1', 'gate'], '336,400': ['Cout', '2'] } },
      { line: `v 704 400 704 336 0 2 ${c.fVis} 5 5 ${Math.PI} ${c.dutyOf('S2')}`, posts: [[704, 400], [704, 336]], attach: { '704,336': ['S2', 'gate'], '704,400': ['Cout', '2'] } },
      { line: `r 1088 208 1088 400 0 ${c.rload}`, tag: 'Rload', posts: [[1088, 208], [1088, 400]], attach: { '1088,208': ['Cout', '1'], '1088,400': ['Cout', '2'] } },
      { line: '207 960 208 1008 208 0 vout', posts: [[960, 208]] },
    ],
    scopeSets: {
      overview:  [['S1', 'voltage'], ['Dpos', 'voltage'], ['Rload', 'voltage']],
      // Both magnetics are 406 custom transformers (no device current) ⇒ read L1's input current from the
      // Vin-tap wire in series with it, overlaid with S1's switch-node voltage.
      magnetic:  [{ magI: [256, 176, 384, 176], magVtag: 'S1' }, ['Dpos', 'voltage'], ['Rload', 'voltage']],
      switch:    [['S1', 'both'], ['S2', 'both'], ['Rload', 'voltage']],
      rectifier: [['Dpos', 'both'], ['Dneg', 'both'], ['Rload', 'voltage']],
      output:    [['S1', 'voltage'], ['Rload', 'both']],
    },
  },
}

// config.levels > 2 replaces the buck / boost cell with the flying-capacitor stack (ABT #1439).
for (const [id, boost] of [['buck', false], ['boost', true]]) {
  const plain = LAYOUTS[id]
  LAYOUTS[id] = (tas) => (fcmlPairs(tas) > 0 ? fcmlVisual(tas, boost) : plain)
}

export function hasVisualSim(topoId) { return topoId in LAYOUTS }

// Build the circuitjs1 circuit text + URL for a solved TAS. Throws (loudly, with the reason) on
// anything the layout cannot faithfully represent — never draws an approximation silently.
export function falstadExport(topoId, tas, scopeSet = 'overview') {
  // A layout may be a function of the TAS, for a circuit whose wiring (not just its values) follows a knob.
  const layoutSpec = LAYOUTS[topoId]
  if (!layoutSpec) throw new Error(`no visual-sim layout for topology '${topoId}' yet`)
  const layout = typeof layoutSpec === 'function' ? layoutSpec(tas) : layoutSpec

  const dr = tas?.inputs?.designRequirements
  if (!dr) throw new Error('TAS has no inputs.designRequirements')
  const vin = resolveDim(dr.inputVoltage, 'inputVoltage')
  const outs = dr.outputs ?? []
  if (outs.length !== 1) throw new Error(`visual sim supports a single output for now (design has ${outs.length})`)
  const vout = resolveDim(outs[0].voltage, 'output voltage')
  const pout = tas.inputs?.operatingPoints?.[0]?.outputs?.[0]?.power
  if (typeof pout !== 'number') throw new Error('TAS has no operatingPoints[0].outputs[0].power')
  const stim = (tas.simulation?.stimulus ?? [])[0]
  if (stim?.waveform?.type !== 'pwm') throw new Error('TAS has no pwm stimulus (gate drive unknown)')
  const fsw = stim.waveform.frequency
  if (typeof fsw !== 'number' || typeof stim.waveform.dutyCycle !== 'number') throw new Error('pwm stimulus lacks frequency/dutyCycle')
  // What a pwm drive's switch conducts. TAS pwmWaveform reads [phase, phase + dutyCycle) as the COMMANDED interval,
  // whose turn-on edge is delayed by deadTime (TasAssembler pwm_card): the switch conducts dutyCycle - deadTime*f
  // from phase + deadTime*f*360. A drive without deadTime states none; a held switch (dutyCycle 0 / 1) has no edge.
  const conduction = (w) => {
    const dead = w.deadTime ?? 0
    if (typeof dead !== 'number' || dead < 0) throw new Error(`pwm stimulus has an invalid deadTime (${dead})`)
    const phase = w.phase ?? 0
    if (dead === 0 || w.dutyCycle <= 0 || w.dutyCycle >= 1) return { duty: w.dutyCycle, phase }
    const deadFrac = dead * w.frequency
    if (deadFrac >= w.dutyCycle) throw new Error(`pwm stimulus deadTime ${dead} s leaves no on-time`)
    let p = (phase + deadFrac * 360) % 360
    if (p < 0) p += 360
    if (360 - p <= 1e-9 * 360) p = 0   // a phase of -deadTime*f*360 cancels the dead time up to rounding
    return { duty: w.dutyCycle - deadFrac, phase: p }
  }
  const duty = conduction(stim.waveform).duty
  // Per-switch duty map: a multi-switch bridge drives each FET off its OWN stimulus duty, not stim[0]'s.
  const dutyByComp = new Map(), phaseByComp = new Map()
  for (const s of tas.simulation?.stimulus ?? []) {
    if (s?.waveform?.type !== 'pwm') continue
    if (typeof s.waveform.dutyCycle !== 'number') continue
    const c = conduction(s.waveform)
    dutyByComp.set(s.component, c.duty)
    phaseByComp.set(s.component, c.phase)
  }

  // CIAS components (the same set the ngspice deck instantiates)
  const comps = new Map(ciasComponents(tas).map((x) => [x.ref, x]))
  // The main magnetic drives the time-scale: a transformer (turnsRatios present) or a plain inductor.
  const mag = [...comps.values()].find((c) => c.data?.magnetic !== undefined)
  if (!mag) throw new Error('TAS has no magnetic component')
  const ratios = mag.req.turnsRatios ?? []
  const n = ratios.length ? resolveDim(ratios[0], `${mag.ref} turnsRatios[0]`) : 1 // Np/Ns; falstad ratio is Ns/Np
  const Lreq = mag.req.magnetizingInductance ?? mag.req.inductance
  if (Lreq === undefined) throw new Error(`${mag.ref} has no magnetizingInductance/inductance`)
  const k = fsw / VISUAL_HZ // similarity transform: fsw/k, L*k, C*k -> identical waveforms, stretched in time
  // The isolation transformer's step-down ratio (Np/Ns). In resonant/bridge topologies the timescale
  // driver `mag` is a bare inductor (Lr, no turnsRatios), so the transformer is a SEPARATE magnetic —
  // find the one that carries turnsRatios. A `drive` uses this to derive the phase/level for design Vout.
  const xfmr = [...comps.values()].find((x) => x.data?.magnetic !== undefined && (x.req.turnsRatios?.length ?? 0) > 0)
  const nOut = xfmr ? resolveDim(xfmr.req.turnsRatios[0], `${xfmr.ref} turnsRatios[0]`) : n

  const ctx = {
    vin, vout, n, nOut, duty, fVis: VISUAL_HZ, rload: vout * vout / pout,
    Lm: resolveDim(Lreq, `${mag.ref} inductance`) * k,
    C: (q) => resolveDim(q.req.capacitance, `${q.ref} capacitance`) * k,
    R: (q) => resolveDim(q.req.resistance, `${q.ref} resistance`),
    // A specific magnetic's own (time-scaled) inductance — for topologies with a SECOND inductor
    // (an output choke, a coupled winding) that shouldn't reuse the main magnetic's Lm.
    L: (q) => resolveDim(q.req.magnetizingInductance ?? q.req.inductance, `${q.ref} inductance`) * k,
    // A specific switch's own PWM duty (from tas.simulation.stimulus); falls back to stim[0]'s duty.
    dutyOf: (ref) => (dutyByComp.has(ref) ? dutyByComp.get(ref) : duty),
    // A switch's PWM delay as CircuitJS1's square-wave phase shift (radians): its square is high while
    // (2π·f·t + φ) mod 2π < 2π·duty, so a pulse that starts `phase` degrees into the period needs
    // φ = 2π·(1 − phase/360).
    phaseShiftOf: (ref) => {
      if (!phaseByComp.has(ref)) throw new Error(`no pwm stimulus for '${ref}'`)
      const p = phaseByComp.get(ref)
      return p === 0 ? 0 : 2 * Math.PI * (1 - p / 360)
    },
    // Is a component present in THIS design? Lets a `place` entry pick its pins/orientation by variant
    // (e.g. an LLC diode D1 rectifies to Vout in center-tapped but freewheels to gnd in current-doubler,
    // distinguished by whether the doubler inductor Lo1 is present).
    has: (ref) => comps.has(ref),
  }

  // ── emit elements: every CIAS power component must have a placement (loud gap otherwise) ──────
  const elements = [] // { line, tag?, posts: [[x,y],...] }
  const pinCoord = new Map() // "ref|pin" -> "x,y"
  // ABT#262: a layout may declare a `drive` — an IDEAL square-wave source that stands in for a FET
  // bridge CircuitJS1 can't converge (see the drive-emit block below). Its FETs are "consumed": they
  // skip placement here and their gate drives skip below, since the source already sets the node.
  const drive = layout.drive
  const driven = new Set(drive?.fets ?? [])
  const placed = []               // CIAS refs this drawing actually instantiates (equivalence check)
  for (const [ref, q] of comps) {
    if (driven.has(ref)) continue // represented by the layout's ideal drive source, not a MOSFET
    const p = layout.place[ref]
    if (!p) throw new Error(`no placement for component '${ref}' in the ${topoId} visual layout`)
    // A component whose pin SET depends on the design (e.g. an LLC transformer with one secondary in
    // the full-bridge variant vs a center-tapped pair in the center-tapped variant) may declare `pins`
    // as a function of (q, ctx); a static object is the common case.
    const pins = typeof p.pins === 'function' ? p.pins(q, ctx) : p.pins
    for (const [pin, xy] of Object.entries(pins)) pinCoord.set(`${ref}|${pin}`, String(xy))
    elements.push({ line: p.line(q, ctx), tag: ref, posts: Object.values(pins) })
    placed.push(ref)
    for (const w of p.wires ?? []) elements.push({ line: `w ${w.join(' ')} 0`, posts: [[w[0], w[1]], [w[2], w[3]]], wire: true })
  }
  for (const [ref, p] of Object.entries(layout.place)) {
    if (!comps.has(ref) && !p.optional) throw new Error(`layout places '${ref}' but the TAS has no such component`)
  }
  // Mutually-exclusive optional groups (e.g. freewheel = diode D1 XOR synchronous FET Q2): assert
  // EXACTLY one is present, so a malformed design with neither (no freewheel path) or both (two
  // devices in parallel) throws loudly rather than silently exporting a broken circuit.
  for (const group of layout.oneOf ?? []) {
    const n = group.filter((r) => comps.has(r)).length
    if (n !== 1) throw new Error(`${topoId} visual layout expects exactly one of {${group.join(', ')}}, found ${n}`)
  }
  // Wires and synth glyphs may be gated on component presence via `needs` (variant-specific parts —
  // an SR FET, a clamp, a resonant cap — draw only when the design actually contains them).
  // present(): all `needs` refs exist AND no `not` ref exists. `not` lets variants that share a
  // component (e.g. D1 in both center-tapped and current-doubler) gate on the DISTINGUISHING part.
  const present = (needs, not) =>
    (needs ?? []).every((r) => comps.has(r)) && !(not ?? []).some((r) => comps.has(r))
  for (const w of layout.wires) {
    const pts = Array.isArray(w) ? w : w.pts
    if (!Array.isArray(w) && !present(w.needs, w.not)) continue
    elements.push({ line: `w ${pts.join(' ')} 0`, posts: [[pts[0], pts[1]], [pts[2], pts[3]]], wire: true })
  }
  // ABT#262: CircuitJS1's `f` MOSFET cannot converge in a totem-pole half-/full-bridge — the high-side
  // N-channel is a floating-source follower, so the nonlinear Newton solve fails at t=0 and the WHOLE
  // sim freezes with "Convergence failed" (the pre-charged Cout=vout only makes it LOOK alive). Proven
  // by bisection: strip the FETs and drive the switch node with an IDEAL square-wave source (0..Vin at
  // fsw — exactly what the bridge produces) and the tank + rectifier converge and settle to design Vout.
  // So resonant/bridge layouts declare a `drive`; the ideal source(s) replace the FETs (drive.fets),
  // which skipped placement above and skip their gate drives below.
  if (drive) for (const s of drive.sources(ctx)) elements.push(s)
  const attachChecks = [] // [coordKey, "ref|pin"] — synthesized posts that must land on a CIAS net
  for (const s of layout.synth(ctx)) {
    if (!present(s.needs, s.not)) continue
    // skip the gate drives of FETs consumed by an ideal `drive` (the source already sets their node)
    if (s.attach && Object.values(s.attach).some(([ref, pin]) => pin === 'gate' && driven.has(ref))) continue
    elements.push(s)
    for (const [coord, [ref, pin]] of Object.entries(s.attach ?? {})) attachChecks.push([coord, `${ref}|${pin}`])
  }

  // ── verify the drawn wiring against the flattened CIAS nets (same nets ngspice simulates) ─────
  const par = new Map()
  const find = (x) => { if (!par.has(x)) par.set(x, x); while (par.get(x) !== x) { par.set(x, par.get(par.get(x))); x = par.get(x) } return x }
  for (const e of elements) {
    for (const p of e.posts) find(String(p))
    if (e.wire) par.set(find(String(e.posts[0])), find(String(e.posts[1]))) // only wires (and shared coords) join nodes
  }
  const pinNet = flattenNets(tas)
  // Both declared returns collapse to the simulator's single ground (see referenceNets in cias.js):
  // CircuitJS1 has one ground symbol, so a layout drawing primary earth and the isolated secondary
  // return on one rail is drawing the reference the simulation needs, not a short between two nodes.
  const REF = referenceNets(tas)
  const canon = (n) => (REF.has(n) ? '@simulator-ground' : n)
  const netRoot = new Map() // CIAS net id -> falstad node root
  const rootNet = new Map() // falstad node root -> CIAS net id (short check)
  for (const [key, coord] of pinCoord) {
    // Gate pins are CONTROL signals, not power nets — excluded from the connectivity check (as in the
    // SVG checker). A CIAS gate net is often shared across a high-side + low-side switch that physically
    // need SEPARATE drives (floating vs ground); enforcing it would false-flag a "split net".
    if (key.endsWith('|gate')) continue
    const net = canon(pinNet.get(key))
    if (pinNet.get(key) === undefined) throw new Error(`CIAS has no net for pin ${key}`)
    const root = find(coord)
    if (netRoot.has(net) && netRoot.get(net) !== root) throw new Error(`net '${net}' is split in the drawing at ${key}`)
    if (rootNet.has(root) && rootNet.get(root) !== net) throw new Error(`drawing shorts nets '${rootNet.get(root)}' and '${net}' at ${key}`)
    netRoot.set(net, root); rootNet.set(root, net)
  }
  for (const [coord, key] of attachChecks) {
    if (key.endsWith('|gate')) continue // gate drives aren't connectivity-verified (control signal)
    if (find(coord) !== netRoot.get(canon(pinNet.get(key)))) throw new Error(`synthesized element at (${coord}) missed the net of ${key}`)
  }

  // ── drawing hygiene: no post left hanging, no element drawn over a wire ───────────────────────
  // The net check above proves the drawn wiring MATCHES the CIAS netlist; it says nothing about how the
  // drawing LOOKS. Two artifacts slip past it and both are visible to the user in CircuitJS1:
  //   • a post touched by exactly one element — a stub going nowhere. CircuitJS1 draws it as a red dot
  //     and counts it in its own "N bad connections" readout. Every one so far was a leftover from a
  //     layout edit (e.g. the FET-post wiring left behind when a bridge became an ideal `drive`).
  //   • two collinear spans overlapping — a wire drawn straight through an element's symbol, so the part
  //     reads as shorted out.
  // Both are layout bugs, so throw with the exact coordinates instead of exporting a misleading picture.
  const postCount = new Map()
  for (const e of elements) for (const p of e.posts) postCount.set(String(p), (postCount.get(String(p)) ?? 0) + 1)
  const flaws = [...postCount].filter(([, n]) => n === 1).map(([c]) => `dangling post (${c})`)
  // Only 2-post elements are drawn as a straight line between their posts; a transformer's posts (T/406)
  // are winding terminals with no line between them, so they are not spans.
  const spans = elements
    .filter((e) => e.posts.length === 2)
    .map((e) => ({ e, a: e.posts[0], b: e.posts[1] }))
    .filter((s) => s.a[0] === s.b[0] || s.a[1] === s.b[1])
  for (let i = 0; i < spans.length; i++) for (let j = i + 1; j < spans.length; j++) {
    const [s, t] = [spans[i], spans[j]]
    const vert = s.a[0] === s.b[0] && t.a[0] === t.b[0] && s.a[0] === t.a[0]
    const horz = s.a[1] === s.b[1] && t.a[1] === t.b[1] && s.a[1] === t.a[1]
    if (!vert && !horz) continue
    const ax = vert ? 1 : 0
    const lo = Math.max(Math.min(s.a[ax], s.b[ax]), Math.min(t.a[ax], t.b[ax]))
    const hi = Math.min(Math.max(s.a[ax], s.b[ax]), Math.max(t.a[ax], t.b[ax]))
    if (hi > lo) flaws.push(`overlap: "${s.e.line.slice(0, 24)}…" over "${t.e.line.slice(0, 24)}…" (${vert ? 'x' : 'y'}=${s.a[ax ? 0 : 1]}, ${lo}..${hi})`)
  }
  if (flaws.length) throw new Error(`${topoId} visual layout draws a broken picture: ${flaws.join('; ')}`)

  // ── assemble: header, elements, scopes ─────────────────────────────────────────────────────────
  const vrange = Math.ceil(Math.max(5, vin, vout, vin + n * vout))
  const ts = 1 / (VISUAL_HZ * 500)
  const lines = [`$ 1 ${ts} 1.7 50 ${vrange} 50`, ...elements.map((e) => e.line)]
  // Scopes: the chosen scope set. Entries are either
  //   ['tag', 'voltage'|'current'|'both']  — plot an element (by tag), or
  //   { magI:[x1,y1,x2,y2], magVtag:'tag' } — the magnetic panel: CURRENT read from the wire in series
  //     with the winding (CircuitJS1 transformers report no device current) OVERLAID with the voltage of
  //     a reference element (the switch node). Skip any whose target isn't in this variant.
  // CircuitJS1 `o` format: o <elm> <speed> <value> <flags> <scaleV> <scaleA> <position> <plotCount> [<elm> <val> …]
  //   value: 0=voltage 3=current;  flags: 4096 FLAG_PLOTS | 8192 maxScale | (1 showI | 2 showV)
  const F = 4096 | 8192
  const wireIdx = (pts) => elements.findIndex((e) => e.wire && e.line === `w ${pts.join(' ')} 0`)
  const scopeList = layout.scopeSets?.[scopeSet] ?? layout.scopeSets?.overview ?? layout.scopes ?? []
  let slot = 0
  for (const sc of scopeList) {
    if (Array.isArray(sc)) {
      const [tag, kind] = sc
      const idx = elements.findIndex((e) => e.tag === tag)
      if (idx < 0) continue
      if (kind === 'both') lines.push(`o ${idx} 64 0 ${F | 1 | 2} ${vrange} 1 ${slot++} 2 ${idx} 3`)
      else { const isI = kind === 'current'; lines.push(`o ${idx} 64 ${isI ? 3 : 0} ${F | (isI ? 1 : 2)} ${vrange} 1 ${slot++} 1`) }
    } else if (sc.magI) {
      const wi = wireIdx(sc.magI)
      const vi = elements.findIndex((e) => e.tag === sc.magVtag)
      if (wi < 0 || vi < 0) continue
      lines.push(`o ${wi} 64 3 ${F | 1 | 2} ${vrange} 1 ${slot++} 2 ${vi} 0`) // primary current + node voltage
    }
  }
  const text = lines.join('\n')
  return {
    text,
    url: `${CIRCUITJS_BASE}?${khColorQuery}&cct=${encodeURIComponent(text)}`,
    fsw, fVis: VISUAL_HZ, scale: k, vin, vout,
    // Which CIAS components this drawing instantiates, and which it deliberately does NOT (the FET
    // bridges an ideal `drive` stands in for). scripts/checkEquivalence.mjs asserts placed ∪ consumed
    // covers the CIAS exactly, so a part can never quietly vanish from the simulated picture.
    components: { placed, consumed: [...driven] },
  }
}
