// CIAS-driven schematic generator — the ONLY schematic generator. The power-path drawing is assembled
// from the TAS's inline CIAS bricks, the same structure the ngspice deck and the falstad visual sim are
// generated from, so all three views share one source of truth. WHICH components appear (e.g. the QRM
// resonant cap), their VALUES/labels and the net TRUTH come from CIAS; only the GEOMETRY (grid
// coordinates — CIAS carries none) is declared per topology, below.
//
// Every render is verified against the flattened CIAS netlist by schematicCheck.js and THROWS on drift,
// never drawing something unverified. That now includes rule G, which identifies the passive-only nodes
// (a snubber midpoint, a tank's Cr–Lr join) that no MOSFET/diode/port anchors — the blind spot this file
// used to warn about.
//
// Authoring a layout:
//   • `place[ref].draw(bom)` positions each CIAS component; the symbol registers its own terminals.
//   • a wire is `{ from: 'Q1.drain', to: 'T1.p1', via: [[x, y]] }` — ENDS NAME TERMINALS, so a wire
//     cannot land short of the part it connects to; a bare [x, y] is a rail corner. Diagonals throw.
//   • `needs: [refs]` gates a wire on the components it belongs to, so an absent part takes its wiring
//     with it; a whole layout may be a FUNCTION of the present refs when the drawing changes shape.
//   • junction dots are DERIVED from the finished wiring, never listed.
//   • `synth(bom, present)` draws the non-CIAS glyphs the TAS assembler implies: source, load, earth,
//     ports, gate-drive flags and the controller blocks.
import { symbols as S, withPinRecording } from './schematics.js'
import { ciasComponents } from './cias.js'
import { TOPOLOGIES } from './topologies.js'
import { extractBom } from './bom.js'
import { checkSchematic, wireGraph } from './schematicCheck.js'
import { parseEmiFilterCias, emiFilterBom } from './emiFilter.js'

const { svg, wire, dot, mosfetV, mosfetH, diode, indH, indV, capV, capH, resV, resH, xfmr, xfmr3, xfmr4, cmcRails, srcDC, srcAC, gnd, isoGnd, loadR, port, sig, ctrlIC, icBox, txt } = S

// wire(...pts) helper takes a flat point list; our layout stores polylines as flat arrays.
const poly = (pts) => wire(...pts)

// ── layout primitives ───────────────────────────────────────────────────────
// A wire is authored as `{ from: 'Q1.drain', to: 'T1.p1', via: [[x, y], …] }`: its ENDS are terminal
// names, resolved against the coordinates the symbols themselves registered while drawing, and only the
// corners in between are typed. That removes the defect class hand-typed endpoints kept producing —
// acf's transformer secondary sat 5 px from the wire that was supposed to reach it, and passed every
// check for as long as the tolerance was 8 px. Here the wire cannot miss: it IS the terminal.
// `{ pts: [...] }` is still accepted for a run between two bare coordinates (a rail corner, a port).
const resolveRoute = (topologyId, w, at) => {
  const raw = w.pts ? [...w.pts] : [...at(w.from), ...(w.via ?? []).flat(), ...at(w.to)]
  // A via that lands exactly on the terminal it leads to would leave a zero-length segment behind.
  const pts = []
  for (let i = 0; i < raw.length; i += 2)
    if (pts.length < 2 || raw[i] !== pts[pts.length - 2] || raw[i + 1] !== pts[pts.length - 1]) pts.push(raw[i], raw[i + 1])
  for (let i = 2; i < pts.length; i += 2) {
    // Every segment must be axis-aligned: the netlist checker, the label rules and the visual-sim
    // exporter all assume orthogonal routing, and a stray diagonal would be invisible to all three.
    if (pts[i] !== pts[i - 2] && pts[i + 1] !== pts[i - 1])
      throw new Error(`ciasSchematic '${topologyId}': wire ${w.from ?? '?'}→${w.to ?? '?'} has a diagonal segment ` +
                      `(${pts[i - 2]},${pts[i - 1]})→(${pts[i]},${pts[i + 1]}) — add a via to turn the corner`)
  }
  // Two terminals that coincide (parts butting together) leave a single point behind: that is not a
  // wire, and emitting it drew a path with no segments — which then attracted a junction dot.
  return pts.length >= 4 ? pts : null
}

// Junction dots are DERIVED, not listed. A dot means "three or more conductors meet here", so it is a
// property of the finished wiring rather than something to remember to add: the T-DOT rule in
// auditSchematics.mjs looks for exactly this, and the FALSE-DOT rule rejects one at a pure crossing.
// Counted per point: a polyline END contributes one conductor, an interior CORNER two (its two
// segments), a segment passing THROUGH two, and a component terminal one — its own lead.
// Every drawn wire is counted, not just the routed ones, because a symbol may draw its own run to a
// rail (loadR does), and that run joins the node exactly like any other.
const deriveDots = (svgParts, terminals) => {
  const key = (x, y) => `${x},${y}`
  const count = new Map()
  const bump = (k, n) => count.set(k, (count.get(k) ?? 0) + n)
  const polys = [...svgParts.matchAll(/<path class="sch-wire" d="([^"]+)"/g)]
    .map((m) => [...m[1].matchAll(/[ML]\s*(-?[\d.]+)\s+(-?[\d.]+)/g)].map((z) => [+z[1], +z[2]]))
  const segs = []
  for (const n of polys) {
    for (let i = 1; i < n.length; i++) segs.push([n[i - 1], n[i]])
    n.forEach((pt, i) => bump(key(pt[0], pt[1]), i === 0 || i === n.length - 1 ? 1 : 2))
  }
  for (const t of terminals) bump(key(t.x, t.y), 1)
  for (const k of [...count.keys()]) {
    const [x, y] = k.split(',').map(Number)
    for (const [a, b] of segs) {
      const inside = (a[0] === b[0] && x === a[0] && y > Math.min(a[1], b[1]) && y < Math.max(a[1], b[1])) ||
                     (a[1] === b[1] && y === a[1] && x > Math.min(a[0], b[0]) && x < Math.max(a[0], b[0]))
      if (inside) bump(k, 2)
    }
  }
  return [...count].filter(([, n]) => n >= 3).map(([k]) => k.split(',').map(Number))
}

// ── composable layout fragments ─────────────────────────────────────────────
// The bridge families share their secondaries (full-bridge, centre-tapped, current-doubler) and their
// output tail. Expressed as fragments — { place, wires, synth } merged into a parent — one description
// serves every topology that uses it, and a layout may be a FUNCTION of the present CIAS refs, so the
// drawing follows the netlist rather than a variant string: if the design carries Dr3 it is a full
// bridge, if it carries a second choke it is a current doubler.
const merge = (...frags) => ({
  place: Object.assign({}, ...frags.map((f) => f.place ?? {})),
  wires: frags.flatMap((f) => f.wires ?? []),
  // Lazy: a fragment's glyphs must be DRAWN inside the recording pass, or the terminals they register
  // (a VOUT port, the isolated return) are recorded before recording starts and no wire can name them.
  synthEls: (b) => frags.flatMap((f) => (f.synthEls ? f.synthEls(b) : [])),
})

// Current-sense filter of the closed-loop PFC / Vienna current loops (Kirchhoff CurrentSenseFilter.hpp): four
// analog blocks per sensed shunt, built from the same summer/integrator blocks as the rest of the control law
// and drawn the same way, as icBoxes on net-label flags. For the shunt between control ports `ref` and
// `sense`: Fsub forms the shunt voltage V(ref) − V(sense) = iL·Rsense; Ferr and Fint close a first-order
// low-pass on it (y' = (shunt − y)/τ); Fout hands the control law V(ref) − y, which stands in for V(sense).
// Pin labels are the net names the engine gives those connections (<sense>_shunt / _ferr / _fshunt /
// _filtered, shortened to _sh / _e / _shf / _f), so the law block that read `sense` now reads `<sense>_f`.
// Returned as a fragment row at height y, columns from x0 every dx (200: room for two pin labels such as nla_sh | nla_shf
// between neighbouring boxes; 155 made them overlap).
const senseFilterRow = (ref, sense, y, x0 = 150, dx = 200) => ({
  place: {
    [`Fsub_${sense}`]: { draw: (b) => icBox(`Fsub_${sense}`, b, x0, y, 60, 56, [ref, sense], [`${sense}_sh`], '−') },
    [`Ferr_${sense}`]: { draw: (b) => icBox(`Ferr_${sense}`, b, x0 + dx, y, 60, 56, [`${sense}_sh`, `${sense}_shf`], [`${sense}_e`], '−') },
    [`Fint_${sense}`]: { draw: (b) => icBox(`Fint_${sense}`, b, x0 + 2 * dx, y, 60, 56, [`${sense}_e`], [`${sense}_shf`], '∫/τ') },
    [`Fout_${sense}`]: { draw: (b) => icBox(`Fout_${sense}`, b, x0 + 3 * dx, y, 60, 56, [ref, `${sense}_shf`], [`${sense}_f`], '−') },
  },
})
// The control law reads the filtered sense net when the design carries the filter (every current build
// does); a TAS from before the filter still draws with the raw sense net.
const sensed = (present, sense) => (present.has(`Fsub_${sense}`) ? `${sense}_f` : sense)

// Output tail: optional choke, Cout, the load, the VOUT port and the isolated return.
// loadGap: Cout-to-load spacing — wider where Cout's value string is long (an HV design's "24.7 nF").
const outTailFrag = (x0, yTop, retY, lout, loadGap = 74) => {
  const px = lout ? x0 + 80 : x0
  const cX = px + 44, lX = cX + loadGap, pX = lX + 54, cY = (yTop + retY) / 2
  return {
    retX: lX,
    coutX: cX,
    place: {
      ...(lout ? { [lout]: { draw: (b) => indH(lout, b, x0 + 40, yTop) } } : {}),
      Cout: { draw: (b) => capV('Cout', b, cX, cY) },
    },
    wires: [
      ...(lout ? [{ from: [x0, yTop], to: `${lout}.p0` }, { from: `${lout}.p1`, to: '@port.VOUT', via: [[pX, yTop]] }]
               : [{ from: [x0, yTop], to: '@port.VOUT', via: [[pX, yTop]] }]),
      { from: 'Cout.p0', to: [cX, yTop] },
      { from: 'Cout.p1', to: [cX, retY] },
    ],
    synthEls: () => [loadR(lX, cY, yTop, retY), port(pX, yTop, 'VOUT'), isoGnd(cX, retY)],
  }
}

// Centre-tapped secondary: one diode per winding half into a shared output node, centre tap = return.
const secCTFrag = (tx, ty, h, o) => {
  const yT = ty - h / 2, yB = ty + h / 2, aT = yT - 18, aB = yB + 18, retY = yB + 90
  const dX = tx + 100, jX = tx + 180
  const tail = outTailFrag(jX, aT, retY, o.lout)
  return merge({
    place: {
      [o.d1]: { draw: (b) => diode(o.d1, b, dX, aT, 'right') },
      [o.d2]: { draw: (b) => diode(o.d2, b, dX, aB, 'right', 'below') },
    },
    wires: [
      { from: 'T1.s0', to: `${o.d1}.anode`, via: [[tx + 10, aT]] },
      { from: `${o.d1}.cathode`, to: [jX, aT] },
      { from: 'T1.s1', to: `${o.d2}.anode`, via: [[tx + 10, aB]] },
      { from: `${o.d2}.cathode`, to: [jX, aT], via: [[jX, aB]] },
      { from: 'T1.sct', to: [tail.retX, retY], via: [[tx + 35, ty], [tx + 35, retY]] },
    ],
  }, tail)
}

// Full-bridge secondary: four diodes in two legs; sec_b wraps under the bridge to the far leg. o.gap moves the bridge
// right (room for a part across the winding, the LCC's Cp); o.loadGap is passed to the tail.
const secFBFrag = (tx, ty, h, o) => {
  const ds = o.diodes
  const yM = ty, yP = ty - h / 2 - 30, yN = ty + h / 2 + 90
  const xA = tx + 90 + (o.gap ?? 0), xB = tx + 160 + (o.gap ?? 0)
  const tail = outTailFrag(xB, yP, yN, o.lout, o.loadGap)
  const wrapX = Math.min(xB + 44, tail.coutX - 22)
  return merge({
    place: {
      [ds[0]]: { draw: (b) => diode(ds[0], b, xA, (yP + yM) / 2, 'up', 'left', true) },
      [ds[1]]: { draw: (b) => diode(ds[1], b, xA, (yN + yM) / 2, 'up', 'left', true) },
      [ds[2]]: { draw: (b) => diode(ds[2], b, xB, (yP + yM) / 2, 'up', 'right', true) },
      // ds[3] labels LEFT: on the right it lands on the sec_b wrap lane wherever that lane falls (llc/src
      // put it at 802, straight through "DL2"), and nudging it back off the lane printed it on its own body.
      [ds[3]]: { draw: (b) => diode(ds[3], b, xB, (yN + yM) / 2, 'up', 'left', true) },
    },
    wires: [
      // sec_a leaves the winding sideways at its END and only then drops to the mid-node: turning down at
      // tx+10 put the drop on the coil's own axis, drawn straight through its turns.
      { from: 'T1.s0', to: [xA, yM], via: [[tx + 30, yM - h / 2], [tx + 30, yM]] },
      // sec_b wraps under the bridge and climbs a lane that must stay CLEAR of Cout's column: with no
      // output inductor in the tail (llc/src) xB+44 lands exactly on it.
      { from: 'T1.s1', to: [xB, yM], via: [[tx + 40, ty + h / 2], [tx + 40, yN + 34], [wrapX, yN + 34], [wrapX, yM]] },
      { from: `${ds[0]}.anode`, to: [xA, yM] },
      { from: `${ds[0]}.cathode`, to: [xA, yP] },
      { from: `${ds[1]}.anode`, to: [xA, yN] },
      { from: `${ds[1]}.cathode`, to: [xA, yM] },
      { from: `${ds[2]}.anode`, to: [xB, yM] },
      { from: `${ds[2]}.cathode`, to: [xB, yP] },
      { from: `${ds[3]}.anode`, to: [xB, yN] },
      { from: `${ds[3]}.cathode`, to: [xB, yM] },
      { from: [xA, yP], to: [xB, yP] },
      { from: [xA, yN], to: [tail.retX, yN] },
    ],
  }, tail)
}

// Current doubler: one winding, two chokes, two catch diodes into a shared return.
const secCDFrag = (tx, ty, h, o) => {
  const yT = ty - h / 2, yB = ty + h / 2, retY = yB + 90, voX = tx + 190
  const tail = outTailFrag(voX, yT, retY, null)
  // The two catch diodes get their OWN columns between the winding terminals and the chokes, 60 px
  // apart so a two-character refdes fits between them, with their bodies parked in the lane below yB.
  const dX1 = tx + 35, dX2 = tx + 95, dY = (yB + retY) / 2, loX = tx + 135
  return merge({
    place: {
      [o.lo1]: { draw: (b) => indH(o.lo1, b, loX, yT) },
      [o.lo2]: { draw: (b) => indH(o.lo2, b, loX, yB) },
      // 'left': right of it only ~31 px separate the label from Cout's column, so wider values crossed
      // it. Lifted 20 px as well: at the choke spacing this fragment now uses, Lo2's ref sits at the
      // same height, and a wide value string (Rlb is a milli/micro-ohm loop breaker, so its text grows
      // and shrinks a lot across design points) reached it at five of the nine sweep points.
      Rlb: { draw: (b) => resV('Rlb', b, voX, ty, 'left', 0, -20) },
      [o.d1]: { draw: (b) => diode(o.d1, b, dX1, dY, 'up', 'right', true) },
      [o.d2]: { draw: (b) => diode(o.d2, b, dX2, dY, 'up', 'right', true) },
    },
    wires: [
      { from: 'T1.s0', to: `${o.lo1}.p0`, via: [[tx + 10, yT]] },
      { from: `${o.lo1}.p1`, to: [voX, yT] },
      { from: 'T1.s1', to: `${o.lo2}.p0`, via: [[tx + 10, yB]] },
      { from: `${o.lo2}.p1`, to: [voX, yB] },
      // Rlb: series loop-breaker between Lo2's output and the vout node — a real BOM row, so it is
      // drawn in its electrical position
      { from: 'Rlb.p0', to: [voX, yT] },
      { from: 'Rlb.p1', to: [voX, yB] },
      { from: `${o.d1}.cathode`, to: [dX1, yT] },
      { from: `${o.d1}.anode`, to: [dX1, retY] },
      { from: `${o.d2}.cathode`, to: [dX2, yB] },
      { from: `${o.d2}.anode`, to: [dX2, retY] },
      { from: [dX1, retY], to: [tail.retX, retY] },
    ],
  }, tail)
}

// Which secondary a design HAS, read off its CIAS refs rather than a variant string.
const secondaryFrag = (present, tx, ty, h, refs) =>
  present.has(refs.fb?.[1] ?? '') ? secFBFrag(tx, ty, h, { diodes: refs.fb, lout: refs.lout })
  : present.has(refs.lo2 ?? '') ? secCDFrag(tx, ty, h, { d1: refs.d1, d2: refs.d2, lo1: refs.lo1 ?? refs.lout, lo2: refs.lo2 })
  : secCTFrag(tx, ty, h, { d1: refs.d1, d2: refs.d2, lout: refs.lout })

// Half-bridge + split-bus front end shared by LLC and SRC: VIN, the split caps with their balancing
// bleeders, and the Q1/Q2 half bridge whose midpoint is the switch node.
const halfBridgeSplitBusFrag = (top, gy) => {
  const mid = (top + gy) / 2, hiY = (top + mid) / 2, loY = (mid + gy) / 2
  return {
    sw: [300, mid], msplit: 170, mid,
    place: {
      Chi: { draw: (b) => capV('Chi', b, 120, hiY, 'left') },
      Clo: { draw: (b) => capV('Clo', b, 120, loY, 'left') },
      Rbal_hi: { draw: (b) => resV('Rbal_hi', b, 170, hiY, 'right') },
      // Labelled on the right like Rbal_hi. It used to be nudged 26 px LEFT to dodge the tank lane,
      // which printed the name and the value through its own zigzag; the lane moved instead.
      Rbal_lo: { draw: (b) => resV('Rbal_lo', b, 170, loY, 'right') },
      Q1: { draw: (b) => mosfetV('Q1', b, 300, mid - 65, 'right', true) },
      Q2: { draw: (b) => mosfetV('Q2', b, 300, mid + 55, 'right', true) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[50, top], [300, top]] },     // top rail (caps + bleeders tap it)
      { from: '@src.p1', to: 'Q2.source', via: [[50, gy], [300, gy]] },      // bottom rail
      { from: 'Chi.p0', to: [120, top] },
      { from: 'Chi.p1', to: [120, mid] },
      { from: 'Clo.p0', to: [120, mid] },
      { from: 'Clo.p1', to: [120, gy] },
      { from: 'Rbal_hi.p0', to: [170, top] },
      { from: 'Rbal_hi.p1', to: [170, mid] },
      { from: 'Rbal_lo.p0', to: [170, mid] },
      { from: 'Rbal_lo.p1', to: [170, gy] },
      { from: [120, mid], to: [170, mid] },                                  // split-bus midpoint rail
      { from: 'Q1.source', to: 'Q2.drain' },                                 // switch node
    ],
    synthEls: () => [srcDC(50, mid + 5), gnd(50, gy), sig(274, mid - 65, 'g1'), sig(274, mid + 55, 'g2')],
  }
}

// LLC and SRC differ only in the tank they carry (LLC's magnetising inductance vs SRC's bare series
// pair), which is a VALUE difference, not a drawing one — so they share this layout.
const resonantHalfBridge = (present) => {
  const top = 70, gy = 300, tx = 620, ty = 185, h = 80
  const hb = halfBridgeSplitBusFrag(top, gy)
  const [swx, swy] = hb.sw
  const sec = secondaryFrag(present, tx, ty, h,
    { fb: ['DH1', 'DL1', 'DH2', 'DL2'], d1: 'D1', d2: 'D2', lo1: 'Lo1', lo2: 'Lo2' })
  const frag = merge(hb, {
    place: {
      Cr: { draw: (b) => capH('Cr', b, 380, swy) },
      Lr: { draw: (b) => indH('Lr', b, 480, swy) },
      T1: { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('DL1') || present.has('Lo2') ? undefined : 'right', labelDx: -44 }) },
    },
    wires: [
      { from: [swx, swy], to: 'Cr.p0' },                                     // resonant tank, one clear lane
      { from: 'Cr.p1', to: 'Lr.p0' },
      { from: 'Lr.p1', to: 'T1.p0', via: [[540, swy], [540, ty - h / 2]] },
      // The primary return climbs at x=240, not 220: at 220 it ran up the only clear lane Rbal_lo's
      // label had, which is what pushed that label back onto its own resistor.
      { from: 'T1.p1', to: [hb.msplit, swy], via: [[tx - 10, 335], [240, 335], [240, swy]] },
    ],
  }, sec)
  return {
    size: [1060, 380],
    place: frag.place,
    wires: frag.wires,
    synth: (b) => [...frag.synthEls(b), ctrlIC(b, 130, 350, ['g1', 'g2'])],
  }
}



// Synchronous-rectifier output bridge shared by CLLC and CLLLC: four FETs, Cout, load, VOUT port and
// the isolated return.
const srBridgeOutFrag = (nx, ny, ny2, refs) => {
  const yP = 80, yN = 300, cx = nx + 300, lx = cx + 100
  const xA = nx + 80, xB = nx + 190
  return {
    place: {
      // xA at ny+26 / xB at ny2+26: the tank nodes land ON the source / drain pins. At 130 / 250 the
      // secondary return met refs[3]'s drain lead INSIDE its circle (a fourth terminal, to the eye).
      [refs[0]]: { draw: (b) => mosfetV(refs[0], b, xA, ny - 26, 'right', true) },
      [refs[1]]: { draw: (b) => mosfetV(refs[1], b, xA, 250, 'right', true) },
      [refs[2]]: { draw: (b) => mosfetV(refs[2], b, xB, 130, 'right', true) },
      [refs[3]]: { draw: (b) => mosfetV(refs[3], b, xB, ny2 + 26, 'right', true) },
      Cout: { draw: (b) => capV('Cout', b, cx, 190) },
    },
    wires: [
      { from: [nx, ny], to: [xA, ny] },
      // drops at nx itself: at nx+30 it ran down through refs[1]'s gate flag
      { from: [nx, ny2], to: [xB, ny2], via: [[nx, 330], [xB + 48, 330], [xB + 48, ny2]] },
      { from: `${refs[0]}.drain`, to: [xA, yP] },
      { from: `${refs[1]}.drain`, to: `${refs[0]}.source` },
      { from: `${refs[1]}.source`, to: [xA, yN] },
      { from: `${refs[2]}.drain`, to: [xB, yP] },
      { from: `${refs[2]}.source`, to: `${refs[3]}.drain` },
      { from: `${refs[3]}.source`, to: [xB, yN] },
      { from: [xA, yP], to: '@port.VOUT', via: [[lx + 60, yP]] },            // VOUT+ rail spans the bridge
      { from: [xA, yN], to: [lx, yN] },
      { from: 'Cout.p0', to: [cx, yP] },
      { from: 'Cout.p1', to: [cx, yN] },
    ],
    synthEls: () => [loadR(lx, 190, yP, yN), port(lx + 60, yP, 'VOUT'), isoGnd(nx + 140, yN)],
  }
}

// CLLC and CLLLC share every coordinate (and, since 8acee60, the SR current-sense shunt + SR controller).
// Whether the secondary tank carries the SR current-sense shunt is read off the CIAS (Rsense present), not
// off the topology name: since 8acee60 the CLLC receiving bridge also rectifies on the sensed tank-current
// sign, and a layout keyed on the name kept drawing CLLC without its shunt and SR controller (ABT #1563).
const cllcLike = (present, srRefs) => {
  const hasSense = present.has('Rsense')
  const sr = srBridgeOutFrag(540, 150, 240, srRefs)
  const flags = hasSense ? ['gA', 'gB'] : ['sa', 'sb', 'sc', 'sd']
  const frag = merge({
    place: {
      Q1: { draw: (b) => mosfetV('Q1', b, 150, 128, 'right', true) },
      Q2: { draw: (b) => mosfetV('Q2', b, 150, 250, 'right', true) },
      Q3: { draw: (b) => mosfetV('Q3', b, 280, 128, 'right', true) },
      Q4: { draw: (b) => mosfetV('Q4', b, 280, 250, 'right', true) },
      Cr1: { draw: (b) => capH('Cr1', b, 190, 205) },
      Lr1: { draw: (b) => indH('Lr1', b, 238, 205) },
      // centred and raised: offset right, T1's own label sat nearer Lr2 than T1
      T1: { draw: (b) => xfmr('T1', b, 340, 195, { h: 90, labelDy: -46 }) },
      Lr2: { draw: (b) => indH('Lr2', b, 408, 150) },
      ...(hasSense
        // The two parts butt together, so their label blocks did too: "Cr2 Rsense" over one value pair
        // read as one part. Pushed apart by 26 px, each value sits under its own name.
        ? { Cr2: { draw: (b) => capH('Cr2', b, 470, 150, 'above', -12) },
            Rsense: { draw: (b) => resH('Rsense', b, 510, 150, 'above', 14) } }
        : { Cr2: { draw: (b) => capH('Cr2', b, 486, 150) } }),
    },
    wires: [
      { from: '@src.p0', to: [280, 80], via: [[60, 80]] },                   // rails span exactly both legs
      { from: '@src.p1', to: [280, 320], via: [[60, 320]] },
      { from: 'Q1.drain', to: [150, 80] },
      { from: 'Q1.source', to: 'Q2.drain' },                                 // node_a
      { from: 'Q2.source', to: [150, 320] },
      { from: 'Q3.drain', to: [280, 80] },
      // ONE unbroken leg-mid column (Q3.source → Q4.drain = node_b): drawn as two segments meeting at
      // y=205 it put a vertex exactly where the tank lane crosses, which reads as a junction.
      { from: 'Q3.source', to: 'Q4.drain' },
      { from: 'Q4.source', to: [280, 320] },
      // node_a → Cr1 → Lr1 → primary; the tank steps up to cross the leg column as a plain crossing
      { from: [150, 205], to: 'Cr1.p0' },
      // Cr1's right terminal and Lr1's left one are the SAME point (the parts butt together), so the
      // short stub gives the winding terminal a wire to touch — rule C requires one.
      { from: 'Lr1.p0', to: [202, 205] },
      { from: 'Lr1.p1', to: 'T1.p0', via: [[270, 205], [270, 175], [310, 175], [310, 150]] },
      { from: 'T1.p1', to: [280, 215], via: [[330, 265], [305, 265], [305, 215]] },
      // secondary tank into the SR bridge
      { from: 'T1.s0', to: 'Lr2.p0' },
      ...(hasSense
        ? [{ from: 'Lr2.p1', to: 'Cr2.p0' }, { from: 'Cr2.p1', to: 'Rsense.p0' }, { from: 'Rsense.p1', to: [540, 150] }]
        : [{ from: 'Lr2.p1', to: 'Cr2.p0' }, { from: 'Cr2.p1', to: [540, 150] }]),
      { from: 'T1.s1', to: [540, 240] },
    ],
    synthEls: (b) => [
      srcDC(60, 175), gnd(110, 320),
      sig(124, 128, 'g1'), sig(124, 250, 'g2'), sig(254, 128, 'g3'), sig(254, 250, 'g4'),
      sig(594, 124, flags[0]), sig(594, 250, flags[1], 'left', -12),
      ...(hasSense ? [sig(704, 130, 'gB'), sig(704, 266, 'gA'), sig(490, 150, 'sP', 'down'), sig(530, 150, 'sM', 'down'),
                      icBox('SR', b, 450, 390, 70, 64, ['sP', 'sM'], ['gA', 'gB'], 'SR CTRL'),
                      ctrlIC(b, 220, 380, ['g1', 'g2', 'g3', 'g4'])]
                   : [sig(704, 130, flags[2]), sig(704, 266, flags[3]),
                      icBox('U1', b, 220, 380, 64, 80, ['g1', 'g2', 'g3', 'g4'], flags, 'PWM')]),
    ],
  }, sr)
  return { size: [1040, 430], place: frag.place, wires: frag.wires, synth: (b) => frag.synthEls(b) }
}

// Which side the active-clamp flyback's clamp leg is on, from the netlist (not the form): Cc's pin 1 sits on
// the input rail (high-side: Cc to Vin, Qc to the drain) or on the switch node (low-side: Cc to the drain,
// Qc to GND).
// Which side the LCC's parallel capacitor is on, from the netlist: Cp pin 1 on the secondary (sec_a) or on the
// primary (pri_top).
function lccParallelSide(tas) {
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'lccCell')
  const net = (st?.circuit?.connections ?? []).find((c) => c.endpoints.some((e) => e.component === 'Cp' && e.pin === '1'))
  if (net?.name === 'sec_a') return 'secondary'
  if (net?.name === 'pri_top') return 'primary'
  throw new Error(`lcc: cannot tell the parallel capacitor's side (Cp pin 1 on net '${net?.name}')`)
}

// LCC: the bridge (split-bus half bridge, or psfb's two legs), the tank Lr → Cs into the primary, Cp across the
// primary (left of T1) or the secondary (between the winding ends), a full-bridge rectifier and the capacitive tail.
function lccSchematic(present, side, full) {
  const tx = full ? 480 : 600, ty = full ? 195 : 205, h = 90
  const cpSec = side === 'secondary'
  // A secondary Cp stands between the winding and the bridge, from the sec_a lane (y = ty) down to sec_b's wrap lane.
  const sec = secFBFrag(tx, ty, h, { diodes: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], gap: cpSec ? 80 : 0, loadGap: 90 })
  const cp = cpSec
    ? { Cp: { draw: (b) => capV('Cp', b, tx + 65, ty + 50, 'right') } }
    : { Cp: { draw: (b) => capV('Cp', b, full ? 400 : 500, full ? 185 : 280, 'right') } }
  const cpWires = cpSec
    ? [{ from: 'Cp.p0', to: [tx + 65, ty] }, { from: 'Cp.p1', to: [tx + 65, ty + h / 2 + 124] }]
    : full
      ? [{ from: 'Cp.p0', to: [400, 150] }, { from: 'Cp.p1', to: [400, 210] }]
      : [{ from: 'Cp.p0', to: [500, 200] }, { from: 'Cp.p1', to: [500, 365] }]
  if (full) {
    return {
      size: [1160, 430],
      place: {
        Q1: { draw: (b) => mosfetV('Q1', b, 130, 128, 'right', true) },
        Q2: { draw: (b) => mosfetV('Q2', b, 130, 246, 'right', true) },
        Q3: { draw: (b) => mosfetV('Q3', b, 280, 128, 'right', true) },
        Q4: { draw: (b) => mosfetV('Q4', b, 280, 246, 'right', true) },
        Lr: { draw: (b) => indH('Lr', b, 210, 200) },
        Cs: { draw: (b) => capH('Cs', b, 350, 150) },
        T1: { draw: (b) => xfmr('T1', b, tx, ty, { h, labelDy: -70 }) },
        ...cp,
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: [280, 80], via: [[60, 80]] },
        { from: '@src.p1', to: [280, 340], via: [[60, 340]] },
        { from: 'Q1.drain', to: [130, 80] },
        { from: 'Q1.source', to: 'Q2.drain' },
        { from: 'Q2.source', to: [130, 340] },
        { from: 'Q3.drain', to: [280, 80] },
        { from: 'Q3.source', to: 'Q4.drain' },
        { from: 'Q4.source', to: [280, 340] },
        { from: [130, 200], to: 'Lr.p0' },
        // the tank crosses leg B high in its window (as psfb's does), then runs over to Cs and the primary
        { from: 'Lr.p1', to: 'Cs.p0', via: [[270, 200], [270, 175], [310, 175], [310, 150]] },
        { from: 'Cs.p1', to: 'T1.p0' },
        { from: 'T1.p1', to: [280, 210], via: [[tx - 10, 270], [tx - 40, 270], [tx - 40, 210]] },
        ...cpWires,
        ...sec.wires,
      ],
      synth: (b) => [
        srcDC(60, 175), gnd(110, 340), ...sec.synthEls(b),
        sig(104, 128, 'g1'), sig(104, 246, 'g2'), sig(254, 128, 'g3'), sig(254, 246, 'g4'),
        ctrlIC(b, 90, 385, ['g1', 'g2', 'g3', 'g4']),
      ],
    }
  }
  const top = 80, gy = 330, mid = 205
  return {
    size: [1180, 440],
    place: {
      CsHi: { draw: (b) => capV('CsHi', b, 120, (top + mid) / 2, 'left') },
      CsLo: { draw: (b) => capV('CsLo', b, 120, (mid + gy) / 2, 'left') },
      RbHi: { draw: (b) => resV('RbHi', b, 170, (top + mid) / 2, 'right') },
      RbLo: { draw: (b) => resV('RbLo', b, 170, (mid + gy) / 2, 'right') },
      Q1: { draw: (b) => mosfetV('Q1', b, 300, 140, 'right', true) },
      Q2: { draw: (b) => mosfetV('Q2', b, 300, 262, 'right', true) },
      Lr: { draw: (b) => indH('Lr', b, 370, 200) },
      Cs: { draw: (b) => capH('Cs', b, 440, 200) },
      T1: { draw: (b) => xfmr('T1', b, tx, ty, { h, labelDy: -24 }) },
      ...cp,
      ...sec.place,
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[50, top], [300, top]] },
      { from: '@src.p1', to: 'Q2.source', via: [[50, gy], [300, gy]] },
      { from: 'CsHi.p0', to: [120, top] },
      { from: 'CsHi.p1', to: [120, mid] },
      { from: 'CsLo.p0', to: [120, mid] },
      { from: 'CsLo.p1', to: [120, gy] },
      { from: 'RbHi.p0', to: [170, top] },
      { from: 'RbHi.p1', to: [170, mid] },
      { from: 'RbLo.p0', to: [170, mid] },
      { from: 'RbLo.p1', to: [170, gy] },
      { from: [120, mid], to: [170, mid] },
      { from: 'Q1.source', to: 'Q2.drain' },
      { from: [300, 200], to: 'Lr.p0' },
      { from: 'Lr.p1', to: 'Cs.p0' },
      { from: 'Cs.p1', to: 'T1.p0', via: [[540, 200], [540, ty - h / 2]] },
      { from: 'T1.p1', to: [170, mid], via: [[tx - 10, 365], [230, 365], [230, mid]] },
      ...cpWires,
      ...sec.wires,
    ],
    synth: (b) => [
      srcDC(50, mid + 5), gnd(50, gy), ...sec.synthEls(b),
      sig(274, 140, 'g1'), sig(274, 262, 'g2'), ctrlIC(b, 90, 395, ['g1', 'g2']),
    ],
  }
}

function acfClampSide(tas) {
  const st = (tas?.topology?.stages ?? []).find((s) => s.name === 'inverter')
  const net = (st?.circuit?.connections ?? []).find((c) => c.endpoints.some((e) => e.component === 'Cc' && e.pin === '1'))
  if (net?.name === 'dc_pos') return 'high'
  if (net?.name === 'sw') return 'low'
  throw new Error(`active_clamp_flyback: cannot tell the clamp side (Cc pin 1 on net '${net?.name}')`)
}

// Active-clamp flyback. Columns: source 60 · Cin 120 · clamp leg 200 · Csw 380 · Q1 / primary 540 (the body
// diodes Dq1/Dqc are the FETs' own and are not drawn). Vin rail y=40, switch-node bus y=210, GND y=330, secondary return y=380.
function activeClampFlyback(side) {
  const high = side === 'high'
  const clampPlace = high
    ? {
        Cc:  { draw: (b) => capV('Cc', b, 200, 95, 'left') },
        Qc:  { draw: (b) => mosfetV('Qc', b, 200, 160, 'right', true) },
      }
    : {
        Cc:  { draw: (b) => capV('Cc', b, 200, 240, 'left') },
        Qc:  { draw: (b) => mosfetV('Qc', b, 200, 300, 'right', true, true) },
      }
  const clampWires = high
    ? [
        { from: 'Cc.p0', to: [200, 40] },                                    // Cc from Vin…
        { from: 'Cc.p1', to: 'Qc.drain' },                                   // …to the clamp node…
        { from: 'Qc.source', to: [200, 210] },                               // …through Qc to the drain
      ]
    : [
        { from: 'Cc.p0', to: [200, 210] },                                   // Cc from the drain…
        { from: 'Cc.p1', to: 'Qc.source' },                                  // …to the clamp node…
        { from: 'Qc.drain', to: [200, 330] },                                // …through Qc to GND
      ]
  return {
    size: [1030, 500],
    place: {
      Cin: { draw: (b) => capV('Cin', b, 120, 185) },
      ...clampPlace,
      Csw: { draw: (b) => capV('Csw', b, 380, 260, 'left') },
      Q1:  { draw: (b) => mosfetV('Q1', b, 540, 250, 'right', true) },
      T1:  { draw: (b) => xfmr('T1', b, 550, 140, { opp: true, labelDx: 130, labelDy: 64 }) },
      D1:  { draw: (b) => diode('D1', b, 670, 70, 'right') },
      Cout: { draw: (b) => capV('Cout', b, 780, 225) },
    },
    wires: [
      { from: '@src.p0', to: [540, 40], via: [[60, 40]] },                   // Vin rail → primary start
      { from: '@src.p1', to: [540, 330], via: [[60, 330]] },                 // primary return rail
      { from: 'Cin.p0', to: [120, 40] },
      { from: 'Cin.p1', to: [120, 330] },
      { from: 'T1.p0', to: [540, 40] },
      { from: 'T1.p1', to: 'Q1.drain' },                                     // primary end → drain
      { from: 'Q1.source', to: [540, 330] },
      { from: [200, 210], to: [380, 210] },                                  // switch-node bus
      { from: 'Csw.p0', to: [380, 210] },
      { from: 'Csw.p1', to: [380, 330] },
      { from: [380, 210], to: [540, 210] },
      ...clampWires,
      { from: 'T1.s0', to: 'D1.anode', via: [[600, 100], [600, 70]] },
      { from: 'D1.cathode', to: '@port.VOUT', via: [[980, 70]] },
      { from: 'T1.s1', to: '@port.RTN', via: [[600, 180], [600, 380], [980, 380]] },
      { from: 'Cout.p0', to: [780, 70] },
      { from: 'Cout.p1', to: [780, 380] },
    ],
    synth: (b) => [
      srcDC(60, 185), gnd(320, 330), loadR(890, 225, 70, 380),
      port(980, 70, 'VOUT'), port(980, 380, 'RTN'),
      sig(514, 250, 'g1'), sig(174, high ? 160 : 300, 'gc'), ctrlIC(b, 720, 440, ['g1', 'gc']),
    ],
  }
}

const LAYOUTS = {
  // ── non-isolated: boost ───────────────────────────────────────────────────
  boost: {
    size: [720, 300],
    place: {
      L1:   { draw: (b) => indH('L1', b, 150, 80) },
      Q1:   { draw: (b) => mosfetV('Q1', b, 240, 150, 'left') },
      D1:   { draw: (b) => diode('D1', b, 310, 80, 'right') },                        // diode variant
      Q2:   { draw: (b) => mosfetH('Q2', b, 310, 80, true, true, 'below') },          // synchronous variant
      Cout: { draw: (b) => capV('Cout', b, 430, 150) },
    },
    wires: [
      { from: '@src.p0', to: 'L1.p0', via: [[70, 80]] },
      { from: '@src.p1', to: [520, 220], via: [[70, 220]] },
      // switch node: one horizontal run from L1 to the rectifier, tapped from below by Q1
      { from: 'L1.p1', to: 'D1.anode', needs: ['D1'] },
      { from: 'L1.p1', to: 'Q2.source', needs: ['Q2'] },
      { from: 'Q1.drain', to: [240, 80] },
      { from: 'Q1.source', to: [240, 220] },
      { from: 'Cout.p0', to: [430, 80] },
      { from: 'Cout.p1', to: [430, 220] },
      // rectifier: a diode, or the high-side FET with its body diode drawn above it
      { from: 'D1.cathode', to: '@port.VOUT', via: [[600, 80]], needs: ['D1'] },
      { from: 'Q2.drain', to: '@port.VOUT', via: [[600, 80]], needs: ['Q2'] },
      { from: 'D2.anode', to: [284, 80], via: [[284, 40]], needs: ['Q2'] },
      { from: 'D2.cathode', to: [336, 80], via: [[336, 40]], needs: ['Q2'] },
    ],
    synth: (b, present) => [
      srcDC(70, 150), loadR(520, 150, 80, 220), gnd(300, 220), port(600, 80, 'VOUT'),
      ...(present.has('Q2') ? [diode('D2', b, 310, 40, 'right', 'above', true), sig(310, 106, 'g2', 'down')] : []),
      sig(214, 150, 'g1', 'down'),
      ctrlIC(b, 640, 240, present.has('Q2') ? ['g1', 'g2'] : ['g1']),
    ],
  },
  // ── non-isolated: SEPIC ───────────────────────────────────────────────────
  sepic: {
    size: [760, 300],
    place: {
      L1:   { draw: (b) => indH('L1', b, 150, 80) },
      Q1:   { draw: (b) => mosfetV('Q1', b, 230, 150) },
      Cs:   { draw: (b) => capH('Cs', b, 290, 80) },
      L2:   { draw: (b) => indV('L2', b, 360, 150) },
      D1:   { draw: (b) => diode('D1', b, 430, 80, 'right') },
      Cout: { draw: (b) => capV('Cout', b, 500, 150) },
    },
    wires: [
      { from: '@src.p0', to: 'L1.p0', via: [[70, 80]] },
      { from: '@src.p1', to: [580, 220], via: [[70, 220]] },
      { from: 'L1.p1', to: 'Cs.p0' },                                                 // switch node run (Q1 taps it)
      { from: 'Q1.drain', to: [230, 80] },
      { from: 'Q1.source', to: [230, 220] },
      { from: 'Cs.p1', to: 'D1.anode' },                                              // L2 taps this run
      { from: 'L2.p0', to: [360, 80] },
      { from: 'L2.p1', to: [360, 220] },
      { from: 'D1.cathode', to: '@port.VOUT', via: [[660, 80]] },
      { from: 'Cout.p0', to: [500, 80] },
      { from: 'Cout.p1', to: [500, 220] },
    ],
    synth: (b) => [
      srcDC(70, 150), loadR(580, 150, 80, 220), gnd(300, 220), port(660, 80, 'VOUT'),
      sig(204, 150, 'g1'), ctrlIC(b, 680, 240, ['g1']),
    ],
  },
  // ── non-isolated: Ćuk ─────────────────────────────────────────────────────
  cuk: {
    size: [760, 300],
    place: {
      L1:      { draw: (b) => indH('L1', b, 150, 80) },
      // -8: the value line ended 3 px from the g1 stub and read as running into it
      Q1:      { draw: (b) => mosfetV('Q1', b, 230, 150, 'left', false, false, -8) },
      C1:      { draw: (b) => capH('C1', b, 290, 80) },
      Rrc_sw:  { draw: (b) => resV('Rrc_sw', b, 320, 130, 'left') },   // snubber: node → R → C → gnd
      Crc_sw:  { draw: (b) => capV('Crc_sw', b, 320, 185, 'left') },
      D1:      { draw: (b) => diode('D1', b, 360, 150, 'down', 'right') },
      L2:      { draw: (b) => indH('L2', b, 428, 80) },
      Cout:    { draw: (b) => capV('Cout', b, 500, 150) },
    },
    wires: [
      { from: '@src.p0', to: 'L1.p0', via: [[70, 80]] },
      { from: '@src.p1', to: [580, 220], via: [[70, 220]] },
      { from: 'L1.p1', to: 'C1.p0' },                                  // switch node run (Q1 taps it)
      { from: 'Q1.drain', to: [230, 80] },
      { from: 'Q1.source', to: [230, 220] },
      { from: 'C1.p1', to: 'L2.p0' },                                  // C1/D1/L2 node (snubber + D1 tap it)
      { from: 'Rrc_sw.p0', to: [320, 80] },
      { from: 'Rrc_sw.p1', to: 'Crc_sw.p0' },
      { from: 'Crc_sw.p1', to: [320, 220] },
      { from: 'D1.anode', to: [360, 80] },       // Ćuk's catch diode conducts node → ground: anode up
      { from: 'D1.cathode', to: [360, 220] },
      { from: 'L2.p1', to: '@port.VOUT (−)', via: [[660, 80]] },   // the Ćuk output is inverting, and the port says so
      { from: 'Cout.p0', to: [500, 80] },
      { from: 'Cout.p1', to: [500, 220] },
    ],
    synth: (b) => [
      srcDC(70, 150), loadR(580, 150, 80, 220), gnd(300, 220), port(660, 80, 'VOUT (−)'),
      sig(204, 150, 'g1', 'down'), ctrlIC(b, 680, 250, ['g1']),
    ],
  },
  // ── non-isolated: inverting buck-boost (ABT #1433) ─────────────────────────
  // Q1 high side into the switch node; L1 from the switch node DOWN to the return; the rectifier runs
  // from the switch node to the NEGATIVE output rail (anode on the rail). The Vout side reads left→right
  // like buck's, so the two cells compare at a glance: only where L and the rectifier sit differs.
  inverting_buck_boost: {
    // y=110 rail: Q2's ref and value sit ABOVE it (mosfetH), so the body diode D2 gets its own row at
    // y=40, clear of them. With the rail at 80 the two shared one band and a click on "Q2" hit D2.
    size: [760, 330],
    place: {
      Q1:   { draw: (b) => mosfetH('Q1', b, 180, 110) },
      L1:   { draw: (b) => indV('L1', b, 260, 180) },
      D1:   { draw: (b) => diode('D1', b, 340, 110, 'left', 'above') },          // diode variant: anode on −Vout
      Q2:   { draw: (b) => mosfetH('Q2', b, 340, 110) },                         // synchronous variant
      Cout: { draw: (b) => capV('Cout', b, 440, 180) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[70, 110]] },                  // Vin+ rail → high-side switch
      { from: '@src.p1', to: [530, 250], via: [[70, 250]] },                  // return rail (L1 and Cout end here)
      { from: 'Q1.source', to: [260, 110] },                                  // switch node
      { from: 'L1.p0', to: [260, 110] },
      { from: 'L1.p1', to: [260, 250] },
      { from: 'D1.cathode', to: [260, 110], needs: ['D1'] },
      { from: 'D1.anode', to: '@port.VOUT (−)', via: [[640, 110]], needs: ['D1'] },
      { from: 'Q2.drain', to: [260, 110], needs: ['Q2'] },
      { from: 'Q2.source', to: '@port.VOUT (−)', via: [[640, 110]], needs: ['Q2'] },
      { from: 'D2.cathode', to: [280, 110], via: [[280, 40]], needs: ['Q2'] },   // 280: clear of Q2's value text
      { from: 'D2.anode', to: [400, 110], via: [[400, 40]], needs: ['Q2'] },
      { from: 'Cout.p0', to: [440, 110] },
      { from: 'Cout.p1', to: [440, 250] },
    ],
    synth: (b, present) => [
      srcDC(70, 180), loadR(530, 180, 110, 250), gnd(190, 250), port(640, 110, 'VOUT (−)'),
      // Q2's body diode: a TAS component (role bodyDiode) filtered out of the BOM, drawn on its own row.
      ...(present.has('Q2') ? [diode('D2', b, 345, 40, 'left', 'above', true), sig(340, 136, 'g2', 'down')] : []),
      sig(180, 136, 'g1', 'down'),
      ctrlIC(b, 660, 250, present.has('Q2') ? ['g1', 'g2'] : ['g1']),
    ],
  },
  // ── non-isolated: Zeta ────────────────────────────────────────────────────
  zeta: {
    size: [760, 300],
    place: {
      Q1:   { draw: (b) => mosfetH('Q1', b, 180, 80) },
      L1:   { draw: (b) => indV('L1', b, 260, 150) },
      Cc:   { draw: (b) => capH('Cc', b, 320, 80) },
      D1:   { draw: (b) => diode('D1', b, 390, 150, 'up', 'right') },
      L2:   { draw: (b) => indH('L2', b, 458, 80) },
      Cout: { draw: (b) => capV('Cout', b, 530, 150) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[70, 80]] },
      { from: '@src.p1', to: [600, 220], via: [[70, 220]] },
      { from: 'Q1.source', to: 'Cc.p0' },                              // switch node run (L1 taps it)
      { from: 'L1.p0', to: [260, 80] },
      { from: 'L1.p1', to: [260, 220] },
      { from: 'Cc.p1', to: 'L2.p0' },                                  // Cc/D1/L2 node
      { from: 'D1.cathode', to: [390, 80] },
      { from: 'D1.anode', to: [390, 220] },
      { from: 'L2.p1', to: '@port.VOUT', via: [[660, 80]] },
      { from: 'Cout.p0', to: [530, 80] },
      { from: 'Cout.p1', to: [530, 220] },
    ],
    synth: (b) => [
      srcDC(70, 150), loadR(600, 150, 80, 220), gnd(300, 220), port(660, 80, 'VOUT'),
      sig(180, 106, 'g1', 'down'), ctrlIC(b, 680, 250, ['g1']),
    ],
  },
  // ── non-isolated: four-switch buck-boost ──────────────────────────────────
  fsbb: {
    size: [860, 450],
    place: {
      Q1:       { draw: (b) => mosfetV('Q1', b, 220, 132, 'right', true) },
      Q2:       { draw: (b) => mosfetV('Q2', b, 220, 248, 'right', true) },
      Crc_sw1:  { draw: (b) => capV('Crc_sw1', b, 150, 222, 'left') },
      Rrc_sw1:  { draw: (b) => resV('Rrc_sw1', b, 150, 274, 'left') },
      L:        { draw: (b) => indH('L', b, 340, 190) },
      Q3:       { draw: (b) => mosfetV('Q3', b, 440, 132, 'right', true) },
      Q4:       { draw: (b) => mosfetV('Q4', b, 440, 248, 'right', true) },
      Crc_sw2:  { draw: (b) => capV('Crc_sw2', b, 510, 222, 'right') },
      Rrc_sw2:  { draw: (b) => resV('Rrc_sw2', b, 510, 274, 'right') },
      Cout:     { draw: (b) => capV('Cout', b, 620, 195) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[60, 70], [220, 70]] },       // Vin+ rail → left leg
      { from: '@src.p1', to: [680, 320], via: [[60, 320]] },                 // continuous ground rail
      // left leg: switch node sw1 between Q1 and Q2, with its RC snubber in a column of its own
      { from: 'Q1.source', to: 'Q2.drain' },
      { from: 'Q2.source', to: [220, 320] },
      { from: 'Crc_sw1.p0', to: [220, 190], via: [[150, 190]] },
      { from: 'Crc_sw1.p1', to: 'Rrc_sw1.p0' },
      { from: 'Rrc_sw1.p1', to: [150, 320] },
      // the inductor bridges the two switch nodes
      { from: 'L.p0', to: [220, 190] },
      { from: 'L.p1', to: [440, 190] },
      // right leg: sw2 between Q3 and Q4, its own snubber column, Vout off Q3's drain
      { from: 'Q3.source', to: 'Q4.drain' },
      { from: 'Q4.source', to: [440, 320] },
      { from: 'Crc_sw2.p0', to: [440, 190], via: [[510, 190]] },
      { from: 'Crc_sw2.p1', to: 'Rrc_sw2.p0' },
      { from: 'Rrc_sw2.p1', to: [510, 320] },
      { from: 'Q3.drain', to: '@port.VOUT', via: [[440, 70]] },              // up out of the leg, then the Vout rail
      { from: 'Cout.p0', to: [620, 70] },
      { from: 'Cout.p1', to: [620, 320] },
    ],
    synth: (b) => [
      srcDC(60, 195), loadR(680, 195, 70, 320), gnd(330, 320), port(770, 70, 'VOUT'),
      sig(194, 132, 'g1'), sig(194, 248, 'g2'), sig(414, 132, 'g3'), sig(414, 248, 'g4'),
      ctrlIC(b, 500, 390, ['g1', 'g2', 'g3', 'g4']),
    ],
  },
  // ── isolated: buck with an auxiliary isolated rail (flybuck) ──────────────
  isolated_buck: {
    size: [900, 400],
    place: {
      QS1:  { draw: (b) => mosfetV('QS1', b, 230, 110, 'right', true) },
      QS2:  { draw: (b) => mosfetV('QS2', b, 230, 250, 'right', true) },
      T1:   { draw: (b) => xfmr('T1', b, 360, 185, { h: 90, labelDy: -24 }) },
      Cpri: { draw: (b) => capV('Cpri', b, 420, 265, 'left') },
      Dsec: { draw: (b) => diode('Dsec', b, 620, 258, 'right', 'below') },
      Rsec: { draw: (b) => resV('Rsec', b, 645, 188, 'left') },
      Csec: { draw: (b) => capV('Csec', b, 680, 188) },
    },
    wires: [
      { from: '@src.p0', to: 'QS1.drain', via: [[60, 70], [230, 70]] },
      { from: '@src.p1', to: [420, 300], via: [[60, 300]] },                    // primary (buck) earth rail
      { from: 'QS1.source', to: 'QS2.drain' },                                  // sw node
      { from: 'QS2.source', to: [230, 300] },
      // discrete antiparallel diodes across the sync FETs, in a column of their own
      { from: 'DS1.cathode', to: [160, 70] },
      { from: 'DS1.anode', to: [230, 180], via: [[160, 180]] },
      { from: 'DS2.cathode', to: [160, 180] },
      { from: 'DS2.anode', to: [160, 300] },
      { from: [230, 180], to: 'T1.p0', via: [[300, 180], [300, 140]] },         // sw node → primary top
      // The primary buck rail leaves T1's primary terminal DOWNWARD first: run straight right at y=230
      // and it passes through T1's SECONDARY terminal — a wire across the isolation barrier.
      { from: 'T1.p1', to: 'Cpri.p0', via: [[350, 245]] },
      { from: 'Cpri.p0', to: '@port.VOUT', via: [[420, 230]] },
      { from: 'Cpri.p1', to: [420, 300] },
      // isolated secondary: its own floating return, one rectifier, preload Rsec
      { from: 'T1.s0', to: '@sgnd.sgnd', via: [[370, 118]] },
      // out of the winding's END first: climbing to y=215 from the terminal ran up inside the last turn
      { from: 'T1.s1', to: 'Dsec.anode', via: [[390, 230], [390, 215], [600, 215]] },
      { from: 'Dsec.cathode', to: '@port.VISO' },
      { from: 'Rsec.p0', to: [645, 118] },
      { from: 'Rsec.p1', to: [645, 258] },
      { from: 'Csec.p0', to: [680, 118] },
      { from: 'Csec.p1', to: [680, 258] },
    ],
    synth: (b) => [
      srcDC(60, 180), gnd(110, 300), isoGnd(720, 118), port(490, 230, 'VOUT'), port(760, 258, 'VISO'),
      // DS1/DS2 are the sync FETs' antiparallel diodes: TAS components (role bodyDiode), filtered out
      // of the BOM because they are intrinsic, so they are drawn here rather than placed as bricks.
      diode('DS1', b, 160, 125, 'up', 'left'), diode('DS2', b, 160, 235, 'up', 'left'),
      sig(204, 110, 'g1', 'down'), sig(204, 250, 'g2', 'down'),
      ctrlIC(b, 140, 350, ['g1', 'g2']),
    ],
  },
  // ── isolated: two-switch flyback (ABT #1436) ─────────────────────────────
  // Q1 above the primary (Vin → primary start), Q2 below it (primary end → GND); the clamp diodes Dc1
  // (GND → primary start) and Dc2 (primary end → Vin) stand to the left, outside the switch column. The
  // secondary is the flyback's: dot at the bottom (opposite phasing), rectifier D1 into Cout.
  two_switch_flyback: {
    // Columns: source 60 · Cin 120 · Dc1 200 · Dc2 270 · RC damper 380 · primary 460. Q1 sits clear above T1
    // (hotspots must not overlap) and T1's label goes right of the secondary, away from Q1 and D1.
    size: [900, 420],
    place: {
      Cin: { draw: (b) => capV('Cin', b, 120, 160) },
      Dc1: { draw: (b) => diode('Dc1', b, 200, 230, 'up', 'left') },
      Dc2: { draw: (b) => diode('Dc2', b, 270, 150, 'up', 'right') },
      // RC damper across the primary itself (hi → sw), in series: cap from the primary start, resistor to its end.
      Cclmp: { draw: (b) => capV('Cclmp', b, 380, 125) },
      Rclmp: { draw: (b) => resV('Rclmp', b, 380, 175) },
      Q1:  { draw: (b) => mosfetV('Q1', b, 460, 66, 'right', true) },
      Q2:  { draw: (b) => mosfetV('Q2', b, 460, 236, 'right', true) },
      T1:  { draw: (b) => xfmr('T1', b, 470, 150, { opp: true, labelDx: 130, labelDy: 54 }) },
      D1:  { draw: (b) => diode('D1', b, 570, 70, 'right') },
      Cout: { draw: (b) => capV('Cout', b, 670, 195) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[60, 40]] },                              // Vin+ rail → Q1
      { from: '@src.p1', to: [460, 280], via: [[60, 280]] },                             // primary return rail
      { from: 'Q2.source', to: [460, 280] },
      { from: 'Cin.p0', to: [120, 40] },
      { from: 'Cin.p1', to: [120, 280] },
      { from: 'Q1.source', to: 'T1.p0' },                                                // high side → primary start
      { from: 'T1.p1', to: 'Q2.drain' },                                                 // primary end → low side
      { from: 'Dc1.cathode', to: [460, 100], via: [[200, 100]] },                        // clamp: GND → primary start
      { from: 'Dc1.anode', to: [200, 280] },
      { from: 'Dc2.anode', to: [460, 200], via: [[270, 200]] },                          // clamp: primary end → Vin
      { from: 'Dc2.cathode', to: [270, 40] },
      { from: 'Cclmp.p0', to: [380, 100] },                                              // damper: primary start
      { from: 'Cclmp.p1', to: 'Rclmp.p0' },
      { from: 'Rclmp.p1', to: [380, 200] },                                              // damper: primary end
      { from: 'T1.s0', to: 'D1.anode', via: [[510, 110], [510, 70]] },
      { from: 'D1.cathode', to: '@port.VOUT', via: [[850, 70]] },
      { from: 'T1.s1', to: '@port.RTN', via: [[510, 190], [510, 330], [850, 330]] },
      { from: 'Cout.p0', to: [670, 70] },
      { from: 'Cout.p1', to: [670, 330] },
    ],
    synth: (b) => [
      srcDC(60, 160), gnd(240, 280), loadR(760, 195, 70, 330),
      port(850, 70, 'VOUT'), port(850, 330, 'RTN'),
      sig(434, 66, 'g1'), sig(434, 236, 'g2'), ctrlIC(b, 600, 385, ['g1', 'g2']),
    ],
  },
  // ── isolated: active-clamp flyback (clamp leg high- or low-side, read off the netlist) ──
  active_clamp_flyback: (present, tas) => activeClampFlyback(acfClampSide(tas)),
  // ── isolated: buck-boost with an auxiliary isolated rail ──────────────────
  isolated_buck_boost: {
    size: [860, 360],
    place: {
      QS1:  { draw: (b) => mosfetV('QS1', b, 210, 100, 'right', true) },
      T1:   { draw: (b) => xfmr('T1', b, 290, 180, { h: 80, opp: true, labelDy: -24 }) },
      Dpri: { draw: (b) => diode('Dpri', b, 170, 180, 'up', 'left') },
      Cpri: { draw: (b) => capV('Cpri', b, 150, 270, 'left') },
      Dsec: { draw: (b) => diode('Dsec', b, 540, 250, 'right', 'below') },
      Rsec: { draw: (b) => resV('Rsec', b, 565, 178, 'left') },
      Csec: { draw: (b) => capV('Csec', b, 600, 178) },
    },
    wires: [
      { from: '@src.p0', to: 'QS1.drain', via: [[60, 70], [210, 70]] },
      { from: '@src.p1', to: [280, 300], via: [[60, 300]] },
      { from: 'QS1.source', to: 'T1.p0', via: [[210, 140]] },                   // sw node → primary top
      { from: 'T1.p1', to: [280, 300] },                                        // primary bottom → return rail
      // inverting primary rail via Dpri: switch node → diode → VOUT(−) with its own cap
      { from: 'Dpri.cathode', to: [210, 140], via: [[170, 140]] },
      { from: 'Dpri.anode', to: [150, 240], via: [[170, 240]] },
      { from: 'Cpri.p0', to: [150, 240] },
      { from: [150, 240], to: '@port.VOUT(−)' },
      { from: 'Cpri.p1', to: [150, 300] },
      // isolated secondary with its own floating return, joined to the primary only through T1
      { from: 'T1.s0', to: '@sgnd.sgnd', via: [[300, 110]] },
      { from: 'T1.s1', to: 'Dsec.anode', via: [[300, 250]] },
      { from: 'Dsec.cathode', to: '@port.VISO' },
      { from: 'Rsec.p0', to: [565, 110] },
      { from: 'Rsec.p1', to: [565, 250] },
      { from: 'Csec.p0', to: [600, 110] },
      { from: 'Csec.p1', to: [600, 250] },
    ],
    synth: (b) => [
      srcDC(60, 180), gnd(100, 300), isoGnd(690, 110),
      // Port at 135, not 120: end-anchored, its label grows LEFT, and in a narrow window (where labels
      // are ~14 % wider relative to the drawing) it reached the Vin− riser at x=60.
      port(135, 240, 'VOUT(−)', 'end'), port(760, 250, 'VISO'),
      sig(184, 100, 'g1'), ctrlIC(b, 340, 330, ['g1']),   // x=340: at 140 the 'U1' ref sat on the return rail
    ],
  },
  // ── isolated: single-switch forward ───────────────────────────────────────
  forward: {
    size: [950, 400],
    place: {
      // Label right and lifted 12 px: the left lane (Vin riser .. Ddemag column) is too narrow for the
      // RDS(on) string, and at its default height the right-hand label clips T1's footprint.
      Q1:     { draw: (b) => mosfetV('Q1', b, 220, 90, 'right', false, false, 0, -12) },
      Ddemag: { draw: (b) => diode('Ddemag', b, 165, 140, 'up', 'left') },
      T1:     { draw: (b) => xfmr3('T1', b, 460, 180, { labelDy: -40 }).el },
      // Diode clamp on the primary's start: holds it at −Vclamp until the reset winding has taken the current.
      Dclmp:  { draw: (b) => diode('Dclmp', b, 330, 142, 'up', 'left') },
      Cclmp:  { draw: (b) => capV('Cclmp', b, 310, 250, 'left') },
      Rclmp:  { draw: (b) => resV('Rclmp', b, 350, 250, 'right') },
      Dfwd:   { draw: (b) => diode('Dfwd', b, 550, 90, 'right') },
      Dfw:    { draw: (b) => diode('Dfw', b, 600, 180, 'up', 'right') },
      Lout:   { draw: (b) => indH('Lout', b, 660, 90) },
      Cout:   { draw: (b) => capV('Cout', b, 710, 180) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[60, 60], [220, 60]] },       // Vin+ rail (Ddemag taps it)
      { from: '@src.p1', to: [450, 320], via: [[60, 320]] },                 // primary return rail
      { from: 'Q1.source', to: 'T1.p0', via: [[220, 110]] },
      // the reset winding returns the magnetising energy to Vin through Ddemag
      { from: 'Dclmp.cathode', to: [330, 110] },
      { from: 'Dclmp.anode', to: [330, 215] },
      { from: 'Cclmp.p0', to: 'Rclmp.p0', via: [[310, 215], [350, 215]] },
      { from: 'Cclmp.p1', to: [310, 320] },
      { from: 'Rclmp.p1', to: [350, 320] },
      { from: 'Ddemag.cathode', to: [165, 60] },
      { from: 'Ddemag.anode', to: 'T1.r0', via: [[165, 190]] },
      { from: 'T1.p1', to: [400, 320], via: [[400, 170]] },
      { from: 'T1.r1', to: [450, 320] },
      // secondary: forward diode, freewheel, output LC on their own isolated return
      { from: 'T1.s0', to: 'Dfwd.anode', via: [[470, 90]] },
      { from: 'T1.s1', to: [790, 320], via: [[470, 320]] },
      { from: 'Dfwd.cathode', to: [600, 90] },
      { from: 'Dfw.cathode', to: [600, 90] },
      { from: 'Dfw.anode', to: [600, 320] },
      { from: 'Lout.p0', to: [600, 90] },
      { from: 'Lout.p1', to: '@port.VOUT', via: [[840, 90]] },
      { from: 'Cout.p0', to: [710, 90] },
      { from: 'Cout.p1', to: [710, 320] },
    ],
    synth: (b) => [
      srcDC(60, 180), gnd(120, 320), isoGnd(560, 320), loadR(790, 180, 90, 320), port(840, 90, 'VOUT'),
      sig(194, 90, 'g1'), ctrlIC(b, 250, 360, ['g1']),   // 'left' (house style for a vertical FET): 'down' ran the stub along the device outline
    ],
  },
  // ── isolated: two-switch forward ──────────────────────────────────────────
  two_switch_forward: {
    size: [910, 400],   // 910 wide: at 880 the VOUT port label ran off the edge
    place: {
      Q1:   { draw: (b) => mosfetV('Q1', b, 320, 120, 'right', true) },
      Q2:   { draw: (b) => mosfetV('Q2', b, 320, 290, 'right', true) },
      D1:   { draw: (b) => diode('D1', b, 230, 210, 'up', 'left', true) },   // clamp: gnd → primary top
      D2:   { draw: (b) => diode('D2', b, 270, 110, 'up', 'left', true) },   // clamp: primary bottom → Vin
      T1:   { draw: (b) => xfmr('T1', b, 430, 205, { h: 80, labelDy: -24 }) },
      Dfwd: { draw: (b) => diode('Dfwd', b, 540, 130, 'right') },
      Dfw:  { draw: (b) => diode('Dfw', b, 600, 200, 'up', 'right') },
      Lout: { draw: (b) => indH('Lout', b, 670, 130) },
      Cout: { draw: (b) => capV('Cout', b, 720, 220) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[60, 70], [320, 70]] },       // Vin+ rail (D2 taps it)
      { from: '@src.p1', to: [320, 320], via: [[60, 320]] },                 // primary return rail (D1 taps it)
      { from: 'Q1.source', to: 'T1.p0', via: [[320, 165]] },
      { from: 'T1.p1', to: 'Q2.drain', via: [[320, 245]] },
      { from: 'Q2.source', to: [320, 320] },
      { from: 'D1.cathode', to: [320, 165], via: [[230, 165]] },
      { from: 'D1.anode', to: [230, 320] },
      { from: 'D2.cathode', to: [270, 70] },
      { from: 'D2.anode', to: [320, 245], via: [[270, 245]] },
      // secondary: forward diode + freewheel into Lout / Cout, on their own isolated return
      { from: 'T1.s0', to: 'Dfwd.anode', via: [[480, 165], [480, 130]] },
      { from: 'T1.s1', to: [800, 320], via: [[480, 245], [480, 320]] },
      { from: 'Dfwd.cathode', to: [600, 130] },
      { from: 'Dfw.cathode', to: [600, 130] },
      { from: 'Dfw.anode', to: [600, 320] },
      { from: 'Lout.p0', to: [600, 130] },
      { from: 'Lout.p1', to: '@port.VOUT', via: [[850, 130]] },
      { from: 'Cout.p0', to: [720, 130] },
      { from: 'Cout.p1', to: [720, 320] },
    ],
    synth: (b) => [
      srcDC(60, 200), gnd(150, 320), isoGnd(540, 320), loadR(800, 220, 130, 320), port(850, 130, 'VOUT'),
      sig(294, 120, 'g1', 'down'), sig(294, 290, 'g2'),
      ctrlIC(b, 470, 360, ['g1', 'g2']),
    ],
  },
  // ── isolated: active-clamp forward ────────────────────────────────────────
  acf: {
    size: [920, 400],
    place: {
      Q1:    { draw: (b) => mosfetV('Q1', b, 320, 145, 'right', true) },
      Sc:    { draw: (b) => mosfetV('Sc', b, 220, 110, 'right', true, true) },   // active-clamp switch, source up on Vin
      Cc:    { draw: (b) => capV('Cc', b, 220, 170, 'left') },
      // centred (middle-anchored, so a wide value grows both ways and clears Q1's riser); offset right
      // it sat nearer SRfwd than T1
      // y=235: the primary's dotted end lands on the switch-node row (y=190). At 195 the node entered the
      // primary half-way up the coil and climbed through its turns to the terminal.
      T1:    { draw: (b) => xfmr('T1', b, 380, 235, { h: 90, labelDy: -62 }) },   // -62: the label keeps its old place, clear of Q1
      SRfwd: { draw: (b) => mosfetH('SRfwd', b, 500, 120, true, true) },
      SRfw:  { draw: (b) => mosfetV('SRfw', b, 570, 195, 'right', true) },
      Lout:  { draw: (b) => indH('Lout', b, 640, 120) },
      Cout:  { draw: (b) => capV('Cout', b, 700, 210) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[60, 70], [320, 70]] },        // Vin+ rail (Sc taps it)
      { from: '@src.p1', to: [320, 300], via: [[60, 300]] },                  // primary return rail
      { from: 'Q1.source', to: [320, 190] },                                  // sw node
      { from: [320, 190], to: 'T1.p0' },
      { from: 'T1.p1', to: [320, 300], via: [[320, 280]] },
      // active-clamp leg: Sc (source on Vin, drain on the clamp node, so that its body diode charges Cc) in series with Cc (clamp node → switch node)
      { from: 'Sc.source', to: [220, 70] },
      { from: 'Sc.drain', to: 'Cc.p0' },
      { from: 'Cc.p1', to: [320, 190] },
      // secondary: synchronous forward + freewheel FETs into Lout / Cout, on their own isolated return
      { from: 'T1.s0', to: 'SRfwd.source', via: [[440, 190], [440, 120]] },
      { from: 'SRfwd.drain', to: [570, 120] },
      { from: 'T1.s1', to: [770, 300], via: [[440, 280], [440, 300]] },
      { from: 'SRfw.drain', to: [570, 120] },
      { from: 'SRfw.source', to: [570, 300] },
      { from: 'Lout.p0', to: [570, 120] },
      { from: 'Lout.p1', to: '@port.VOUT', via: [[830, 120]] },
      { from: 'Cout.p0', to: [700, 120] },
      { from: 'Cout.p1', to: [700, 300] },
    ],
    synth: (b) => [
      srcDC(60, 190), gnd(150, 300), isoGnd(500, 300), loadR(770, 210, 120, 300), port(830, 120, 'VOUT'),
      sig(294, 145, 'g1'), sig(194, 110, 'gc'), sig(500, 146, 'sr1', 'down'), sig(544, 195, 'sr2'),
      ctrlIC(b, 400, 355, ['g1', 'gc', 'sr1', 'sr2']),   // x=400: at 160 the 'U1' ref sat on the primary return rail
    ],
  },
  // ── isolated: push-pull (centre-tapped primary and secondary) ─────────────
  push_pull: {
    size: [1140, 480],
    place: {
      T1:   { draw: (b) => xfmr('T1', b, 540, 170, { h: 130, ct: 'both', labelDy: -14 }) },
      Q1:   { draw: (b) => mosfetV('Q1', b, 460, 130, 'right', true) },
      Q2:   { draw: (b) => mosfetV('Q2', b, 460, 266, 'right', true) },
      // One diode clamp per switch, from its drain to Vin+.
      Dclmp1: { draw: (b) => diode('Dclmp1', b, 300, 137, 'down', 'left') },
      Cclmp1: { draw: (b) => capV('Cclmp1', b, 280, 192, 'left') },
      Rclmp1: { draw: (b) => resV('Rclmp1', b, 320, 192, 'right') },
      Cclmp2: { draw: (b) => capV('Cclmp2', b, 180, 250, 'left') },
      Rclmp2: { draw: (b) => resV('Rclmp2', b, 220, 250, 'right') },
      Dclmp2: { draw: (b) => diode('Dclmp2', b, 200, 310, 'up', 'left') },
      Dtop: { draw: (b) => diode('Dtop', b, 660, 90, 'right') },
      Dbot: { draw: (b) => diode('Dbot', b, 660, 250, 'right', 'below') },
      Lout: { draw: (b) => indH('Lout', b, 800, 90) },
      Cout: { draw: (b) => capV('Cout', b, 880, 190) },
    },
    wires: [
      // VIN+ → primary centre tap, clear of the winding-end rails AND of Q1's gate lead at x=174
      { from: '@src.p0', to: 'T1.pct', via: [[60, 90], [420, 90], [420, 170]] },
      { from: '@src.p1', to: [460, 370], via: [[60, 370]] },
      // centre-tapped primary: each half drives its own switch; Q1's source routes LEFT to gnd,
      // NOT through Q2
      { from: 'T1.p0', to: 'Q1.drain', via: [[460, 105]] },
      { from: 'Q1.source', to: [400, 370], via: [[460, 185], [400, 185]] },
      { from: 'T1.p1', to: 'Q2.drain', via: [[460, 235]] },
      { from: 'Q2.source', to: [460, 370] },
      { from: 'Dclmp1.anode', to: [460, 105], via: [[300, 105]] },              // Q1's drain → its clamp
      { from: 'Cclmp1.p0', to: 'Rclmp1.p0', via: [[280, 165], [320, 165]] },
      { from: 'Dclmp1.cathode', to: [300, 165] },
      { from: 'Cclmp1.p1', to: [280, 220] },
      { from: 'Rclmp1.p1', to: [130, 90], via: [[320, 220], [130, 220]] },      // both clamps return to Vin+
      { from: 'Cclmp2.p0', to: [180, 220] },
      { from: 'Rclmp2.p0', to: [220, 220] },
      { from: 'Cclmp2.p1', to: 'Rclmp2.p1', via: [[180, 280], [220, 280]] },
      { from: 'Dclmp2.cathode', to: [200, 280] },
      { from: 'Dclmp2.anode', to: [460, 235], via: [[200, 345], [360, 345], [360, 235]] },   // Q2's drain → its clamp
      // secondary full-wave rectifier: both winding ends → Dtop / Dbot → the output rail
      { from: 'T1.s0', to: 'Dtop.anode', via: [[550, 90]] },
      { from: 'Dtop.cathode', to: [740, 90] },
      { from: 'T1.s1', to: 'Dbot.anode', via: [[550, 250]] },
      { from: 'Dbot.cathode', to: [740, 90], via: [[740, 250]] },
      // secondary centre tap = the output return, isolated from the primary earth
      { from: 'T1.sct', to: [960, 330], via: [[600, 170], [600, 330]] },
      { from: 'Lout.p0', to: [740, 90] },
      { from: 'Lout.p1', to: '@port.VOUT', via: [[1020, 90]] },
      { from: 'Cout.p0', to: [880, 90] },
      { from: 'Cout.p1', to: [880, 330] },
    ],
    synth: (b) => [
      srcDC(60, 170), gnd(110, 370), isoGnd(710, 330), loadR(960, 190, 90, 330), port(1020, 90, 'VOUT'),
      sig(434, 130, 'g1'), sig(434, 266, 'g2'), ctrlIC(b, 660, 435, ['g1', 'g2']),
    ],
  },
  // ── isolated: Weinberg (coupled input choke + centre-tapped secondary) ────
  weinberg: {
    size: [1000, 440],
    place: {
      // -34: at -20 the value sat on the Vin rail at y=90
      L1:    { draw: (b) => xfmr('L1', b, 210, 170, { h: 80, labelDx: -18, labelDy: -34 }) },
      Rdcra: { draw: (b) => resH('Rdcra', b, 280, 250, 'above') },
      Rdcrb: { draw: (b) => resH('Rdcrb', b, 280, 320, 'below') },
      // -29: centred, the value sat on the sec_c riser at x=600. -18: at the default the value line sat
      // ON the top of the core it names — a 4-winding block is 200 px tall, so its label needs the room.
      T1:    { draw: (b) => xfmr4('T1', b, 560, 230, { labelDx: -29, labelDy: -18 }).el },
      S1:    { draw: (b) => mosfetV('S1', b, 470, 180, 'right', true) },
      // y=346: the drain pin sits ON the y=320 row from T1.b1. At 330 that row ran into the circle and met
      // the drain lead inside the symbol.
      S2:    { draw: (b) => mosfetV('S2', b, 470, 346, 'right', true) },
      Dpos:  { draw: (b) => diode('Dpos', b, 660, 110, 'right', 'below') },
      Dneg:  { draw: (b) => diode('Dneg', b, 660, 350, 'right', 'below', false, 0, 25) },
      Cout:  { draw: (b) => capV('Cout', b, 820, 245) },
    },
    wires: [
      { from: '@src.p0', to: [220, 90], via: [[60, 90]] },                    // Vin+ rail reaches both L1 taps
      { from: '@src.p1', to: [470, 380], via: [[60, 380]] },                  // primary return rail
      { from: 'L1.p0', to: [200, 90] },
      { from: 'L1.s0', to: [220, 90] },
      // Each choke winding returns through its OWN DCR loop-breaker to a DIFFERENT primary half — the
      // defining dual-inductor structure. Each feed turns up its own clear column and enters its
      // terminal horizontally: run along the neighbour's lane and the corner lands ON that terminal,
      // shorting the two primary halves together.
      { from: 'L1.p1', to: 'Rdcra.p0', via: [[200, 250]] },
      { from: 'Rdcra.p1', to: 'T1.a1', via: [[520, 250], [520, 210]] },
      { from: 'L1.s1', to: 'Rdcrb.p0', via: [[220, 320]] },
      { from: 'Rdcrb.p1', to: 'T1.b0', via: [[320, 320], [320, 290], [530, 290], [530, 250]] },
      // each primary half's outer end → its own switch → ground. S1's source drops at x=430 (the earth
      // symbol's column): straight down x=470 it ran through S2's body.
      { from: 'T1.a0', to: 'S1.drain', via: [[470, 140]] },
      { from: 'S1.source', to: [430, 380], via: [[430, 206]] },
      { from: 'T1.b1', to: 'S2.drain' },
      { from: 'S2.source', to: [470, 380] },
      // centre-tapped full-wave secondary: outer ends → Dpos / Dneg, inner ends → CT → isolated return
      { from: 'T1.c0', to: 'Dpos.anode', via: [[600, 140], [600, 110]] },
      { from: 'T1.d1', to: 'Dneg.anode', via: [[600, 320], [600, 350]] },
      { from: 'Dpos.cathode', to: '@port.VOUT', via: [[960, 110]] },
      { from: 'Dneg.cathode', to: [740, 110], via: [[740, 350]] },
      { from: 'T1.c1', to: 'T1.d0', via: [[610, 210], [610, 250]] },
      { from: [610, 250], to: [900, 380], via: [[610, 380]] },                // CT → isolated return rail
      { from: 'Cout.p0', to: [820, 110] },
      { from: 'Cout.p1', to: [820, 380] },
    ],
    synth: (b) => [
      srcDC(60, 210), gnd(430, 380), isoGnd(700, 380), loadR(900, 245, 110, 380), port(960, 110, 'VOUT'),
      sig(444, 180, 'g1'), sig(444, 346, 'g2'), ctrlIC(b, 620, 60, ['g1', 'g2']),
    ],
  },
  // ── bridge: asymmetric half bridge ────────────────────────────────────────
  ahb: (present) => {
    const tx = 540, ty = 200, h = 90
    const sec = secondaryFrag(present, tx, ty, h,
      { fb: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], d1: 'Dr1', d2: 'Dr2', lout: 'Lout', lo2: 'Lo2' })
    return {
      size: [1120, 420],
      place: {
        Q1:   { draw: (b) => mosfetV('Q1', b, 180, 128, 'right', true) },
        Q2:   { draw: (b) => mosfetV('Q2', b, 180, 250, 'right', true) },
        Cb:   { draw: (b) => capV('Cb', b, 300, 122, 'left') },         // DC-blocking cap into the primary
        T1:   { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('Dr3') || present.has('Lo2') ? undefined : 'right', labelDy: -24 }) },
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: [300, 80], via: [[60, 80]] },            // Vin+ rail (Q1 + Cb tap it)
        { from: '@src.p1', to: [180, 330], via: [[60, 330]] },
        { from: 'Q1.drain', to: [180, 80] },
        { from: 'Q1.source', to: 'Q2.drain' },                          // sw node
        { from: 'Q2.source', to: [180, 330] },
        { from: 'Cb.p0', to: [300, 80] },
        { from: 'Cb.p1', to: 'T1.p0', via: [[300, 155]] },              // cb_mid → primary top
        { from: 'T1.p1', to: [180, 200], via: [[tx - 10, 300], [220, 300], [220, 200]] },   // primary return → sw node
        ...sec.wires,
      ],
      synth: (b) => [
        srcDC(60, 190), gnd(120, 330), ...sec.synthEls(b),
        sig(154, 128, 'g1'), sig(154, 250, 'g2'), ctrlIC(b, 120, 45, ['g1', 'g2']),
      ],
    }
  },
  // ── bridge: hard-switched (symmetric PWM) half bridge ─────────────────────
  // The split bus and its bleeders on the left, the Q1/Q2 leg, the primary from the switch node to the
  // bus midpoint, the RC damper across it, then whichever rectifier the design carries.
  half_bridge: (present) => {
    const top = 80, gy = 330, mid = 205, tx = 580, ty = 205, h = 90
    const sec = secondaryFrag(present, tx, ty, h,
      { fb: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], d1: 'Dr1', d2: 'Dr2', lout: 'Lout', lo2: 'Lo2' })
    return {
      size: [1160, 440],
      place: {
        CsHi: { draw: (b) => capV('CsHi', b, 120, (top + mid) / 2, 'left') },
        CsLo: { draw: (b) => capV('CsLo', b, 120, (mid + gy) / 2, 'left') },
        RbHi: { draw: (b) => resV('RbHi', b, 170, (top + mid) / 2, 'right') },
        RbLo: { draw: (b) => resV('RbLo', b, 170, (mid + gy) / 2, 'right') },
        Q1:   { draw: (b) => mosfetV('Q1', b, 300, 140, 'right', true) },
        Q2:   { draw: (b) => mosfetV('Q2', b, 300, 262, 'right', true) },
        T1:   { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('Dr3') || present.has('Lo2') ? undefined : 'right', labelDy: -24 }) },
        Crc_pri: { draw: (b) => capV('Crc_pri', b, 450, 236, 'right') },
        Rrc_pri: { draw: (b) => resV('Rrc_pri', b, 450, 300, 'right') },
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: 'Q1.drain', via: [[50, top], [300, top]] },   // Vin rail (caps + bleeders tap it)
        { from: '@src.p1', to: 'Q2.source', via: [[50, gy], [300, gy]] },    // primary return rail
        { from: 'CsHi.p0', to: [120, top] },
        { from: 'CsHi.p1', to: [120, mid] },
        { from: 'CsLo.p0', to: [120, mid] },
        { from: 'CsLo.p1', to: [120, gy] },
        { from: 'RbHi.p0', to: [170, top] },
        { from: 'RbHi.p1', to: [170, mid] },
        { from: 'RbLo.p0', to: [170, mid] },
        { from: 'RbLo.p1', to: [170, gy] },
        { from: [120, mid], to: [170, mid] },                                  // the bus midpoint
        { from: 'Q1.source', to: 'Q2.drain' },                                 // switch node
        // switch node → primary start; the damper taps this lane
        { from: [300, 200], to: 'T1.p0', via: [[480, 200], [480, ty - h / 2]] },
        // primary return → the bus midpoint, under the leg and up a lane clear of the bleeders' labels
        { from: 'T1.p1', to: [170, mid], via: [[tx - 10, 365], [230, 365], [230, mid]] },
        { from: 'Crc_pri.p0', to: [450, 200] },
        { from: 'Crc_pri.p1', to: 'Rrc_pri.p0' },
        { from: 'Rrc_pri.p1', to: [450, 365] },
        ...sec.wires,
      ],
      synth: (b) => [
        srcDC(50, mid + 5), gnd(50, gy), ...sec.synthEls(b),
        sig(274, 140, 'g1'), sig(274, 262, 'g2'), ctrlIC(b, 90, 395, ['g1', 'g2']),
      ],
    }
  },
  // ── bridge: hard-switched (symmetric PWM) full bridge ─────────────────────
  // psfb's bridge and coordinates without the series inductor: leg A (Q1/Q2) and leg B (Q3/Q4), the
  // primary between the two leg midpoints, the RC damper across it.
  full_bridge: (present) => {
    const tx = 360, ty = 195, h = 90
    const sec = secondaryFrag(present, tx, ty, h,
      { fb: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], d1: 'Dr1', d2: 'Dr2', lout: 'Lout', lo2: 'Lo2' })
    return {
      size: [1040, 430],
      place: {
        Q1: { draw: (b) => mosfetV('Q1', b, 130, 128, 'right', true) },
        Q2: { draw: (b) => mosfetV('Q2', b, 130, 246, 'right', true) },
        Q3: { draw: (b) => mosfetV('Q3', b, 280, 128, 'right', true) },
        Q4: { draw: (b) => mosfetV('Q4', b, 280, 246, 'right', true) },
        T1: { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('Dr3') || present.has('Lo2') ? undefined : 'right', labelDy: -70 }) },
        Crc_pri: { draw: (b) => capV('Crc_pri', b, 168, 270, 'right') },
        Rrc_pri: { draw: (b) => resH('Rrc_pri', b, 220, 300, 'below') },
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: [280, 80], via: [[60, 80]] },
        { from: '@src.p1', to: [280, 340], via: [[60, 340]] },
        { from: 'Q1.drain', to: [130, 80] },
        { from: 'Q1.source', to: 'Q2.drain' },                               // leg-A mid
        { from: 'Q2.source', to: [130, 340] },
        { from: 'Q3.drain', to: [280, 80] },
        { from: 'Q3.source', to: 'Q4.drain' },                               // leg-B mid
        { from: 'Q4.source', to: [280, 340] },
        // leg-A mid → primary start, crossing leg B high in its window (as psfb's tank does)
        { from: [130, 200], to: 'T1.p0', via: [[270, 200], [270, 175], [300, 175], [300, 150]] },
        { from: 'T1.p1', to: [280, 210], via: [[tx - 10, 270], [tx - 40, 270], [tx - 40, 210]] },
        { from: 'Crc_pri.p0', to: [168, 200] },
        { from: 'Crc_pri.p1', to: 'Rrc_pri.p0', via: [[168, 300]] },
        { from: 'Rrc_pri.p1', to: [280, 210], via: [[240, 300], [240, 210]] },
        ...sec.wires,
      ],
      synth: (b) => [
        srcDC(60, 175), gnd(110, 340), ...sec.synthEls(b),
        sig(104, 128, 'g1'), sig(104, 246, 'g2'), sig(254, 128, 'g3'), sig(254, 246, 'g4'),
        ctrlIC(b, 90, 385, ['g1', 'g2', 'g3', 'g4']),
      ],
    }
  },
  // ── resonant: LCC (series Lr–Cs, parallel Cp on the primary or the secondary) ──
  lcc: (present, tas) => lccSchematic(present, lccParallelSide(tas), present.has('Q3')),
  // ── bridge: phase-shifted full bridge ─────────────────────────────────────
  psfb: (present) => {
    // tx=460: between the leg-C column (whose QD ref needs 30 px) and T1 stands the primary snubber, across the winding.
    const tx = 460, ty = 195, h = 90
    const sec = secondaryFrag(present, tx, ty, h,
      { fb: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], d1: 'Dr1', d2: 'Dr2', lout: 'Lout', lo2: 'Lo2' })
    return {
      size: [1140, 430],
      place: {
        QA: { draw: (b) => mosfetV('QA', b, 130, 128, 'right', true) },
        QB: { draw: (b) => mosfetV('QB', b, 130, 246, 'right', true) },
        QC: { draw: (b) => mosfetV('QC', b, 280, 128, 'right', true) },
        QD: { draw: (b) => mosfetV('QD', b, 280, 246, 'right', true) },
        Lr: { draw: (b) => indH('Lr', b, 228, 200) },
        // Centred and raised: at a +130 offset the value parked over the rectifier, nearer Dr1 than T1.
        T1: { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('Dr3') || present.has('Lo2') ? undefined : 'right', labelDy: -70 }) },
        Crc_pri: { draw: (b) => capV('Crc_pri', b, 370, 185, 'right') },
        Rrc_pri: { draw: (b) => resV('Rrc_pri', b, 370, 250, 'right') },
        // Secondary bleeders, full-bridge only (Psfb.cpp adds them with Dr3/Dr4). Labelled left: on the
        // right the block had to clear Dr3's column and ended up across another part's wire.
        Rbsa: { draw: (b) => resV('Rbsa', b, tx + 50, 310, 'left') },
        Rbsb: { draw: (b) => resV('Rbsb', b, tx + 260, 310, 'left') },
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: [280, 80], via: [[60, 80]] },
        { from: '@src.p1', to: [280, 340], via: [[60, 340]] },
        { from: 'QA.drain', to: [130, 80] },
        { from: 'QA.source', to: 'QB.drain' },                               // leg-A mid
        { from: 'QB.source', to: [130, 340] },
        { from: 'QC.drain', to: [280, 80] },
        { from: 'QC.source', to: 'QD.drain' },                               // leg-C mid
        { from: 'QD.source', to: [280, 340] },
        // The tank crosses the leg-C column to reach T1, and where it crosses decides whether the
        // drawing is readable: at y=200 it crossed 10 px above midC's junction dot, so the Lr→T1 wire
        // and the switch node read as one three-way node. Cross high in the QC/QD window instead.
        { from: [130, 200], to: 'Lr.p0' },
        { from: 'Lr.p1', to: 'T1.p0', via: [[270, 200], [270, 175], [300, 175], [300, 150]] },
        // primary return enters midC from the right at its own y-band, clear of QD's source-to-gnd drop
        { from: 'T1.p1', to: [280, 210], via: [[tx - 10, 300], [320, 300], [320, 210]] },
        // RC snubber across the winding, on Lr's far side; absent when Lr is the transformer's own leakage
        ...(present.has('Crc_pri') ? [
          { from: 'Crc_pri.p0', to: [370, 150] },
          { from: 'Crc_pri.p1', to: 'Rrc_pri.p0' },
          { from: 'Rrc_pri.p1', to: [370, 300] },
        ] : []),
        ...sec.wires,
        ...(present.has('Rbsa') ? [
          { from: 'Rbsa.p0', to: [tx + 50, ty] },
          { from: 'Rbsa.p1', to: [tx + 90, 330], via: [[tx + 50, 330]] },
          { from: 'Rbsb.p0', to: [tx + 204, 240], via: [[tx + 260, 240]] },
          { from: 'Rbsb.p1', to: [tx + 260, 330] },
        ] : []),
      ],
      synth: (b) => [
        srcDC(60, 175), gnd(110, 340), ...sec.synthEls(b),
        sig(104, 128, 'gA'), sig(104, 246, 'gB'), sig(254, 128, 'gC'), sig(254, 246, 'gD'),
        ctrlIC(b, 90, 385, ['gA', 'gB', 'gC', 'gD']),
      ],
    }
  },
  // ── bridge: phase-shifted half bridge (3-level NPC) ───────────────────────
  pshb: (present) => {
    const tx = 540, ty = 240, h = 90
    const sec = secondaryFrag(present, tx, ty, h,
      { fb: ['Dr1', 'Dr3', 'Dr2', 'Dr4'], d1: 'Dr1', d2: 'Dr2', lout: 'Lout', lo2: 'Lo2' })
    return {
      size: [1140, 460],
      place: {
        CsHi: { draw: (b) => capV('CsHi', b, 150, 90, 'left', -22) },      // -22 to align with CsLo below it
        // Labelled left, clear of DC2's lane and of the source glyph: on the right the value ran into
        // the g3 flag, and nudging it back 10 px printed the name across the cap's own plates.
        CsLo: { draw: (b) => capV('CsLo', b, 150, 260, 'left', -22) },
        S1:   { draw: (b) => mosfetV('S1', b, 266, 100, 'right', true) },
        S2:   { draw: (b) => mosfetV('S2', b, 266, 180, 'right', true) },
        S3:   { draw: (b) => mosfetV('S3', b, 266, 270, 'right', true) },
        S4:   { draw: (b) => mosfetV('S4', b, 266, 350, 'right', true) },
        DC1:  { draw: (b) => diode('DC1', b, 192, 140, 'right', 'above', false, 4) },
        // DC2 sits a column left with its label ABOVE: at x=200 with a label below, its VF value was
        // printed across the earth rail and into S4's body.
        DC2:  { draw: (b) => diode('DC2', b, 192, 310, 'left', 'above', false, 4) },
        Lr:   { draw: (b) => indH('Lr', b, 350, 210) },
        T1:   { draw: (b) => xfmr('T1', b, tx, ty, { h, ct: present.has('Dr3') || present.has('Lo2') ? undefined : 'right', labelDy: -24 }) },
        Crc_pri: { draw: (b) => capV('Crc_pri', b, 450, 235, 'right') },
        Rrc_pri: { draw: (b) => resV('Rrc_pri', b, 450, 280, 'right') },
        ...sec.place,
      },
      wires: [
        { from: '@src.p0', to: [150, 70], via: [[60, 70]] },
        { from: '@src.p1', to: [190, 340], via: [[60, 340]] },              // primary return (ends at S4's column)
        { from: 'CsHi.p0', to: [150, 70] },
        { from: 'CsHi.p1', to: 'CsLo.p0' },                                 // split-bus neutral
        { from: 'CsLo.p1', to: [150, 340] },
        { from: 'S1.drain', to: [150, 70], via: [[266, 70]] },
        { from: 'S1.source', to: 'S2.drain' },
        // bridge_a taps the TOP of the S2/S3 window: the primary return crosses this column at y=235 on
        // its way to the neutral, and with the node in the middle the crossing sat 10 px under the
        // junction dot — the return read as tied to the switch node, the exact short the clamp diodes
        // exist to avoid.
        { from: 'S2.source', to: [266, 210] },
        { from: 'S3.drain', to: [266, 210] },
        { from: 'S3.source', to: 'S4.drain' },
        // S4 straddles the y=340 return, so its source reaches the rail's end BELOW the device
        { from: 'S4.source', to: [190, 340], via: [[266, 400], [190, 400]] },
        // clamp diodes tie the inner nodes to the neutral
        { from: 'DC1.anode', to: [150, 140] },
        { from: 'DC1.cathode', to: [266, 140] },
        { from: 'DC2.cathode', to: [150, 170], via: [[120, 310], [120, 170]] },   // up a CLEAR lane: at x=150 it ran through CsLo's body
        { from: 'DC2.anode', to: [266, 310] },
        // stack output → series Lr → primary; primary return → the neutral
        { from: [266, 210], to: 'Lr.p0' },
        { from: 'Lr.p1', to: 'T1.p0', via: [[440, 210], [440, 195]] },
        { from: 'T1.p1', to: [150, 235], via: [[tx - 10, 300], [296, 300], [296, 235]] },
        // real RC snubber across the primary, in its own column with the labels toward the clear gap
        { from: 'Crc_pri.p0', to: [450, 195] },
        { from: 'Crc_pri.p1', to: 'Rrc_pri.p0' },
        ...sec.wires,
      ],
      synth: (b) => [
        srcDC(60, 180), gnd(110, 340), ...sec.synthEls(b),
        sig(240, 100, 'g1'), sig(240, 180, 'g2'), sig(240, 270, 'g3'), sig(240, 350, 'g4'),
        ctrlIC(b, 90, 400, ['g1', 'g2', 'g3', 'g4']),
      ],
    }
  },
  // ── bridge: LLC and SRC resonant half bridges ─────────────────────────────
  llc: resonantHalfBridge,
  src: resonantHalfBridge,
  // ── bridge: dual active bridge ────────────────────────────────────────────
  dab: () => {
    const top = 90, gy = 300, mid = 195
    // one bridge leg: hi FET (rail → mid) + lo FET (mid → return) at column x, with its balancing
    // divider in a clear lane at bx. bdx nudges the bias labels off a lane that would cross them.
    const leg = (qh, ql, rh, rl, x, bx, qdx = 0, bdx = 0) => {
      const bside = bx < x ? 'left' : 'right'
      return {
        place: {
          [qh]: { draw: (b) => mosfetV(qh, b, x, 140, 'right', true, false, qdx) },
          [ql]: { draw: (b) => mosfetV(ql, b, x, 250, 'right', true, false, qdx) },
          [rh]: { draw: (b) => resV(rh, b, bx, 140, bside, bdx) },
          [rl]: { draw: (b) => resV(rl, b, bx, 250, bside, bdx) },
        },
        wires: [
          { from: `${qh}.drain`, to: [x, top] },
          { from: `${qh}.source`, to: [x, mid] },
          { from: `${ql}.drain`, to: [x, mid] },
          { from: `${ql}.source`, to: [x, gy] },
          { from: `${rh}.p0`, to: [bx, top] },
          { from: `${rh}.p1`, to: [bx, mid] },
          { from: `${rl}.p0`, to: [bx, mid] },
          { from: `${rl}.p1`, to: [bx, gy] },
          { from: [Math.min(bx, x), mid], to: [Math.max(bx, x), mid] },
        ],
        synthEls: () => [sig(x - 26, 140, 'g' + qh.slice(-1)), sig(x - 26, 250, 'g' + ql.slice(-1))],
      }
    }
    const frag = merge(
      leg('QA', 'QB', 'RbiasA_hi', 'RbiasA_lo', 230, 130),
      // +14: QD's ref sat on the snubber drop at x=370. The bias lane runs at 410, not 450: at 450 the
      // labels reached the Lr→p0 riser and nudging them left printed them through their own zigzags.
      leg('QC', 'QD', 'RbiasC_hi', 'RbiasC_lo', 350, 410, 14, 0),
      leg('QE', 'QF', 'RbiasE_hi', 'RbiasE_lo', 770, 700),
      leg('QG', 'QH', 'RbiasG_hi', 'RbiasG_lo', 890, 990, 0, 14),   // +14: the bias labels sat on Cout's column
      {
        place: {
          Lr: { draw: (b) => indH('Lr', b, 528, 380, 'below') },
          T1: { draw: (b) => xfmr('T1', b, 570, mid, { h: 80, labelDy: -26 }) },
          Cout: { draw: (b) => capV('Cout', b, 1010, mid) },
        },
        wires: [
          { from: '@src.p0', to: [410, top], via: [[50, top]] },     // rails span both primary legs + bias lanes
          { from: '@src.p1', to: [410, gy], via: [[50, gy]] },
          // series Lr: midA → down a clean column at 270 (x=230 would pass through QB's source-to-gnd
          // junction dot) → Lr → up a clear column at 520 (x=560 would run through T1's p1) → T1 p0
          { from: [230, mid], to: 'Lr.p0', via: [[270, mid], [270, 380]] },
          { from: 'Lr.p1', to: 'T1.p0', via: [[556, 360], [520, 360], [520, 155]] },
          { from: 'T1.p1', to: [350, 215], via: [[540, 235], [540, 215]] },   // clear of RbiasC_lo's body
          // T1 sec-top → midE ; T1 sec-bot → midG, each approached horizontally at mid level
          { from: 'T1.s0', to: [700, mid], via: [[600, 155], [600, mid]] },
          { from: 'T1.s1', to: [890, mid], via: [[620, 235], [620, 340], [820, 340], [820, mid]] },   // x=820, not 840: that riser ran through the gH gate flag
          // output rails span the secondary bias lanes → Cout ∥ load → VOUT
          { from: [700, top], to: '@port.VOUT', via: [[1150, top]] },
          { from: [700, gy], to: [1090, gy] },
          { from: 'Cout.p0', to: [1010, top] },
          { from: 'Cout.p1', to: [1010, gy] },
        ],
        synthEls: (b) => [
          srcDC(50, 190), gnd(50, gy), isoGnd(960, gy), loadR(1090, mid, top, gy), port(1150, top, 'VOUT'),
          // U1 sits at x=180, NOT 300: centred on 300 the midA → Lr lane runs straight across its top,
          // reading as if the primary mid-node landed on the PWM.
          ctrlIC(b, 180, 415, ['gA', 'gB', 'gC', 'gD']),
          icBox('UDR', b, 830, 415, 70, 76, [], ['gE', 'gF', 'gG', 'gH'], 'SR DRV'),
        ],
      },
    )
    return { size: [1300, 470], place: frag.place, wires: frag.wires, synth: (b) => frag.synthEls(b) }
  },
  // ── bridge: CLLC / CLLLC (bidirectional resonant, SR output bridge) ───────
  cllc: (present) => cllcLike(present, ['Qa', 'Qb', 'Qc', 'Qd']),
  clllc: (present) => cllcLike(present, ['QE', 'QF', 'QG', 'QH']),
  // ── PFC: single-phase boost power-factor corrector ────────────────────────
  pfc: (present) => {
    const filt = present.has('Fsub_nL')
    const frag = merge({
    place: {
      // -30y: at y=197 the value sat on the bus lane; shifted left it landed on the VAC source
      D1: { draw: (b) => diode('D1', b, 180, 197, 'up', 'left', false, 0, -30) },
      D3: { draw: (b) => diode('D3', b, 180, 273, 'up', 'left') },
      D2: { draw: (b) => diode('D2', b, 250, 197, 'up') },
      D4: { draw: (b) => diode('D4', b, 250, 273, 'up', 'above', false, 29) },   // +29: the VF value sat on the riser at x=290
      Rref: { draw: (b) => resV('Rref', b, 130, 340, 'left', -25) },             // -25: the label sat on the reference riser
      Rsense: { draw: (b) => resH('Rsense', b, 280, 150, 'above') },
      L: { draw: (b) => indH('L', b, 340, 150) },
      SW: { draw: (b) => mosfetV('SW', b, 410, 225) },
      D5: { draw: (b) => diode('D5', b, 480, 150, 'right') },
      Cout: { draw: (b) => capV('Cout', b, 560, 235) },
      Rv1: { draw: (b) => resV('Rv1', b, 700, 190, 'right') },                   // 'right': on the left the labels sat on the load column
      Rv2: { draw: (b) => resV('Rv2', b, 700, 262, 'right') },
      Iv:  { draw: (b) => icBox('Iv', b, 160, 460, 60, 56, ['vs'], ['iv'], '∫') },
      Sgv: { draw: (b) => icBox('Sgv', b, 300, 460, 60, 56, ['iv', 'vs'], ['gv'], 'EA') },
      Mv:  { draw: (b) => icBox('Mv', b, 440, 460, 60, 56, ['busP', 'gv'], ['vth'], '×') },
      Cmp: { draw: (b) => icBox('Cmp', b, 580, 460, 60, 56, [sensed(present, 'nL'), 'vth'], ['g'], 'PWM') },
    },
    wires: [
      // full-bridge line rectifier: acLine into the D1/D2 midpoints, acNeutral wrapping under it
      { from: '@src.p0', to: [180, 235], via: [[120, 185], [120, 235]] },
      { from: '@src.p1', to: [250, 235], via: [[95, 215], [95, 360], [290, 360], [290, 235]] },
      { from: 'D1.anode', to: [180, 235] },
      { from: 'D1.cathode', to: [180, 150] },
      { from: 'D3.cathode', to: [180, 235] },
      { from: 'D3.anode', to: [180, 320] },
      { from: 'D2.anode', to: [250, 235] },
      { from: 'D2.cathode', to: [250, 150] },
      { from: 'D4.cathode', to: [250, 235] },
      { from: 'D4.anode', to: [250, 320] },
      { from: [180, 150], to: 'Rsense.p0', via: [[260, 150]] },                 // rectified bus
      // return rail — it starts at Rref's column, not at the bridge, so the reference bleeder reaches it
      { from: 'Rref.p0', to: [700, 320] },
      // boost cell: bus → Rsense (current shunt) → L → switch node; SW shunt, D5 into the bus cap
      { from: 'Rsense.p1', to: 'L.p0' },
      { from: 'L.p1', to: 'D5.anode' },
      { from: 'SW.drain', to: [410, 150] },
      { from: 'SW.source', to: [410, 320] },
      { from: 'D5.cathode', to: '@port.VBUS', via: [[740, 150]] },
      { from: 'Cout.p0', to: [560, 150] },
      { from: 'Cout.p1', to: [560, 320] },
      // output-voltage divider feeding the control law (vout → Rv1 → vs → Rv2 → gnd), in its own lane
      { from: 'Rv1.p0', to: [700, 150] },
      { from: 'Rv1.p1', to: 'Rv2.p0' },
      { from: 'Rv2.p1', to: [700, 320] },
    ],
    synthEls: (b) => [
      srcAC(70, 200, 'VAC'), gnd(180, 320), loadR(630, 235, 150, 320, 21), port(740, 150, 'VBUS'),
      sig(255, 150, 'busP', 'down', 10), sig(303, 150, 'nL', 'down'),   // +10: the flag text sat on D2's riser
      sig(700, 226, 'vs', 'right'), sig(384, 225, 'g'),
      txt(60, 405, 'CONTROL — average-current-mode PFC law', 'sch-blk', 'start'),
      ctrlIC(b, 740, 460, ['g'], 'U1', 'CTRL'),
      ...(filt ? [txt(60, 525, 'CURRENT SENSE — first-order low-pass of iL·Rsense (τ = 0.01/fsw)', 'sch-blk', 'start')] : []),
    ],
    }, filt ? senseFilterRow('busP', 'nL', 580, 160, 200) : {})
    return { size: [880, filt ? 640 : 520], place: frag.place, wires: frag.wires, synth: (b) => frag.synthEls(b) }
  },
  // ── PFC: three-phase Vienna rectifier ─────────────────────────────────────
  vienna: (present) => {
    const busP = 60, neu = 270, busN = 340, X = 130
    const filt = ['a', 'b', 'c'].every((ph) => present.has(`Fsub_nl${ph}`))
    const cols = [{ x: 155, ph: 'a' }, { x: 365, ph: 'b' }, { x: 575, ph: 'c' }]
    // One phase leg: phase-in → Rs (current shunt) → L → node X, with Dp↑ to busP and Dn↑ from busN,
    // plus the bidirectional midpoint switch (SW+SQ, common source) clamping X to the neutral rail.
    const leg = ({ x, ph }) => {
      const sx = x + 48
      return {
        place: {
          [`Rs${ph}`]: { draw: (b) => resV(`Rs${ph}`, b, x - 48, 435, 'left') },
          [`L${ph}`]:  { draw: (b) => indV(`L${ph}`, b, x - 48, 375, 'left') },
          [`Dp${ph}`]: { draw: (b) => diode(`Dp${ph}`, b, x, 95, 'up') },
          [`Dn${ph}`]: { draw: (b) => diode(`Dn${ph}`, b, x, 300, 'up') },
          [`SW${ph}`]: { draw: (b) => mosfetV(`SW${ph}`, b, sx, 160, 'right', true) },
          [`SQ${ph}`]: { draw: (b) => mosfetV(`SQ${ph}`, b, sx, 220, 'right', true, true) },   // flipped: common source with SW
        },
        wires: [
          { from: `@port.${ph}`, to: `Rs${ph}.p1` },
          { from: `Rs${ph}.p0`, to: `L${ph}.p1` },
          { from: `L${ph}.p0`, to: [x, X], via: [[x - 48, X]] },
          { from: `Dp${ph}.cathode`, to: [x, busP] },
          { from: `Dp${ph}.anode`, to: [x, X] },
          { from: `Dn${ph}.cathode`, to: [x, X] },
          { from: `Dn${ph}.anode`, to: [x, busN] },
          { from: [x, X], to: `SW${ph}.drain`, via: [[sx, X]] },
          { from: `SW${ph}.source`, to: `SQ${ph}.source` },
          { from: `SQ${ph}.drain`, to: [sx, neu] },
        ],
        synthEls: () => [
          port(x - 48, 462, ph, 'start'),
          sig(x - 48, 410, `nl${ph}`, 'right'),
          sig(sx - 26, 160, `g${ph}`, 'left', -10), sig(sx - 26, 220, `g${ph}`, 'left', -10),   // -10: the flags sat on the Dn riser
        ],
      }
    }
    // per-phase current-loop block chain (Gvm/Sub/Sum/Add/Mul/Cmp), nets by label per viennaControl; the row below it
    // makes the line's polarity (+1 / −1, low-passed) that Mul takes
    const phaseRow = (ph, y) => ({
      place: {
        [`Gvm${ph}`]: { draw: (b) => icBox(`Gvm${ph}`, b, 150, y, 60, 56, [ph, 'gcond'], [`gvp${ph}`], '×') },
        [`Sub${ph}`]: { draw: (b) => icBox(`Sub${ph}`, b, 305, y, 60, 56, [sensed(present, `nl${ph}`), ph], [`nmp${ph}`], '−') },
        [`Sum${ph}`]: { draw: (b) => icBox(`Sum${ph}`, b, 460, y, 60, 56, [`nmp${ph}`, `gvp${ph}`], [`err${ph}`], 'Σ') },
        [`Add${ph}`]: { draw: (b) => icBox(`Add${ph}`, b, 615, y, 60, 56, [`err${ph}`, 'bal'], [`errp${ph}`], '+') },
        [`Mul${ph}`]: { draw: (b) => icBox(`Mul${ph}`, b, 770, y, 60, 56, [`pol${ph}`, `errp${ph}`], [`m${ph}`], '×') },
        [`Cmp${ph}`]: { draw: (b) => icBox(`Cmp${ph}`, b, 925, y, 60, 56, [`m${ph}`, 'gnd'], [`g${ph}`], 'PWM') },
        [`Pos${ph}`]:    { draw: (b) => icBox(`Pos${ph}`, b, 150, y + 80, 60, 56, [ph, 'gnd'], [`pos${ph}`], '> 0') },
        [`Neg${ph}`]:    { draw: (b) => icBox(`Neg${ph}`, b, 305, y + 80, 60, 56, ['gnd', ph], [`neg${ph}`], '< 0') },
        [`Sgn${ph}`]:    { draw: (b) => icBox(`Sgn${ph}`, b, 460, y + 80, 60, 56, [`pos${ph}`, `neg${ph}`], [`sgn${ph}`], '−') },
        [`PolErr${ph}`]: { draw: (b) => icBox(`PolErr${ph}`, b, 615, y + 80, 60, 56, [`sgn${ph}`, `pol${ph}`], [`pe${ph}`], '−') },
        [`PolInt${ph}`]: { draw: (b) => icBox(`PolInt${ph}`, b, 770, y + 80, 60, 56, [`pe${ph}`], [`pol${ph}`], '∫/τ') },
      },
    })
    const frag = merge(
      ...cols.map(leg), phaseRow('a', 650), phaseRow('b', 810), phaseRow('c', 970),
      // per-phase current-sense filters, one row each below the current loops they feed
      ...(filt ? [senseFilterRow('a', 'nla', 1160), senseFilterRow('b', 'nlb', 1240), senseFilterRow('c', 'nlc', 1320)] : []),
      {
        place: {
          Cp: { draw: (b) => capV('Cp', b, 720, 165, 'right') },
          Cn: { draw: (b) => capV('Cn', b, 720, 305, 'right') },
          Rload: { draw: (b) => resV('Rload', b, 790, 200, 'right') },
          Svs:   { draw: (b) => icBox('Svs', b, 150, 560, 60, 56, ['busP', 'busN'], ['vbus'], 'G') },
          Ivolt: { draw: (b) => icBox('Ivolt', b, 305, 560, 60, 56, ['vbus'], ['vint'], '∫') },
          Sg:    { draw: (b) => icBox('Sg', b, 460, 560, 60, 56, ['vint', 'vbus'], ['gcond'], 'EA') },
          Simb:  { draw: (b) => icBox('Simb', b, 615, 560, 60, 56, ['busP', 'busN'], ['imb'], '+') },
          Ibal:  { draw: (b) => icBox('Ibal', b, 770, 560, 60, 56, ['imb'], ['balI'], '∫') },
          Sbal:  { draw: (b) => icBox('Sbal', b, 925, 560, 60, 56, ['balI', 'imb'], ['bal'], 'PI') },
        },
        wires: [
          // busP / neutral / busN — each spans exactly its own junctions
          { from: [155, busP], to: '@port.BUS+', via: [[850, busP]] },
          { from: [203, neu], to: [720, neu] },
          { from: [155, busN], to: '@port.BUS−', via: [[850, busN]] },
          { from: 'Cp.p0', to: [720, busP] },
          { from: 'Cp.p1', to: [720, neu] },
          { from: 'Cn.p0', to: [720, neu] },
          { from: 'Cn.p1', to: [720, busN] },
          { from: 'Rload.p0', to: [790, busP] },
          { from: 'Rload.p1', to: [790, busN] },
        ],
        synthEls: (b) => [
          port(850, busP, 'BUS+'), port(850, busN, 'BUS−'),
          txt(196, 264, 'N', 'sch-port', 'end'),
          sig(770, busP, 'busP', 'up'), sig(770, busN, 'busN', 'down'),
          txt(60, 505, 'CONTROL — bus-voltage + balance loops, per-phase current loops', 'sch-blk', 'start'),
          ctrlIC(b, 925, 200, ['ga', 'gb', 'gc'], 'U1', 'CTRL'),
          ...(filt ? [txt(60, 1105, 'CURRENT SENSE — first-order low-pass of each iL·Rs (τ = 0.01/fsw)', 'sch-blk', 'start')] : []),
        ],
      },
    )
    return { size: [1010, filt ? 1380 : 1100], place: frag.place, wires: frag.wires, synth: (b) => frag.synthEls(b) }
  },
  // ── non-isolated: buck ────────────────────────────────────────────────────
  buck: {
    size: [720, 300],
    place: {
      Q1:   { draw: (b) => mosfetH('Q1', b, 180, 80) },
      L1:   { draw: (b) => indH('L1', b, 348, 80) },
      D1:   { draw: (b) => diode('D1', b, 240, 150, 'up', 'right') },        // diode variant
      Q2:   { draw: (b) => mosfetV('Q2', b, 240, 150, 'right', true) },      // synchronous variant
      Cout: { draw: (b) => capV('Cout', b, 430, 150) },
    },
    wires: [
      { from: '@src.p0', to: 'Q1.drain', via: [[70, 80]] },                  // Vin+ rail → high-side switch
      { from: '@src.p1', to: [520, 220], via: [[70, 220]] },                 // return rail → load bottom
      { from: 'Q1.source', to: 'L1.p0' },                                    // switch node (the rectifier taps it)
      { from: 'L1.p1', to: '@port.VOUT', via: [[600, 80]] },                 // Vout rail (Cout + load tap it)
      { from: 'Cout.p0', to: [430, 80], needs: ['Cout'] },
      { from: 'Cout.p1', to: [430, 220], needs: ['Cout'] },
      // free-wheeling path: a diode, or the low-side FET with its body diode drawn beside it
      { from: 'D1.cathode', to: [240, 80], needs: ['D1'] },
      { from: 'D1.anode', to: [240, 220], needs: ['D1'] },
      { from: 'Q2.drain', to: [240, 80], needs: ['Q2'] },
      { from: 'Q2.source', to: [240, 220], needs: ['Q2'] },
      { from: 'D2.cathode', to: [290, 80], needs: ['Q2'] },
      { from: 'D2.anode', to: [290, 220], needs: ['Q2'] },
    ],
    synth: (b, present) => [
      srcDC(70, 150), loadR(520, 150, 80, 220), gnd(300, 220), port(600, 80, 'VOUT'),
      // Q2's intrinsic body diode is a TAS component with role bodyDiode — real, and filtered out of the
      // BOM precisely because it is intrinsic, so it is drawn here rather than placed as a CIAS brick.
      ...(present.has('Q2') ? [diode('D2', b, 290, 150, 'up', 'right', true), sig(214, 150, 'g2')] : []),
      sig(180, 106, 'g1', 'down'),
      ctrlIC(b, 640, 220, present.has('Q2') ? ['g1', 'g2'] : ['g1']),
    ],
  },
  flyback: {
    size: [840, 350],
    // CIAS ref -> { draw(bom) }. The symbol registers its own terminals while drawing, so the wiring
    // below names them ('Q1.drain') instead of repeating their coordinates.
    place: {
      Cin:   { draw: (b) => capV('Cin', b, 150, 165, 'left') },
      // Diode clamp: Dclmp passes the leakage's energy up to Cclmp, and Rclmp burns it.
      Cclmp: { draw: (b) => capV('Cclmp', b, 225, 98, 'left') },
      Rclmp: { draw: (b) => resV('Rclmp', b, 262, 98, 'right') },
      Dclmp: { draw: (b) => diode('Dclmp', b, 245, 160, 'up', 'left') },
      Cres:  { draw: (b) => capV('Cres', b, 285, 215, 'left') },     // QRM only — absent in CCM/DCM/BCM
      T1:    { draw: (b) => xfmr('T1', b, 340, 140, { opp: true, labelDy: -30 }) },
      // +14: the secondary return runs down x=270, straight through "Q1" and its RDS(on) value.
      Q1:    { draw: (b) => mosfetV('Q1', b, 330, 228, 'right', false, false, 14) },
      D1:    { draw: (b) => diode('D1', b, 440, 90, 'right') },
      Cout:  { draw: (b) => capV('Cout', b, 550, 180) },
    },
    // Net-realizing wires. Ends name terminals; `via` carries the corners. `needs` gates each on the
    // presence of its owning CIAS components, so removing a component (e.g. Cres outside QRM) drops its
    // wiring automatically. Junction dots are derived from these routes, never listed.
    wires: [
      { from: '@src.p0', to: 'T1.p0', via: [[70, 70], [330, 70]] },                    // Vin+ rail → T1 primary_start
      { from: '@src.p1', to: 'Q1.source', via: [[70, 260], [330, 260]] },              // primary return rail (earth side)
      { from: 'Cin.p0', to: [150, 70], via: [], needs: ['Cin'] },                      // Cin top → Vin rail
      { from: 'Cin.p1', to: [150, 260], needs: ['Cin'] },                              // Cin bottom → return rail
      { from: 'T1.p1', to: 'Q1.drain', needs: ['T1', 'Q1'] },                          // primary_end → drain (sw)
      { from: 'Cclmp.p0', to: [225, 70], needs: ['Cclmp'] },                           // clamp → Vin rail
      { from: 'Rclmp.p0', to: [262, 70], needs: ['Rclmp'] },
      { from: 'Cclmp.p1', to: 'Rclmp.p1', via: [[225, 130], [262, 130]], needs: ['Cclmp', 'Rclmp'] },
      { from: 'Dclmp.cathode', to: [245, 130], needs: ['Dclmp'] },
      { from: 'Dclmp.anode', to: [330, 195], via: [[245, 195]], needs: ['Dclmp'] },    // sw node → clamp diode
      { from: 'Cres.p1', to: [285, 260], needs: ['Cres'] },                            // Cres bottom → return rail
      { from: 'T1.s0', to: 'D1.anode', via: [[350, 90]], needs: ['T1', 'D1'] },        // secondary_end → D1 anode
      { from: 'D1.cathode', to: '@port.VOUT', via: [[740, 90]], needs: ['D1'] },       // D1 cathode → Vout rail → port
      { from: 'T1.s1', to: '@port.RTN', via: [[350, 268]], needs: ['T1'] },            // secondary_start → return rail → port
      { from: 'Cout.p0', to: [550, 90], needs: ['Cout'] },                             // Cout top → Vout rail
      { from: 'Cout.p1', to: [550, 268], needs: ['Cout'] },                            // Cout bottom → sec return rail
    ],
    // Non-CIAS glyphs synthesized around the bricks — the dual of what the TAS assembler adds: the
    // input source, the output load (Rload = Vout^2/Pout), primary earth, the isolated secondary
    // return + Vout ports, and the gate-drive net-label + controller IC. Each registers its own
    // terminals, so the wires above reach them by name too.
    synth: (b) => [
      srcDC(70, 160), loadR(640, 180, 90, 268), gnd(180, 260),
      port(740, 90, 'VOUT'), port(740, 268, 'RTN'),
      sig(304, 228, 'g1', 'down'), ctrlIC(b, 480, 315, ['g1']),
    ],
  },
}

// Can this topology be drawn? Every one can (ABT #684) — the test remains so that adding a topology
// without a layout fails loudly at the call sites rather than rendering nothing.
// ── interleaved buck / boost (ABT #1437) ─────────────────────────────────────
// config.phaseCount = N replicates the switching cell as <ref>_<k>. One ROW per phase between a shared Vin
// bus on the left and a shared Vout bus on the right; each phase returns to its own ground glyph (all @gnd
// glyphs are one net), so no rail has to cross another phase's parts. The phase count is read off the
// CIAS (how many Q1_<k> it carries), never off a config value.
const phaseCountOf = (present) => { let n = 0; while (present.has(`Q1_${n + 1}`)) n++; return n }
const ROW = 130, Y0 = 80

const interleavedBuck = (present) => {
  const N = phaseCountOf(present), sync = present.has('Q2_1')
  const yLast = Y0 + (N - 1) * ROW
  const place = { Cout: { draw: (b) => capV('Cout', b, 520, Y0 + 70) } }
  const wires = [
    { from: '@src.p0', to: [110, Y0], via: [[60, Y0]] },
    { from: '@src.p1', to: [60, Y0 + 100] },
    { from: [110, Y0], to: [110, yLast] },                                   // Vin bus
    { from: [440, Y0], to: [440, yLast] },                                   // Vout bus
    { from: [440, Y0], to: '@port.VOUT' },
    { from: 'Cout.p0', to: [520, Y0] },
    { from: 'Cout.p1', to: [520, Y0 + 130] },
  ]
  const synth = []
  const gates = []
  for (let k = 1; k <= N; k++) {
    const y = Y0 + (k - 1) * ROW
    place[`Q1_${k}`] = { draw: (b) => mosfetH(`Q1_${k}`, b, 180, y) }
    place[`L1_${k}`] = { draw: (b) => indH(`L1_${k}`, b, 360, y) }
    wires.push({ from: [110, y], to: `Q1_${k}.drain` }, { from: `Q1_${k}.source`, to: `L1_${k}.p0` },
               { from: `L1_${k}.p1`, to: [440, y] })
    if (sync) {
      place[`Q2_${k}`] = { draw: (b) => mosfetV(`Q2_${k}`, b, 250, y + 50, 'right', true) }
      wires.push({ from: `Q2_${k}.drain`, to: [250, y] }, { from: `Q2_${k}.source`, to: [250, y + 92] },
                 { from: `D2_${k}.cathode`, to: [320, y] }, { from: `D2_${k}.anode`, to: [320, y + 92] },
                 { from: [250, y + 92], to: [320, y + 92] })
      synth.push((b) => diode(`D2_${k}`, b, 320, y + 50, 'up', 'right', true), () => sig(224, y + 50, `g${k}b`),   // D2 at 320: clear of Q2's ref
                 () => gnd(250, y + 92))
      gates.push(`g${k}`, `g${k}b`)
    } else {
      place[`D1_${k}`] = { draw: (b) => diode(`D1_${k}`, b, 250, y + 50, 'up', 'right') }
      wires.push({ from: `D1_${k}.cathode`, to: [250, y] }, { from: `D1_${k}.anode`, to: [250, y + 92] })
      synth.push(() => gnd(250, y + 92))
      gates.push(`g${k}`)
    }
    synth.push(() => sig(180, y + 26, `g${k}`, 'down'))
  }
  return {
    size: [760, Y0 + N * ROW + 40],
    place, wires,
    synth: (b) => [srcDC(60, Y0 + 70), gnd(60, Y0 + 100), loadR(600, Y0 + 70, Y0, Y0 + 130), gnd(520, Y0 + 130),
                   gnd(600, Y0 + 130), port(680, Y0, 'VOUT'), ...synth.map((f) => f(b)),
                   ctrlIC(b, 660, Y0 + 230, gates)],
  }
}

// 150 px rows: Q2's ref sits BELOW it (y+70) and the next row's body diode D2 above ITS rail (y−40).
const interleavedBoost = (present) => {
  const ROW = 150
  const N = phaseCountOf(present), sync = present.has('Q2_1')
  const yLast = Y0 + (N - 1) * ROW
  const place = { Cout: { draw: (b) => capV('Cout', b, 540, Y0 + 70) } }
  const wires = [
    { from: '@src.p0', to: [110, Y0], via: [[60, Y0]] },
    { from: '@src.p1', to: [60, Y0 + 100] },
    { from: [110, Y0], to: [110, yLast] },                                   // Vin bus
    { from: [460, Y0], to: [460, yLast] },                                   // Vout bus
    { from: [460, Y0], to: '@port.VOUT' },
    { from: 'Cout.p0', to: [540, Y0] },
    { from: 'Cout.p1', to: [540, Y0 + 130] },
  ]
  const synth = []
  const gates = []
  for (let k = 1; k <= N; k++) {
    const y = Y0 + (k - 1) * ROW
    place[`L1_${k}`] = { draw: (b) => indH(`L1_${k}`, b, 170, y) }
    place[`Q1_${k}`] = { draw: (b) => mosfetV(`Q1_${k}`, b, 260, y + 50, 'right', true) }
    wires.push({ from: [110, y], to: `L1_${k}.p0` }, { from: `Q1_${k}.drain`, to: [260, y] },
               { from: `Q1_${k}.source`, to: [260, y + 92] })
    if (sync) {
      place[`Q2_${k}`] = { draw: (b) => mosfetH(`Q2_${k}`, b, 360, y, true, true, 'below') }
      wires.push({ from: `L1_${k}.p1`, to: `Q2_${k}.source` }, { from: `Q2_${k}.drain`, to: [460, y] },
                 { from: `D2_${k}.anode`, to: [334, y], via: [[334, y - 40]] },
                 { from: `D2_${k}.cathode`, to: [386, y], via: [[386, y - 40]] })
      synth.push((b) => diode(`D2_${k}`, b, 360, y - 40, 'right', 'above', true), () => sig(360, y + 26, `g${k}b`, 'down'))
      gates.push(`g${k}`, `g${k}b`)
    } else {
      place[`D1_${k}`] = { draw: (b) => diode(`D1_${k}`, b, 360, y, 'right') }
      wires.push({ from: `L1_${k}.p1`, to: `D1_${k}.anode` }, { from: `D1_${k}.cathode`, to: [460, y] })
      gates.push(`g${k}`)
    }
    synth.push(() => gnd(260, y + 92), () => sig(234, y + 50, `g${k}`))
  }
  return {
    size: [780, Y0 + N * ROW + 40],
    place, wires,
    synth: (b) => [srcDC(60, Y0 + 70), gnd(60, Y0 + 100), loadR(620, Y0 + 70, Y0, Y0 + 130), gnd(540, Y0 + 130),
                   gnd(620, Y0 + 130), port(700, Y0, 'VOUT'), ...synth.map((f) => f(b)),
                   ctrlIC(b, 680, Y0 + 230, gates)],
  }
}

// ── flying-capacitor multilevel buck / boost (ABT #1439) ─────────────────────
// config.levels = N stacks P = N−1 complementary pairs in ONE vertical column: QH P … QH1 from the top rail
// (Vin for a buck, Vout for a boost) down to the switch node, QL1 … QL P from the switch node to ground.
// Every inner node is a horizontal ROW, 80 px apart; Cf k joins row nh k to row nl k, so the flying
// capacitors nest around the switch node (Cf1 innermost) without a crossing. Body diodes DH k / DL k sit in
// a column of their own beside the FETs (annotations, as the synchronous buck's D2), gate flags to the
// left. The buck keeps the switch-node row free on the right for L1 → Vout, so its capacitors nest on the
// LEFT, between the Vin source and the stack; the boost brings L1 in from Vin on the left, so its capacitors
// nest on the RIGHT, before the Vout tail. The pair count is read off the CIAS (how many QH<k> it carries).
const fcmlPairsOf = (present) => { let n = 0; while (present.has(`QH${n + 1}`)) n++; return n }

const fcml = (present, boost) => {
  const P = fcmlPairsOf(present)
  if (P < 2 || !present.has(`QL${P}`)) throw new Error(`ciasSchematic fcml: expected matched QH/QL pairs, found ${P} QH and QL${P} ${present.has(`QL${P}`) ? 'present' : 'missing'}`)
  const PITCH = 80, Y0 = 70
  const yh = (k) => Y0 + (P - k) * PITCH          // row nh k: k = P is the top rail, k = 0 the switch node
  const yl = (k) => Y0 + (P + k) * PITCH          // row nl k: k = 0 the switch node, k = P ground
  const ysw = yh(0), yg = yl(P)
  // columns: switches xs, body diodes xd; buck caps nest leftwards from xs − 80, boost caps rightwards from xd + 70
  const xs = boost ? 290 : 230 + 70 * (P - 2), xd = xs + 60    // 60: a three-character FET ref ("QH1") overran a diode 50 px over
  const xc = (k) => (boost ? xd + 70 * k : xs - 10 - 70 * k)
  const place = {}, wires = [], synth = [], gates = []
  for (let k = 1; k <= P; k++) {
    const ych = yh(k - 1) - PITCH / 2, ycl = yl(k - 1) + PITCH / 2
    place[`QH${k}`] = { draw: (b) => mosfetV(`QH${k}`, b, xs, ych, 'right', true) }
    place[`QL${k}`] = { draw: (b) => mosfetV(`QL${k}`, b, xs, ycl, 'right', true) }
    wires.push({ from: `QH${k}.drain`, to: [xs, yh(k)] }, { from: `QH${k}.source`, to: [xs, yh(k - 1)] },
               { from: `QL${k}.drain`, to: [xs, yl(k - 1)] }, { from: `QL${k}.source`, to: [xs, yl(k)] },
               { from: `DH${k}.cathode`, to: [xd, yh(k)] }, { from: `DH${k}.anode`, to: [xd, yh(k - 1)] },
               { from: `DL${k}.cathode`, to: [xd, yl(k - 1)] }, { from: `DL${k}.anode`, to: [xd, yl(k)] })
    synth.push((b) => diode(`DH${k}`, b, xd, ych, 'up', 'right', true), (b) => diode(`DL${k}`, b, xd, ycl, 'up', 'right', true),
               () => sig(xs - 26, ych, `gh${k}`), () => sig(xs - 26, ycl, `gl${k}`))
    gates.push(`gh${k}`, `gl${k}`)
  }
  for (let k = 1; k < P; k++) {
    place[`Cf${k}`] = { draw: (b) => capV(`Cf${k}`, b, xc(k), ysw) }
    wires.push({ from: `Cf${k}.p0`, to: [xc(k), yh(k)] }, { from: `Cf${k}.p1`, to: [xc(k), yl(k)] },
               boost ? { from: [xs, yh(k)], to: [xc(k), yh(k)] } : { from: [xc(k), yh(k)], to: [xd, yh(k)] },
               boost ? { from: [xs, yl(k)], to: [xc(k), yl(k)] } : { from: [xc(k), yl(k)], to: [xd, yl(k)] })
  }
  const yMid = (ysw + yg) / 2, icH = Math.max(44, gates.length * 16 + 16)
  if (!boost) {
    // Vin on the left, its rail along the top; the switch node runs right through L1 into the Vout tail
    const xV = xc(P - 1) - 80, xL = xd + 100, xo = xL + 90, xR = xo + 80, xP = xR + 80
    place.L1 = { draw: (b) => indH('L1', b, xL, ysw) }
    place.Cout = { draw: (b) => capV('Cout', b, xo, yMid) }
    wires.push({ from: '@src.p0', to: [xV, Y0] }, { from: [xV, Y0], to: [xd, Y0] },
               { from: '@src.p1', to: [xV, yg] }, { from: [xV, yg], to: [xR, yg] },
               { from: [xs, ysw], to: 'L1.p0' }, { from: 'L1.p1', to: '@port.VOUT' },
               { from: 'Cout.p0', to: [xo, ysw] }, { from: 'Cout.p1', to: [xo, yg] })
    return {
      size: [xP + 160, yg + 50],
      place, wires,
      synth: (b) => [srcDC(xV, yMid), gnd(xs - 60, yg), loadR(xR, yMid, ysw, yg), port(xP, ysw, 'VOUT'),
                     ...synth.map((f) => f(b)), ctrlIC(b, xP + 60, yMid + (yg - yMid) / 2, gates)],
    }
  }
  // boost: Vin and L1 on the left into the switch node; the top rail is Vout, out to the right past the caps
  const xV = 70, xL = xV + 100, xo = xc(P - 1) + 90, xR = xo + 80, xP = xR + 80
  place.L1 = { draw: (b) => indH('L1', b, xL, ysw) }
  place.Cout = { draw: (b) => capV('Cout', b, xo, (Y0 + yg) / 2) }
  wires.push({ from: '@src.p0', to: 'L1.p0', via: [[xV, ysw]] }, { from: 'L1.p1', to: [xs, ysw] }, { from: [xs, ysw], to: [xd, ysw] },
             { from: '@src.p1', to: [xV, yg] }, { from: [xV, yg], to: [xR, yg] },
             { from: [xs, Y0], to: '@port.VOUT' },
             { from: 'Cout.p0', to: [xo, Y0] }, { from: 'Cout.p1', to: [xo, yg] })
  return {
    size: [xP + 160, yg + 50],
    place, wires,
    synth: (b) => [srcDC(xV, yMid), gnd(xs - 60, yg), loadR(xR, (Y0 + yg) / 2, Y0, yg), port(xP, Y0, 'VOUT'),
                   ...synth.map((f) => f(b)), ctrlIC(b, xP + 60, yMid, gates)],
  }
}

for (const [id, multi, boost] of [['buck', interleavedBuck, false], ['boost', interleavedBoost, true]]) {
  const single = LAYOUTS[id]
  LAYOUTS[id] = (present) => (present.has('Q1_1') ? multi(present) : present.has('QH1') ? fcml(present, boost) : single)
}

export function hasCiasSchematic(topologyId) { return topologyId in LAYOUTS || topologyId === EMI_FILTER_SCHEMATIC }

// EXACTLY what the app renders, plus the anchor pins the offline checkers need. Every gate must render
// through here: while a second, hand-authored generator existed, the audits measured IT rather than the
// product, and a label fix applied there never reached the user.
export function renderForAudit(topologyId, tas) {
  return renderCiasSchematicWithPins(topologyId, tas)
}

// What the app draws. Throws rather than return an unverified drawing.
export function renderVerifiedSchematic(topologyId, tas) {
  return renderCiasSchematic(topologyId, tas)
}

// Build the drawing ONCE: draw every present part with terminal recording on, resolve each wire against
// the terminals that drawing produced, derive the junction dots, and hand back the SVG together with
// every recorded terminal. Both public entry points wrap this — they used to run the whole layout twice,
// once for the SVG and once to recover the pins, which is two chances to disagree about one drawing.
function buildCias(topologyId, tas) {
  const spec = LAYOUTS[topologyId]
  if (!spec) return null
  const bom = new Map(extractBom(tas).map((r) => [r.ref, r]))
  const present = new Set(ciasComponents(tas).map((c) => c.ref))
  // A layout may be a function of the present refs: that is how a bridge picks its rectifier — from
  // what the netlist actually carries, not from the variant string the form happened to send.
  const layout = typeof spec === 'function' ? spec(present, tas) : spec

  // every CIAS power component must have a placement (loud gap, mirrors the falstad exporter)
  for (const ref of present) if (!layout.place[ref]) throw new Error(`ciasSchematic '${topologyId}': no placement for CIAS component '${ref}'`)

  const has = (needs) => (needs ?? []).every((r) => present.has(r))
  const parts = []
  // PASS 1 — the symbols. Recording is on, so every terminal coordinate below comes from the symbol
  // itself rather than from a second hand-typed copy of it.
  const pins = withPinRecording(() => {
    for (const [ref, p] of Object.entries(layout.place)) if (present.has(ref)) parts.push(p.draw(bom))
    parts.push(...layout.synth(bom, present))
  }).pins
  // A wire end is either a terminal name ('Q1.drain') or a bare point ([x, y]) for a rail corner that
  // belongs to no symbol. Naming a terminal that nothing registered is a layout bug, not a coordinate
  // to invent, so it throws.
  const at = (spec) => {
    if (Array.isArray(spec)) return spec
    const [ref, pin] = String(spec).split('.')
    const p = pins.find((q) => q.ref === ref && q.pin === pin)
    if (!p) throw new Error(`ciasSchematic '${topologyId}': wire end '${spec}' names a terminal no drawn symbol registered`)
    return [p.x, p.y]
  }
  // PASS 2 — the wiring, then the dots it implies.
  const routes = layout.wires.filter((w) => has(w.needs)).map((w) => resolveRoute(topologyId, w, at)).filter(Boolean)
  for (const pts of routes) parts.push(poly(pts))
  // Ground/return/port glyphs are references, not conductors joining a node: their own symbol says the
  // wire connects there, and house style across every hand-authored layout puts no dot on them. The
  // source and the load ARE two-terminal parts and do attract one where they tap a rail mid-run.
  const conductor = (p) => !['@gnd', '@sgnd', '@port'].includes(p.ref) && (present.has(p.ref) || p.ref.startsWith('@'))
  for (const [x, y] of deriveDots(parts.join(''), pins.filter(conductor))) parts.push(dot(x, y))

  const [w, h] = layout.size
  // The accessible name says what the drawing IS and how much is in it, since a screen reader gets no
  // other purchase on a schematic: "Phase-shifted full bridge — power-path schematic, 16 components".
  const name = TOPOLOGIES.find((t) => t.id === topologyId)?.name ?? topologyId
  const svgStr = svg(w, h, parts.join(''), `${name} — power-path schematic, ${present.size} components`)

  // Parity: every present CIAS component must be drawn with a data-ref hotspot (no hidden parts).
  const drawn = new Set([...svgStr.matchAll(/data-ref="([^"]+)"/g)].map((m) => m[1]))
  const missing = [...present].filter((r) => !drawn.has(r))
  if (missing.length) throw new Error(`ciasSchematic '${topologyId}': CIAS components not drawn: ${missing.join(', ')}`)

  // Equivalence guarantee: the generated drawing must pass the SAME netlist/isolation checker the
  // hand-authored layouts pass — including rule G, which identifies the passive-only nodes (a snubber
  // midpoint, a tank's Cr–Lr join) that no anchor names.
  const problems = checkSchematic({ svg: svgStr, pins, tas })
  if (problems.length) throw new Error(`ciasSchematic '${topologyId}' netlist mismatch: ${problems.join(' | ')}`)

  return { svg: svgStr, pins }
}

// The SVG alone (what the app renders), or null when this topology has no native layout.
export function renderCiasSchematic(topologyId, tas) {
  return buildCias(topologyId, tas)?.svg ?? null
}

// Same render, with the terminals the checkers need. Used by renderForAudit so every offline gate
// measures the drawing the app shows.
export function renderCiasSchematicWithPins(topologyId, tas) {
  return buildCias(topologyId, tas)
}

// ── EMI line filter (a lone CIAS brick, no TAS) ─────────────────────────────────────────────────────
// The brick comes from emiFilter.js (buildEmiFilterCias); this is its drawing. Same machinery as the
// converter layouts — terminal-named wires, derived dots, checkSchematic — plus one check the converter
// layouts do not need: the drawn connectivity must be EXACTLY the brick's partition of pins and ports.
// checkSchematic identifies nets through MOSFET/diode anchors and this circuit has none (capacitors, a
// choke and ports), so on its own it would certify far less here than it does for a converter.
//
// Geometry, per stage (ANP015 Fig. 13 read from the mains on the left): X capacitor across the rails,
// the choke, then the two Y capacitors hanging to the PE rail. C_YL's lead crosses the neutral rail
// without joining it (no vertex there, so no dot). Labels: C_X left, the choke above, C_YL left (under
// the choke), C_YN right.
export const EMI_FILTER_SCHEMATIC = 'emi_filter'
const EMI = { yL: 80, yN: 170, yPE: 280, xPort: 60, stageW: 340 }
const EMI_PORT_LABELS = {
  mains: { line_in: 'L IN', neutral_in: 'N IN', line_out: 'L OUT', neutral_out: 'N OUT', pe: 'PE' },
  dc: { line_in: '+ IN', neutral_in: '− IN', line_out: '+ OUT', neutral_out: '− OUT', pe: 'CHASSIS' },
}
// symbol terminal -> CIAS pin, per part kind
const EMI_PIN = { cx: { p0: '1', p1: '2' }, cy: { p0: '1', p1: '2' }, cmc: { P1: 'P1', P2: 'P2', S1: 'S1', S2: 'S2' } }

function emiLayout(stages, topology) {
  const { yL, yN, yPE, xPort, stageW } = EMI
  const yX = (yL + yN) / 2, yY = (yN + yPE) / 2
  const xR = xPort + stages * stageW
  const lab = EMI_PORT_LABELS[topology]
  const place = {}, wires = []
  for (let s = 1; s <= stages; s++) {
    const x0 = xPort + (s - 1) * stageW
    const xX = x0 + 100, xC = x0 + 190, xYL = x0 + 250, xYN = x0 + 300
    place[`C_X${s}`] = { draw: (b) => capV(`C_X${s}`, b, xX, yX, 'left') }
    place[`CMC${s}`] = { draw: (b) => cmcRails(`CMC${s}`, b, xC, yL, yN) }
    place[`C_YL${s}`] = { draw: (b) => capV(`C_YL${s}`, b, xYL, yY, 'left') }
    place[`C_YN${s}`] = { draw: (b) => capV(`C_YN${s}`, b, xYN, yY, 'right') }
    // the rails INTO this stage's choke: from the input ports, or from the previous choke's outputs
    wires.push({ from: s === 1 ? '@port.line_in' : `CMC${s - 1}.P2`, to: `CMC${s}.P1` })
    wires.push({ from: s === 1 ? '@port.neutral_in' : `CMC${s - 1}.S2`, to: `CMC${s}.S1` })
    wires.push({ from: `C_X${s}.p0`, to: [xX, yL] }, { from: `C_X${s}.p1`, to: [xX, yN] })
    wires.push({ from: `C_YL${s}.p0`, to: [xYL, yL] }, { from: `C_YL${s}.p1`, to: [xYL, yPE] })
    wires.push({ from: `C_YN${s}.p0`, to: [xYN, yN] }, { from: `C_YN${s}.p1`, to: [xYN, yPE] })
  }
  wires.push({ from: `CMC${stages}.P2`, to: '@port.line_out' }, { from: `CMC${stages}.S2`, to: '@port.neutral_out' })
  wires.push({ from: '@port.pe', to: [xPort + (stages - 1) * stageW + 300, yPE] })
  return {
    size: [xR + 70, yPE + 30],
    place,
    wires,
    synth: () => [
      port(xPort, yL, lab.line_in, 'end'), port(xPort, yN, lab.neutral_in, 'end'), port(xPort, yPE, lab.pe, 'end'),
      port(xR, yL, lab.line_out), port(xR, yN, lab.neutral_out),
    ],
    portOf: Object.fromEntries(Object.entries(lab).map(([p, l]) => [l, p])),
  }
}

function buildEmiFilter(cias, bomRows) {
  const { stages, topology, slots } = parseEmiFilterCias(cias)
  const rows = bomRows ?? emiFilterBom(cias)
  const bom = new Map(rows.map((r) => [r.ref, r]))
  for (const s of slots) if (!bom.has(s.ref)) throw new Error(`EMI filter schematic: the BOM has no row for '${s.ref}'`)
  const layout = emiLayout(stages, topology)
  const id = EMI_FILTER_SCHEMATIC
  const parts = []
  const pins = withPinRecording(() => {
    for (const s of slots) parts.push(layout.place[s.ref].draw(bom))
    parts.push(...layout.synth())
  }).pins
  // '@port.line_in' names the port glyph by its CIAS port, whatever label it prints
  const at = (spec) => {
    if (Array.isArray(spec)) return spec
    const [ref, pin] = String(spec).split('.')
    const want = ref === '@port' ? Object.entries(layout.portOf).find(([, p]) => p === pin)?.[0] : pin
    const p = pins.find((q) => q.ref === ref && q.pin === want)
    if (!p) throw new Error(`ciasSchematic '${id}': wire end '${spec}' names a terminal no drawn symbol registered`)
    return [p.x, p.y]
  }
  const routes = layout.wires.map((w) => resolveRoute(id, w, at)).filter(Boolean)
  for (const pts of routes) parts.push(poly(pts))
  const conductor = (p) => p.ref !== '@port'
  for (const [x, y] of deriveDots(parts.join(''), pins.filter(conductor))) parts.push(dot(x, y))
  const [w, h] = layout.size
  const title = `${topology === 'dc' ? 'DC supply' : 'Single-phase line'} EMI filter, ${stages} stage${stages > 1 ? 's' : ''} — schematic, ${slots.length} components`
  const svgStr = svg(w, h, parts.join(''), title)

  const drawn = new Set([...svgStr.matchAll(/data-ref="([^"]+)"/g)].map((m) => m[1]))
  const missing = slots.map((s) => s.ref).filter((r) => !drawn.has(r))
  if (missing.length) throw new Error(`ciasSchematic '${id}': CIAS components not drawn: ${missing.join(', ')}`)

  // (1) the shared rules, over the brick's own nets
  const pinNet = new Map()
  for (const net of cias.connections) for (const e of net.endpoints) if (e.component !== undefined) pinNet.set(`${e.component}|${e.pin}`, net.name)
  const magRefs = new Set(slots.filter((s) => s.kind === 'cmc').map((s) => s.ref))
  const problems = checkSchematic({ svg: svgStr, pins, pinNet, magRefs })
  // (2) exact partition: every drawn terminal, by the wire piece it sits on, grouped — must equal the
  // brick's connections endpoint for endpoint (ports included, by their CIAS name)
  const g = wireGraph(svgStr)
  const kindOf = new Map(slots.map((s) => [s.ref, s.kind]))
  const groups = new Map()
  const seen = new Set()
  for (const p of pins) {
    let key
    if (p.ref === '@port') key = `port:${layout.portOf[p.pin]}`
    else {
      const cp = EMI_PIN[kindOf.get(p.ref)]?.[p.pin]
      if (!cp) { problems.push(`${p.ref}.${p.pin}: a drawn terminal that is no CIAS pin`); continue }
      key = `${p.ref}|${cp}`
    }
    if (seen.has(key)) { problems.push(`${key} drawn twice`); continue }
    seen.add(key)
    const r = g.rootAt([p.x, p.y], 4)
    if (r === null) { problems.push(`${key} touches no wire`); continue }
    ;(groups.get(r) || groups.set(r, []).get(r)).push(key)
  }
  const canon = (sets) => sets.map((x) => [...x].sort().join(',')).sort().join(';')
  const drawnNets = canon([...groups.values()])
  const brickNets = canon(cias.connections.map((n) => n.endpoints.map((e) => (e.port !== undefined ? `port:${e.port}` : `${e.component}|${e.pin}`))))
  if (drawnNets !== brickNets) problems.push(`drawn connectivity ≠ CIAS connections (drawn ${drawnNets} | brick ${brickNets})`)
  if (problems.length) throw new Error(`ciasSchematic '${id}' netlist mismatch: ${problems.join(' | ')}`)
  return { svg: svgStr, pins }
}

// renderVerifiedEmiFilterSchematic(cias, bomRows?) -> SVG string. `cias` is an EMI filter brick
// (buildEmiFilterCias); `bomRows` defaults to emiFilterBom(cias) — pass your own (emiFilterBom(cias,
// { values })) to print values. Throws rather than return a drawing that disagrees with the brick.
export function renderVerifiedEmiFilterSchematic(cias, bomRows = null) {
  return buildEmiFilter(cias, bomRows).svg
}

// Same drawing plus the recorded terminals, for the offline checks.
export function renderEmiFilterSchematicWithPins(cias, bomRows = null) {
  return buildEmiFilter(cias, bomRows)
}
