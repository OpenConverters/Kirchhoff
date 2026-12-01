// Live schematic (ABT #2724): KH's own CIAS schematic animated from KH's own ngspice transient — the run
// component_waveforms already makes in the engine worker. Pure logic, no DOM: this module turns the drawing
// (renderForAudit's svg + recorded terminals) and the run's `schematic` block into
//   • a NODE per drawn wire piece (so a wire is coloured by that node's simulated voltage), and
//   • a CURRENT per drawn wire segment (so dots move along it), from Kirchhoff's current law over the piece.
// LiveSchematic.vue does the drawing.
//
// Where the numbers come from (engine side: src/ComponentWaveforms.cpp, schematic_signals):
//   schematic.pins      "<ref>|<cias pin>" -> ngspice node, through the deck's own node resolver
//   schematic.nodes     node -> voltage samples (ground "0" included); a node the run has no vector for is
//                       ABSENT, and the wires on it are drawn as "no data", never as 0 V
//   schematic.windings  every magnetic winding's branch current, positive INTO its start pin
//   schematic.ports     the external ports and their nodes (source on the input, a load per output)
//   components[]        every switch/diode/capacitor/resistor current (savecurrents): drain->source,
//                       anode->cathode, pin 1 -> pin 2
// One switching period on one 128-point grid: the window component_waveforms reads (last period of the
// run for a DC converter, i.e. steady state).
//
// Nothing is invented. A terminal whose current the run does not carry (a ground or port symbol, a part the
// run has no vector for) is an UNKNOWN; a wire segment gets a current only when every terminal on one side
// of it is known. A segment that cannot be resolved carries no dots, and the reason is listed in `gaps`.

// ── colour scales ─────────────────────────────────────────────────────────────────────────────────────
// ONE fixed logarithmic scale, 1 mV .. 1 kV, so a given voltage is always the same colour whatever the
// design: pale yellow at millivolts, through lime, green at 48 V, teal into blue past 50 V; negative from
// pale rose through red at −48 V to crimson/purple at −100 V and beyond. |V| < 1 mV is the zero colour.
export const V_MIN = 1e-3
export const V_MAX = 1e3
const POS_STOPS = [   // [log10 |V|, rgb]
  [-3, [255, 246, 196]],     // 1 mV   pale yellow
  [0, [240, 240, 120]],      // 1 V    yellow
  [1, [190, 232, 70]],       // 10 V   lime
  [Math.log10(48), [40, 190, 80]],    // 48 V   green
  [Math.log10(50), [30, 180, 165]],   // 50 V   teal
  [Math.log10(200), [40, 130, 225]],  // 200 V  blue
  [3, [70, 80, 240]],        // 1 kV   deep blue
]
const NEG_STOPS = [
  [-3, [250, 214, 220]],     // −1 mV  pale rose
  [0, [245, 150, 160]],      // −1 V
  [Math.log10(48), [225, 45, 45]],    // −48 V  red
  [2, [170, 20, 80]],        // −100 V crimson
  [3, [120, 30, 150]],       // −1 kV  purple
]
const ZERO_RGB = [128, 128, 128]

function interpStops(stops, x) {
  if (x <= stops[0][0]) return stops[0][1]
  for (let i = 1; i < stops.length; i++) {
    if (x <= stops[i][0]) {
      const [x0, c0] = stops[i - 1], [x1, c1] = stops[i]
      const f = (x - x0) / (x1 - x0)
      return c0.map((c, k) => Math.round(c + f * (c1[k] - c)))
    }
  }
  return stops[stops.length - 1][1]
}

const hex = (rgb) => '#' + rgb.map((c) => c.toString(16).padStart(2, '0')).join('')

// The log-scale position of |v| in [0, 1] (0 = 1 mV, 1 = 1 kV), or null below 1 mV.
export function logPosition(v) {
  const a = Math.abs(v)
  if (!(a >= V_MIN)) return null
  return Math.min(1, (Math.log10(a) + 3) / 6)
}

// palette: 'log' (the fixed scale above) or 'classic' (green +, red −, grey 0, intensity on the same log
// scale). v === null (no simulated voltage) has no colour: the caller draws it as "no data".
export function voltageColor(v, palette = 'log') {
  if (v === null || v === undefined || !Number.isFinite(v)) return null
  const a = Math.abs(v)
  if (a < V_MIN) return hex(ZERO_RGB)
  if (palette === 'classic') {
    const f = logPosition(v)
    const to = v > 0 ? [40, 230, 60] : [240, 40, 40]
    return hex(ZERO_RGB.map((c, k) => Math.round(c + f * (to[k] - c))))
  }
  return hex(interpStops(v > 0 ? POS_STOPS : NEG_STOPS, Math.log10(a)))
}

// Legend ticks for the fixed scale (value, label).
export const LEGEND_TICKS = [
  [1e-3, '1 mV'], [1e-2, '10 mV'], [1e-1, '100 mV'], [1, '1 V'], [10, '10 V'], [48, '48 V'], [1e2, '100 V'], [1e3, '1 kV'],
]

// ── model ─────────────────────────────────────────────────────────────────────────────────────────────
const TOL = 3        // the drawing's own merge tolerance (schematicCheck.js wireGraph)
const PIN_TOL = 4    // a terminal touches a wire within this (schematicCheck uses the same)


// Polylines in document order — the same regex wireGraph and deriveDots read, so index i here is the
// i-th <path class="sch-wire"> in the rendered SVG.
function polylines(svg) {
  return [...svg.matchAll(/<path class="sch-wire" d="([^"]+)"/g)]
    .map((m) => [...m[1].matchAll(/[ML]\s*(-?[\d.]+)\s+(-?[\d.]+)/g)].map((z) => [+z[1], +z[2]]))
}

function projectOnSeg(p, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy
  if (len2 < 1e-9) return { d: Math.hypot(p[0] - a[0], p[1] - a[1]), s: 0, q: a }
  let s = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2
  s = Math.max(0, Math.min(1, s))
  const q = [a[0] + s * dx, a[1] + s * dy]
  return { d: Math.hypot(p[0] - q[0], p[1] - q[1]), s, q }
}

// The drawn wiring as a graph: vertices are points (merged within TOL), edges are the straight runs
// between them, every segment split wherever another wire's end, a corner or a terminal lands on it.
function buildGraph(polys, attachPts) {
  const verts = []            // [x, y]
  const vid = (p) => {
    let i = verts.findIndex((q) => Math.abs(q[0] - p[0]) < TOL && Math.abs(q[1] - p[1]) < TOL)
    if (i < 0) { i = verts.length; verts.push([p[0], p[1]]) }
    return i
  }
  const segs = []             // { a, b, poly }
  polys.forEach((pts, pi) => { for (let i = 1; i < pts.length; i++) segs.push({ a: pts[i - 1], b: pts[i], poly: pi }) })
  // split points: every polyline vertex (ends and corners) within TOL, every terminal within PIN_TOL
  const splitters = [...polys.flat().map((p) => [p, TOL]), ...attachPts.map((p) => [p, PIN_TOL])]
  const edges = []            // { u, v, poly }
  for (const s of segs) {
    const cuts = [{ t: 0, p: s.a }, { t: 1, p: s.b }]
    for (const [p, tol] of splitters) {
      const pr = projectOnSeg(p, s.a, s.b)
      if (pr.d <= tol && pr.s > 1e-6 && pr.s < 1 - 1e-6) cuts.push({ t: pr.s, p: pr.q })
    }
    cuts.sort((x, y) => x.t - y.t)
    for (let i = 1; i < cuts.length; i++) {
      const u = vid(cuts[i - 1].p), v = vid(cuts[i].p)
      if (u !== v && !edges.some((e) => (e.u === u && e.v === v) || (e.u === v && e.v === u))) edges.push({ u, v, poly: s.poly })
    }
  }
  return { verts, edges, vid }
}

// Where a drawn terminal meets the wiring: buildGraph put a vertex at its projection onto any wire within
// PIN_TOL, so it is the nearest vertex within PIN_TOL. null = it touches no wire (a lead butted onto
// another part's lead, or a terminal the layout leaves to a net-label flag).
function attachVertex(graph, p) {
  let best = null, bestD = Infinity
  graph.verts.forEach((q, i) => { const d = Math.hypot(q[0] - p[0], q[1] - p[1]); if (d < bestD) { bestD = d; best = i } })
  return bestD <= PIN_TOL ? best : null
}

const DRAWN_TWO_TERMINAL = new Set(['p0', 'p1'])

// The CIAS winding pins in order, and the letter pairs the transformer symbols draw (p0/p1 primary,
// s0/s1 secondary, r0/r1 reset, a..d windings of xfmr4).
const pairOf = (pin) => {
  const m = /^([a-z])([01])$/.exec(pin)
  return m ? { letter: m[1], idx: +m[2] } : null
}

// Build the live model. Throws on a contract break (missing schematic block); returns `gaps` for every
// piece of the drawing the run does not carry data for.
export function buildLiveModel({ svg, pins, tas, waves }) {
  const sch = waves?.schematic
  if (!sch || !sch.pins || !sch.nodes || !Array.isArray(sch.time))
    throw new Error('live schematic: the component run carries no schematic block (engine older than ABT #2724)')
  const N = sch.time.length
  const period = waves.referencePeriod
  const gaps = []

  // ── wiring graph and pieces ──
  const polys = polylines(svg)
  const drawnTerms = pins.filter((p) => !(p.ref === '@port'))   // port dots sit on a wire end and inject nothing on their own
  const graph = buildGraph(polys, drawnTerms.map((p) => [p.x, p.y]))
  const par = graph.verts.map((_, i) => i)
  const find = (x) => { while (par[x] !== x) { par[x] = par[par[x]]; x = par[x] } return x }
  for (const e of graph.edges) par[find(e.u)] = find(e.v)

  // ── terminals on pieces ──
  const terms = []   // { ref, pin, x, y, vert, piece }
  for (const p of pins) {
    const vert = attachVertex(graph, [p.x, p.y])
    terms.push({ ...p, vert, piece: vert === null ? null : find(vert) })
  }

  // CIAS pins per ref, and node per (ref|pin)
  const ciasPins = new Map()
  for (const [rp, node] of Object.entries(sch.pins)) {
    const [ref, pin] = rp.split('|')
    if (!ciasPins.has(ref)) ciasPins.set(ref, new Map())
    ciasPins.get(ref).set(pin, node)
  }

  // ── label pieces with nodes ──
  const pieceNode = new Map()
  const conflict = new Set()
  const label = (piece, node, who) => {
    if (piece === null || node === undefined || node === null) return false
    const had = pieceNode.get(piece)
    if (had === undefined) { pieceNode.set(piece, node); return true }
    if (had !== node) { conflict.add(piece); gaps.push(`${who}: a drawn wire carries both ${had} and ${node}`) }
    return false
  }
  // which CIAS pins each drawn terminal stands for (an array: a centre tap is two pins on one node)
  const termPins = new Map()   // term index -> [cias pin]
  terms.forEach((t, i) => {
    if (t.ref.startsWith('@')) return
    const cp = ciasPins.get(t.ref)
    if (cp?.has(t.pin)) { termPins.set(i, [t.pin]); label(t.piece, cp.get(t.pin), `${t.ref}.${t.pin}`) }
  })
  // propagate through two-terminal parts and winding pairs until nothing new is learned
  const termsOf = new Map()
  terms.forEach((t, i) => { if (!t.ref.startsWith('@')) (termsOf.get(t.ref) || termsOf.set(t.ref, []).get(t.ref)).push(i) })
  for (let pass = 0; pass < 50; pass++) {
    let learned = false
    for (const [ref, idxs] of termsOf) {
      const cp = ciasPins.get(ref)
      if (!cp) continue
      for (const i of idxs) {
        if (termPins.has(i)) continue
        const t = terms[i]
        const node = pieceNode.get(t.piece)
        if (node !== undefined) {
          // a labelled terminal stands for the part's CIAS pins on that node
          let cand = [...cp].filter(([, n]) => n === node).map(([pin]) => pin)
          // two drawn terminals of one magnetic on the same node (a non-isolated winding pair): split by letter
          const pr = pairOf(t.pin)
          if (cand.length > 1 && pr) {
            const want = pr.letter === 'p' ? /^primary_/ : pr.letter === 's' ? /^secondary1_/ : null
            const narrowed = want ? cand.filter((c) => want.test(c)) : cand
            if (narrowed.length) cand = narrowed
          }
          if (cand.length) { termPins.set(i, cand); learned = true }
          continue
        }
        // an unlabelled terminal: its part's other end tells which pin it is
        const others = idxs.filter((j) => j !== i)
        if (DRAWN_TWO_TERMINAL.has(t.pin) && cp.size === 2 && others.length === 1 && termPins.has(others[0])) {
          const known = termPins.get(others[0])[0]
          const mine = [...cp.keys()].find((k) => k !== known)
          termPins.set(i, [mine]); learned = label(t.piece, cp.get(mine), `${ref}.${t.pin}`) || learned
          continue
        }
        const pr = pairOf(t.pin)
        if (pr) {
          const sib = idxs.find((j) => j !== i && pairOf(terms[j].pin)?.letter === pr.letter && termPins.has(j))
          if (sib !== undefined && termPins.get(sib).length === 1) {
            const sp = termPins.get(sib)[0]
            const mine = sp.endsWith('_start') ? sp.replace(/_start$/, '_end') : sp.endsWith('_end') ? sp.replace(/_end$/, '_start') : null
            if (mine && cp.has(mine)) { termPins.set(i, [mine]); learned = label(t.piece, cp.get(mine), `${ref}.${t.pin}`) || learned }
          }
        }
      }
    }
    if (!learned) break
  }
  // a primary-ground symbol IS the GND port (node 0) — used only where no part pin already named the piece
  for (const t of terms) if (t.ref === '@gnd' && t.piece !== null && !pieceNode.has(t.piece)) pieceNode.set(t.piece, '0')
  for (const p of conflict) pieceNode.delete(p)

  const nodeVoltage = (node) => (node !== undefined && sch.nodes[node]) ? sch.nodes[node] : null

  // ── terminal currents (drawn INTO the terminal from the wire), per sample; null = unknown ──
  const compByRef = new Map((waves.components ?? []).map((c) => [c.ref, c]))
  const winding = sch.windings ?? []
  const pinSignOf = (kind) => kind === 'mosfet' ? { drain: 1, source: -1, gate: 0 }
    : kind === 'diode' ? { anode: 1, cathode: -1 } : { 1: 1, 2: -1 }
  // the current drawn into one CIAS pin of a part, or null when the run does not carry it
  const pinCurrent = (ref, pin) => {
    const c = compByRef.get(ref)
    if (c) {
      const s = pinSignOf(c.kind)[pin]
      if (s === undefined) return null
      const d = c.current.waveform.data
      return s === 0 ? new Array(N).fill(0) : d.map((x) => s * x)
    }
    const ws = winding.filter((w) => w.ref === ref && (w.start === pin || w.end === pin))
    if (ws.length) {
      const out = new Array(N).fill(0)
      for (const w of ws) { const s = w.start === pin ? 1 : -1; for (let k = 0; k < N; k++) out[k] += s * w.current[k] }
      return out
    }
    // an ideal switch's gate draws nothing; anything else unknown
    return null
  }

  // ports: which node the source drives, and each output's node
  const ports = sch.ports ?? []
  const inPort = ports.find((p) => p.direction === 'input' && p.node !== '0' && !/gnd|rtn/i.test(p.name))
  const outPorts = ports.filter((p) => p.direction === 'output')
  const rail = (sig) => (sig && Array.isArray(sig.data) && sig.data.length === N ? sig.data : null)

  const termDraw = terms.map(() => null)
  const drawnRefs = new Set(terms.filter((t) => !t.ref.startsWith('@')).map((t) => t.ref))
  terms.forEach((t, i) => {
    if (t.piece === null) return
    if (t.ref === '@src') {
      const iin = rail(waves.inputCurrent)
      const node = pieceNode.get(t.piece)
      if (!iin || !inPort || node === undefined) return
      // the converter draws Iin out of the source's terminal on the input node and returns it at the other
      termDraw[i] = node === inPort.node ? iin.map((x) => -x) : iin.slice()
      return
    }
    if (t.ref === '@load') {
      const node = pieceNode.get(t.piece)
      if (node === undefined) return
      const other = terms.find((u, j) => j !== i && u.ref === '@load' && Math.abs(u.x - t.x) < 1 && Math.abs(u.y - t.y) <= 40)
      const otherNode = other ? pieceNode.get(other.piece) : undefined
      const k = outPorts.findIndex((p) => p.node === node || p.node === otherNode)
      const iout = k >= 0 ? rail(waves.outputCurrents?.[k]) : null
      if (!iout) return
      // the load current flows in at its terminal on the output node and out at the return
      termDraw[i] = outPorts[k].node === node ? iout.slice() : iout.map((x) => -x)
      return
    }
    if (t.ref.startsWith('@')) return     // ground / return / port symbols: unknown injection
    const tp = termPins.get(i)
    if (!tp) return
    let sum = new Array(N).fill(0)
    for (const pin of tp) {
      const c = pinCurrent(t.ref, pin)
      if (!c) return
      for (let k = 0; k < N; k++) sum[k] += c[k]
    }
    termDraw[i] = sum
  })

  // Parts the run simulates but the drawing does not show (numerical aids, a FET's body diode drawn
  // without terminals): fold each into a drawn terminal of the SAME piece pair when one exists — the
  // drawing shows them as part of that device. Otherwise their current enters the piece somewhere the
  // drawing has no place for, and the piece's segments cannot be resolved.
  const hiddenOnPiece = new Map()   // piece -> [ref]
  const pieceOfNode = new Map()
  for (const [piece, node] of pieceNode) (pieceOfNode.get(node) || pieceOfNode.set(node, []).get(node)).push(piece)
  for (const [ref, cp] of ciasPins) {
    if (drawnRefs.has(ref)) continue
    const nodes = [...cp].filter(([pin]) => pin !== 'gate').map(([pin, node]) => ({ pin, node }))
    if (!nodes.some((x) => (pieceOfNode.get(x.node) ?? []).length)) continue   // touches no drawn wire
    const currents = nodes.map((x) => ({ ...x, i: pinCurrent(ref, x.pin) }))
    const unknown = currents.some((x) => x.i === null)
    // host: a drawn terminal on each of this part's nodes, all belonging to one drawn part
    let folded = false
    if (!unknown) {
      for (const host of drawnRefs) {
        const hostTerms = (termsOf.get(host) ?? []).filter((j) => termDraw[j] !== null)
        const at = currents.map((x) => hostTerms.find((j) => pieceNode.get(terms[j].piece) === x.node))
        if (at.every((j) => j !== undefined) && new Set(at).size === at.length) {
          currents.forEach((x, n) => { const d = termDraw[at[n]]; for (let k = 0; k < N; k++) d[k] += x.i[k] })
          folded = true
          break
        }
      }
    }
    if (!folded) {
      for (const x of currents) {
        if (!unknown && x.i.every((v) => v === 0)) continue
        for (const piece of pieceOfNode.get(x.node) ?? []) (hiddenOnPiece.get(piece) || hiddenOnPiece.set(piece, []).get(piece)).push(ref)
      }
    }
  }

  // ── segment currents by KCL over each piece's tree ──
  const adj = graph.verts.map(() => [])
  graph.edges.forEach((e, k) => { adj[e.u].push(k); adj[e.v].push(k) })
  const drawAtVert = graph.verts.map(() => [])   // per vertex: [termDraw | null]
  terms.forEach((t, i) => { if (t.vert !== null) drawAtVert[t.vert].push(termDraw[i]) })
  const edgeCurrent = graph.edges.map(() => null)   // flow u -> v
  const edgePiece = graph.edges.map((e) => find(e.u))
  const pieces = new Set(graph.verts.map((_, i) => find(i)))
  const residuals = []   // per fully-known piece: { node, residual (A, worst sample), scale (largest terminal current) }
  for (const piece of pieces) {
    const vs = graph.verts.map((_, i) => i).filter((i) => find(i) === piece)
    const es = graph.edges.map((_, k) => k).filter((k) => edgePiece[k] === piece)
    if (hiddenOnPiece.has(piece)) {
      gaps.push(`${pieceNode.get(piece) ?? 'a wire'}: current of ${[...new Set(hiddenOnPiece.get(piece))].join(', ')} enters this node but is not drawn — no current dots on it`)
      continue
    }
    if (es.length !== vs.length - 1) {
      gaps.push(`${pieceNode.get(piece) ?? 'a wire'}: drawn as a loop, its segment currents are not determined by KCL — no current dots on it`)
      continue
    }
    // root the tree, post-order sums of the draws below each vertex, with a "fully known" flag
    const root = vs[0]
    const parentEdge = new Map([[root, -1]])
    const order = [root]
    for (let h = 0; h < order.length; h++) {
      const u = order[h]
      for (const k of adj[u]) {
        const e = graph.edges[k], w = e.u === u ? e.v : e.u
        if (!parentEdge.has(w)) { parentEdge.set(w, k); order.push(w) }
      }
    }
    // per vertex: the summed KNOWN draws of its subtree and how many unknown terminals it holds
    const below = new Map()
    for (let h = order.length - 1; h >= 0; h--) {
      const u = order[h]
      const acc = { sum: new Array(N).fill(0), unknown: 0 }
      for (const d of drawAtVert[u]) { if (d === null) acc.unknown++; else for (let k = 0; k < N; k++) acc.sum[k] += d[k] }
      for (const k of adj[u]) {
        const e = graph.edges[k], w = e.u === u ? e.v : e.u
        if (k === parentEdge.get(u) || parentEdge.get(w) !== k) continue
        const b = below.get(w)
        acc.unknown += b.unknown
        for (let i = 0; i < N; i++) acc.sum[i] += b.sum[i]
      }
      below.set(u, acc)
    }
    const total = below.get(root)
    // A piece whose every terminal is known must draw nothing in total (KCL). Its residual is kept so
    // a sign or pin-mapping error shows up instead of being absorbed by the tree assignment below.
    if (total.unknown === 0) {
      let res = 0, scale = 0
      for (let i = 0; i < N; i++) res = Math.max(res, Math.abs(total.sum[i]))
      for (const v of vs) for (const d of drawAtVert[v]) for (let i = 0; i < N; i++) scale = Math.max(scale, Math.abs(d[i]))
      residuals.push({ node: pieceNode.get(piece) ?? null, residual: res, scale })
    }
    for (const w of order) {
      const k = parentEdge.get(w)
      if (k === -1) continue
      const e = graph.edges[k]
      const sub = below.get(w)
      // The flow from the parent into w's subtree is what that subtree draws (all its terminals known),
      // or minus what the rest of the piece draws (all of THOSE known). Otherwise it is not determined.
      let flow = null
      if (sub.unknown === 0) flow = sub.sum
      else if (total.unknown - sub.unknown === 0) flow = sub.sum.map((x, i) => x - total.sum[i])   // = −(what the rest draws)
      if (flow === null) continue
      // edge stored u -> v; the flow above runs parent -> w
      edgeCurrent[k] = e.v === w ? flow : flow.map((x) => -x)
    }
  }

  // ── wires (document order) -> node and voltage ──
  const polyPiece = polys.map((pts) => (pts.length ? find(graph.vid(pts[0])) : null))
  const wires = polys.map((pts, i) => {
    const piece = polyPiece[i]
    const node = pieceNode.get(piece)
    return { index: i, piece, node: node ?? null, voltage: node !== undefined ? nodeVoltage(node) : null }
  })
  const noData = new Set()
  for (const w of wires) {
    if (w.node === null) noData.add('a wire with no identified node')
    else if (!w.voltage) noData.add(`${w.node} (no simulated voltage in the run)`)
  }
  for (const n of noData) gaps.push(`no data: ${n}`)

  const edges = graph.edges.map((e, k) => {
    const a = graph.verts[e.u], b = graph.verts[e.v]
    return { a, b, len: Math.hypot(b[0] - a[0], b[1] - a[1]), current: edgeCurrent[k], piece: edgePiece[k], node: pieceNode.get(edgePiece[k]) ?? null }
  })
  let iRef = 0
  for (const e of edges) if (e.current) for (const x of e.current) iRef = Math.max(iRef, Math.abs(x))

  return { N, time: sch.time, period, wires, edges, iRef, gaps: [...new Set(gaps)], residuals, parts: partReadouts(waves, sch, drawnRefs, N), nodes: sch.nodes }
}

// Per drawn part: what to read out on hover/select. V and I are the run's own signals (components:
// headline voltage + device current; magnetics: each winding's V(start) − V(end) and branch current);
// P = V·I sample by sample, so its period mean is the part's average power (positive = absorbed).
function partReadouts(waves, sch, drawnRefs, N) {
  const out = new Map()
  for (const c of waves.components ?? []) {
    const V = c.voltage?.waveform?.data ?? null
    const I = c.current?.waveform?.data ?? null
    out.set(c.ref, { kind: c.kind, rows: [{ label: c.voltage?.label ?? 'V', V, I, P: V && I ? V.map((v, k) => v * I[k]) : null }] })
  }
  for (const w of sch.windings ?? []) {
    const a = sch.nodes[sch.pins[`${w.ref}|${w.start}`]], b = sch.nodes[sch.pins[`${w.ref}|${w.end}`]]
    const V = a && b ? a.map((x, k) => x - b[k]) : null
    const I = w.current
    const name = w.start.replace(/_start$/, '')
    const entry = out.get(w.ref) ?? { kind: 'magnetic', rows: [] }
    entry.rows.push({ label: name, V, I, P: V ? V.map((v, k) => v * I[k]) : null })
    out.set(w.ref, entry)
  }
  for (const ref of drawnRefs) if (!out.has(ref)) out.set(ref, { kind: null, rows: [] })
  return out
}

// Linear interpolation of a sampled periodic signal at fractional sample index s ∈ [0, N).
export function sampleAt(arr, s) {
  if (!arr) return null
  const n = arr.length
  const i0 = Math.floor(s) % n, i1 = (i0 + 1) % n, f = s - Math.floor(s)
  return arr[i0] + f * (arr[i1] - arr[i0])
}

export function mean(arr) {
  if (!arr || !arr.length) return null
  let s = 0
  for (const x of arr) s += x
  return s / arr.length
}
