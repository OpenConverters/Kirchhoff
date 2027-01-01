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

// ══ Live-sim panels (ABT #2724, part 2): measurements, converter summary, parts table, energy ledger and
// the scope's plotting maths. Every function below reads the window the run repeats after (one switching period, or two
// where the currents alternate: `switchingPeriods`, ABT #4410) — the window the
// component run returns (`referencePeriod`, sampled on the 128-point schematic grid) — so a "mean" is the
// average over one period of the simulated steady state. A quantity the data does not carry is null with
// a reason string next to it; the view prints "—" and the reason, never 0.

// A dimensional value ({nominal, minimum, maximum} or a bare number) collapsed the way PEAS
// resolve_dimensional_values does with the default NOMINAL preference: nominal → (min+max)/2 → max → min.
// null when none is present (the caller reports the missing value; nothing is substituted).
export function resolveDim(v) {
  if (v === null || v === undefined) return null
  if (typeof v === 'number') return Number.isFinite(v) ? v : null
  if (typeof v.nominal === 'number') return v.nominal
  if (typeof v.minimum === 'number' && typeof v.maximum === 'number') return (v.minimum + v.maximum) / 2
  if (typeof v.maximum === 'number') return v.maximum
  if (typeof v.minimum === 'number') return v.minimum
  return null
}

// Measurements of one periodic trace sampled uniformly over one period T (N samples at k·T/N).
//   min, max, mean, rms, pp (peak-to-peak), peak (largest |value|)
//   freq   rising edges per period / T (edges with 10 %/90 % hysteresis of the p-p span), null when the
//          trace has no edge in the period (a DC or a slowly varying trace)
//   duty   share of the period above the 50 % level, null without an edge
//   rise / fall   mean 10–90 % (90–10 %) transition time over the period's edges, linearly interpolated
//          between samples (resolution T/N), null without an edge
//   ripple p-p of the trace; rippleRel = pp/|mean|, only for a DC-dominated trace (|mean| > pp)
// `why` carries the reason for each null.
export function signalStats(y, T) {
  if (!Array.isArray(y) || !y.length) throw new Error('signalStats: empty trace')
  if (!(T > 0)) throw new Error('signalStats: the period must be positive')
  const N = y.length, dt = T / N
  let min = Infinity, max = -Infinity, s = 0, s2 = 0
  for (const v of y) { min = Math.min(min, v); max = Math.max(max, v); s += v; s2 += v * v }
  const mean = s / N, rms = Math.sqrt(s2 / N), pp = max - min
  const out = { min, max, mean, rms, pp, peak: Math.max(Math.abs(min), Math.abs(max)), freq: null, duty: null, rise: null, fall: null,
    ripple: pp, rippleRel: Math.abs(mean) > pp && Math.abs(mean) > 0 ? pp / Math.abs(mean) : null, edges: 0, why: {} }
  if (!(Math.abs(mean) > pp)) out.why.rippleRel = 'not a DC-dominated trace (|mean| ≤ p-p)'
  const flat = pp <= 1e-9 * Math.max(1, Math.abs(max), Math.abs(min))
  const noEdge = flat ? 'the trace is flat over the period' : 'no 10 %→90 % transition in the period'
  if (flat) { out.why.freq = out.why.duty = out.why.rise = out.why.fall = noEdge; return out }
  const L10 = min + 0.1 * pp, L50 = min + 0.5 * pp, L90 = min + 0.9 * pp
  // time at which the segment k→k+1 (periodic) crosses level L, as an absolute sample position
  const cross = (k, L) => { const a = y[k % N], b = y[(k + 1) % N]; return k + (b === a ? 0 : (L - a) / (b - a)) }
  // start in a known state: the first sample at or below the 10 % level (exists: min ≤ L10)
  const k0 = y.findIndex((v) => v <= L10)
  let state = 'low', last10Up = null, last90Down = null
  const rises = [], falls = []
  for (let j = 0; j < N; j++) {
    const k = k0 + j, a = y[k % N], b = y[(k + 1) % N]
    if (state === 'low') {
      if (a <= L10 && b > L10) last10Up = cross(k, L10)
      if (b >= L90) { const t90 = a < L90 ? cross(k, L90) : k + 1; rises.push(t90 - (last10Up ?? t90)); state = 'high' }
    } else {
      if (a >= L90 && b < L90) last90Down = cross(k, L90)
      if (b <= L10) { const t10 = a > L10 ? cross(k, L10) : k + 1; falls.push(t10 - (last90Down ?? t10)); state = 'low' }
    }
  }
  out.edges = rises.length
  if (!rises.length) { out.why.freq = out.why.duty = out.why.rise = out.why.fall = noEdge; return out }
  out.freq = rises.length / T
  let above = 0
  for (let k = 0; k < N; k++) {
    // the share of segment k→k+1 above L50 (linear between samples)
    const a = y[k], b = y[(k + 1) % N]
    if (a >= L50 && b >= L50) above += 1
    else if (a >= L50 || b >= L50) above += a >= L50 ? (L50 - a) / (b - a) : (b - L50) / (b - a)
  }
  out.duty = above / N
  out.rise = rises.reduce((p, x) => p + x, 0) / rises.length * dt
  if (falls.length) out.fall = falls.reduce((p, x) => p + x, 0) / falls.length * dt
  else out.why.fall = 'no 90 %→10 % transition in the period'
  return out
}


// The TAS component record (designRequirements) of every part, by ref.
export function tasRequirements(tas) {
  const out = new Map()
  for (const stage of tas?.topology?.stages ?? [])
    for (const c of stage.circuit?.components ?? []) out.set(c.name, c.data?.inputs?.designRequirements ?? {})
  return out
}

// Which requirement keys rate each device kind, and against what basis the simulated stress is compared:
// a voltage rating is an absolute maximum (peak |V|); a MOSFET's continuous drain current is thermal (RMS);
// a diode's forward current is an average (|mean|); a resistor is power-limited (mean P). A capacitor's
// ripple-current figure is a demand on the part, not a rating, so only its voltage is compared.
export const RATING = {
  mosfet: { v: 'ratedDrainSourceVoltage', i: 'ratedContinuousDrainCurrent' },
  diode: { v: 'ratedReverseVoltage', i: 'ratedForwardCurrent' },
  capacitor: { v: 'ratedVoltage' },
  resistor: { p: 'powerRating' },
}

// Stats of one side of a part: the edge measurements (frequency, duty, rise/fall) of the drawn 128-point
// trace, with min / max / mean / RMS / peak / p-p replaced by the engine's figures integrated over the
// simulator's own time points (`periodStats`, ABT #2732). The grid point-samples the period: a clamp RC's 14 ns
// edge on a 10 us period fell between two samples and its resistor read 0.42 W instead of 0.096 W. A side the
// run lacks is null; a run without periodStats is refused (an engine older than the panel).
function sideStats(trace, raw, T, what) {
  if (!trace) return null
  if (!raw) throw new Error(`partsTable: ${what} has no periodStats from the engine (rebuild the engine)`)
  const s = signalStats(trace, T)
  const pp = raw.max - raw.min
  return { ...s, min: raw.min, max: raw.max, mean: raw.mean, rms: raw.rms, peak: raw.peak, pp, ripple: pp,
    rippleRel: Math.abs(raw.mean) > pp && Math.abs(raw.mean) > 0 ? pp / Math.abs(raw.mean) : null }
}

// Per-part V/I/P table: one row per simulated component (body diodes and numerical aids included and
// flagged — the power balance needs them) and one per magnetic winding. V and I are the run's own signals
// (component: headline voltage and device current; winding: V(start) − V(end) and the current into its
// start pin), drawn from the 128-point grid; the numbers (means, RMS, peaks and the mean power P, positive =
// the part ABSORBS, passive sign convention) are the engine's periodStats over the raw run.
// margin = stress / rating on the basis RATING describes; `limit` = the design's derating when it carries
// one (warn above it), the rating itself (1) otherwise.
export function partsTable({ waves, tas, derating = null }) {
  const sch = waves?.schematic
  const N = sch?.time?.length ?? 0
  if (!N) throw new Error('partsTable: the component run carries no schematic time grid')
  const T = waves.referencePeriod
  const reqs = tasRequirements(tas)
  const rows = []
  const powerOf = (ps, what) => {
    if (!ps) throw new Error(`partsTable: ${what} has no periodStats from the engine (rebuild the engine)`)
    return typeof ps.powerMean === 'number' ? ps.powerMean : null
  }
  for (const c of waves.components ?? []) {
    const V = c.voltage?.waveform?.data ?? null, I = c.current?.waveform?.data ?? null
    const req = reqs.get(c.ref) ?? {}
    const ps = c.periodStats
    const row = {
      id: c.ref, ref: c.ref, label: c.voltage?.label ?? 'V', kind: c.kind,
      note: req.role === 'bodyDiode' ? 'body diode' : req.name === '__kh_numerical_aid__' ? 'numerical aid' : null,
      V, I, P: V && I && V.length === N && I.length === N ? V.map((v, k) => v * I[k]) : null,
      vs: sideStats(V, ps?.voltage, T, c.ref), is: sideStats(I, ps?.current, T, c.ref), pMean: powerOf(ps, c.ref),
    }
    rows.push(row)
    row.ratings = ratingsFor(c.kind, req, row, derating)
  }
  for (const w of sch.windings ?? []) {
    const a = sch.nodes[sch.pins[`${w.ref}|${w.start}`]], b = sch.nodes[sch.pins[`${w.ref}|${w.end}`]]
    const V = a && b ? a.map((x, k) => x - b[k]) : null
    const name = w.start.replace(/_start$/, '')
    const what = `${w.ref} ${name}`
    const row = { id: `${w.ref}|${name}`, ref: w.ref, label: name, kind: 'winding', note: null, V, I: w.current,
      P: V ? V.map((v, k) => v * w.current[k]) : null,
      vs: sideStats(V, w.periodStats?.voltage, T, what), is: sideStats(w.current, w.periodStats?.current, T, what),
      pMean: powerOf(w.periodStats, what) }
    row.ratings = { v: null, i: null, why: 'the design carries no rating for a magnetic winding' }
    rows.push(row)
  }
  for (const r of rows) {
    r.why = {
      V: r.V ? null : 'the run carries no voltage for this part', I: r.I ? null : 'the run carries no current for this part',
      P: r.pMean !== null ? null : 'needs both V and I over the period',
    }
  }
  return rows
}

function ratingsFor(kind, req, row, derating) {
  const map = RATING[kind]
  if (!map) return { v: null, i: null, why: `the design carries no rating for a ${kind}` }
  const limit = derating ?? 1
  const level = (ratio) => (ratio === null ? null : ratio > 1 ? 'bad' : ratio > limit ? 'warn' : 'ok')
  const one = (key, stress, basis, unit) => {
    const rated = resolveDim(req[key])
    if (rated === null) return { stress, rated: null, ratio: null, basis, unit, level: null, why: `no ${key} in the design` }
    if (stress === null) return { stress, rated, ratio: null, basis, unit, level: null, why: 'the run carries no signal to compare' }
    const ratio = Math.abs(stress) / rated
    return { stress, rated, ratio, basis, unit, level: level(ratio), why: null }
  }
  const vs = row.vs, is = row.is
  const out = { v: null, i: null, why: null, limit }
  if (map.v) out.v = one(map.v, vs ? vs.peak : null, 'peak', 'V')
  if (map.i) out.i = one(map.i, is ? (kind === 'mosfet' ? is.rms : Math.abs(is.mean)) : null, kind === 'mosfet' ? 'rms' : 'mean', 'A')
  if (map.p) out.i = one(map.p, row.pMean, 'mean', 'W')
  return out
}

// Converter summary from the simulated waveforms: fsw, the switches' duty and phase, Vin, Vout (mean,
// ripple p-p) per output, Iin, Iout, Pin, Pout, efficiency, and the power-balance residual
// Pin − ΣPout − ΣP(parts) (≈ 0 when the run conserves energy; shown, never hidden).
export function converterSummary({ waves, tas, topology, parts }) {
  const sch = waves?.schematic
  const N = sch?.time?.length ?? 0
  const T = waves?.referencePeriod
  if (!N || !(T > 0)) throw new Error('converterSummary: the component run carries no period / time grid')
  const why = {}
  // rail figures are the engine's railStats over the raw run (ABT #2732), not the 128-point grid
  const rs = waves.railStats
  if (!rs) throw new Error('converterSummary: the component run has no railStats (rebuild the engine)')
  const inRaw = rs.input ?? null
  if (!inRaw?.voltage) why.vin = 'the run carries no input-voltage trace'
  if (!inRaw?.current) why.iin = 'the run carries no input-current trace'
  const Pin = typeof inRaw?.powerMean === 'number' ? inRaw.powerMean : null
  const outs = (waves.outputVoltages ?? []).map((ov, k) => {
    const raw = rs.outputs?.[k] ?? null
    const v = raw?.voltage ?? null, i = raw?.current ?? null
    return {
      name: (sch.ports ?? []).filter((p) => p.direction === 'output')[k]?.name ?? `out ${k + 1}`,
      vMean: v?.mean ?? null, vPp: v ? v.max - v.min : null, iMean: i?.mean ?? null,
      P: typeof raw?.powerMean === 'number' ? raw.powerMean : null,
      why: v ? (i ? null : 'the run carries no current for this output') : 'the run carries no voltage for this output',
    }
  })
  const Pout = outs.length && outs.every((o) => o.P !== null) ? outs.reduce((p, o) => p + o.P, 0) : null
  if (Pout === null) why.pout = outs.length ? 'an output has no V or I trace' : 'the run carries no output'
  const pParts = parts.filter((r) => r.pMean !== null)
  const partsMissing = parts.filter((r) => r.pMean === null).map((r) => r.id)
  const Pparts = pParts.reduce((p, r) => p + r.pMean, 0)
  // capacitors and windings store energy and return it: over a steady-state period their net power is ~0.
  // A clear net flow into them means the replayed period is not yet steady state, so Pin also pays for
  // energy being stored and the efficiency reads low — flagged, not corrected.
  const STORE = new Set(['capacitor', 'winding'])
  const Pstored = pParts.filter((r) => STORE.has(r.kind)).reduce((p, r) => p + r.pMean, 0)
  const Pdiss = Pparts - Pstored
  // the numerical aids of an ideal-switch deck (convergence snubbers) dissipate too; their share is shown
  const Paids = pParts.filter((r) => r.note === 'numerical aid').reduce((p, r) => p + r.pMean, 0)
  // Steady state is the engine's verdict (ABT #2731): a DC run it shows has passed its charge-balance, winding and
  // drift tests (it refuses one that has not). Pstored is not that test: a real magnetic's winding loss and a
  // capacitor's ESR loss are net power into those parts in a perfectly periodic run. AC runs are not judged.
  const steady = waves.steadyState ? true : null
  if (steady === null) why.steady = 'the engine judges steady state for DC-input runs only'
  const residual = Pin !== null && Pout !== null && !partsMissing.length ? Pin - Pout - Pparts : null
  if (residual === null) why.residual = partsMissing.length ? `no power for ${partsMissing.join(', ')}` : 'needs Pin and Pout'
  const eff = Pin !== null && Pout !== null && Pin > 0 ? Pout / Pin : null
  if (eff === null) why.eff = why.pout ?? why.iin ?? why.vin ?? 'the input delivers no power'
  // switches: on-state = V_DS below 10 % of its span; duty = on share, phase = turn-on vs the first switch
  const fets = (waves.components ?? []).filter((c) => c.kind === 'mosfet' && c.voltage?.waveform?.data?.length === N)
  const sw = fets.map((c) => {
    const v = c.voltage.waveform.data
    const st = signalStats(v, T)
    if (st.edges === 0) return { ref: c.ref, duty: null, onStart: null }
    const lo = st.min + 0.1 * st.pp
    const on = v.map((x) => x <= lo)
    const k = on.findIndex((x, j) => x && !on[(j - 1 + N) % N])
    return { ref: c.ref, duty: on.filter(Boolean).length / N, onStart: k < 0 ? null : k }
  })
  const ref0 = sw.find((s) => s.onStart !== null)
  for (const s of sw) s.phaseDeg = ref0 && s.onStart !== null ? (((s.onStart - ref0.onStart) / N) * 360 + 360) % 360 : null
  const dr = tas?.inputs?.designRequirements ?? {}
  return {
    topology, T, fsw: (waves.switchingPeriods === 2 ? 2 : 1) / T, fswDesign: resolveDim(dr.switchingFrequency),
    switches: sw,
    vin: inRaw?.voltage?.mean ?? null, iin: inRaw?.current?.mean ?? null, Pin, outputs: outs, Pout, eff,
    Pparts, Pstored, Pdiss, Paids, steady, residual, residualRel: residual !== null && Pin ? residual / Pin : null, why,
  }
}

// Energy ledger: every power flow of the period with the sign "delivered INTO the circuit" — the source
// positive, each load negative, each part minus what it absorbs (a magnetic is summed over its windings).
// The entries sum to the power-balance residual, which is returned, not absorbed into any entry.
export function energyLedger({ summary, parts }) {
  const entries = []
  if (summary.Pin !== null) entries.push({ name: 'Vin (source)', kind: 'source', P: summary.Pin })
  for (const o of summary.outputs) if (o.P !== null) entries.push({ name: `${o.name} (load)`, kind: 'load', P: -o.P })
  const byRef = new Map()
  for (const r of parts) {
    if (r.pMean === null) continue
    const e = byRef.get(r.ref) ?? { name: r.ref, kind: r.kind === 'winding' ? 'magnetic' : r.kind, note: r.note, P: 0 }
    e.P -= r.pMean
    byRef.set(r.ref, e)
  }
  entries.push(...byRef.values())
  entries.sort((a, b) => Math.abs(b.P) - Math.abs(a.P))
  const total = entries.reduce((p, e) => p + e.P, 0)
  const scale = summary.Pin !== null ? Math.abs(summary.Pin) : Math.max(0, ...entries.map((e) => Math.abs(e.P)))
  return { entries, total, totalRel: scale > 0 ? total / scale : null, complete: summary.residual !== null }
}

// ── scope maths ──────────────────────────────────────────────────────────────────────────────────────
// A trace is periodic: samples y[k] at times t[k] in [0, period) (sorted). valueAt reads it at any time
// (wrapping by the period, linear between samples, across the wrap too).
export function valueAt(trace, t) {
  const { t: ts, y, period } = trace
  const n = ts.length
  let x = ((t % period) + period) % period
  // binary search: last sample at or before x
  let lo = 0, hi = n - 1
  if (x < ts[0]) { const a = y[n - 1], b = y[0], span = ts[0] + period - ts[n - 1]; return a + (b - a) * (x + period - ts[n - 1]) / span }
  while (lo < hi) { const m = (lo + hi + 1) >> 1; if (ts[m] <= x) lo = m; else hi = m - 1 }
  const i1 = lo + 1
  const t1 = i1 < n ? ts[i1] : ts[0] + period, y1 = i1 < n ? y[i1] : y[0]
  return y[lo] + (y1 - y[lo]) * (x - ts[lo]) / (t1 - ts[lo])
}

// Min/max per pixel column over the time view [t0, t1] (periodic trace, any number of periods): every
// sample that falls in a column counts, so a one-sample spike or edge is kept however far the view is
// zoomed out; a column holding no sample gets the interpolated value at its edges (zoomed in).
export function decimateMinMax(trace, t0, t1, cols) {
  if (!(cols > 0) || !(t1 > t0)) throw new Error('decimateMinMax: empty view')
  const { t: ts, y, period } = trace
  const n = ts.length
  const lo = new Float64Array(cols), hi = new Float64Array(cols)
  const w = (t1 - t0) / cols
  for (let c = 0; c < cols; c++) {
    const a = t0 + c * w, b = a + w
    let mn = Math.min(valueAt(trace, a), valueAt(trace, b)), mx = Math.max(valueAt(trace, a), valueAt(trace, b))
    // samples inside (a, b): walk the periods the column spans
    for (let p = Math.floor(a / period); p * period < b; p++) {
      const base = p * period
      // first sample index with base + ts[i] > a
      let i = 0, j = n
      while (i < j) { const m = (i + j) >> 1; if (base + ts[m] > a) j = m; else i = m + 1 }
      for (; i < n && base + ts[i] < b; i++) { if (y[i] < mn) mn = y[i]; if (y[i] > mx) mx = y[i] }
    }
    lo[c] = mn; hi[c] = mx
  }
  return { lo, hi }
}

// The two measurement cursors on one trace: Δt, ΔV (value at B − value at A) and 1/Δt.
export function cursorDelta(trace, ta, tb) {
  const dt = tb - ta
  return { dt, dv: valueAt(trace, tb) - valueAt(trace, ta), inv: dt !== 0 ? 1 / Math.abs(dt) : null }
}

// "Nice" axis ticks over [lo, hi] (≈ count of them): 1-2-5 steps.
export function niceTicks(lo, hi, count = 5) {
  if (!(hi > lo)) return [lo]
  const raw = (hi - lo) / count, mag = 10 ** Math.floor(Math.log10(raw))
  const step = [1, 2, 5, 10].map((m) => m * mag).find((s) => s >= raw)
  const out = []
  for (let v = Math.ceil(lo / step) * step; v <= hi + step * 1e-9; v += step) out.push(Math.abs(v) < step * 1e-9 ? 0 : v)
  return out
}

// The analytical solver's waveform of a magnetic winding (the design's own analyticalWaveforms), as a
// periodic scope trace, or null with the reason. `index` is the winding's position on that magnetic
// (the schematic's winding order: primary, secondary1, ...), `quantity` 'current' or 'voltage'.
export function analyticalTrace(analytical, ref, index, quantity) {
  const exc = analytical?.[ref]?.excitationsPerWinding
  if (!exc) return { trace: null, why: `the analytical solver gives no waveforms for ${ref}` }
  const e = exc[index]
  if (!e) return { trace: null, why: `the analytical solver has no winding ${index + 1} for ${ref}` }
  const wf = e[quantity]?.waveform
  if (!wf?.time?.length || !wf?.data?.length || !(e.frequency > 0)) return { trace: null, why: `no analytical ${quantity} waveform for ${ref} ${e.name}` }
  return { trace: { t: wf.time, y: wf.data, period: 1 / e.frequency, name: e.name }, why: null }
}
