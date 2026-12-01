// Live schematic (ABT #2724): KH's own CIAS drawing animated from KH's own ngspice-wasm transient.
// Driven through the DOM: pick the "Live sim" pane view, run the transient with its button, pause, move
// the time slider to two samples of the switching period, and read what the drawing shows there (wire
// colours, dot currents and radii). A real converter switches, so both must change between the samples;
// the page must log no console error at any point.
import { test } from '@playwright/test'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { boot, selectTopology, solve, expect } from './helpers.js'

const SHOTS = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', '..', 'test-results', 'livesim')
// where the panel/scope screenshots go (LIVESIM_SHOTS overrides, e.g. a scratch folder)
const SHOTS2 = process.env.LIVESIM_SHOTS ?? path.join(SHOTS, 'panels')

// What the drawing shows at the slider's current sample.
const snapshot = (page) => page.evaluate(() => {
  const root = document.querySelector('[data-testid=live-schematic] .live-frame')
  const wires = [...root.querySelectorAll('path.sch-wire')]
  const dots = [...root.querySelectorAll('g.live-dots')]
  return {
    sample: root.dataset.sample,
    colours: wires.map((p) => p.style.stroke),
    volts: wires.map((p) => p.dataset.volts),
    noData: wires.filter((p) => p.classList.contains('live-nodata')).length,
    amps: dots.map((g) => g.dataset.amps),
    radii: dots.map((g) => g.querySelector('circle')?.getAttribute('r')),
    wires: wires.length,
    dotGroups: dots.length,
  }
})

async function setSample(page, k) {
  const slider = page.getByTestId('live-time')
  await slider.evaluate((el, v) => { el.value = String(v); el.dispatchEvent(new Event('input', { bubbles: true })) }, k)
  await page.waitForFunction((v) => document.querySelector('[data-testid=live-schematic] .live-frame')?.dataset.sample === String(v), k)
}

// a tall window so the screenshots show the whole drawing with its controls, legend and scope
test.use({ viewport: { width: 1600, height: 1300 } })

for (const id of ['buck', 'flyback', 'llc']) {
  test(`${id}: the live schematic changes wire colours and current dots across the switching period`, async ({ page }) => {
    const errors = []
    page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
    page.on('pageerror', (e) => errors.push(String(e)))
    await boot(page)
    await selectTopology(page, id)
    const err = await solve(page, 'analytical')
    expect(err, `solve error: ${err}`).toBeNull()

    // left pane -> Live sim; an analytical solve has no transient yet, so the view offers to run one
    const pane = page.locator('.pane-select').first()
    await pane.selectOption('live')
    await page.getByTestId('live-run').click()
    await page.waitForSelector('[data-testid=live-schematic] .live-frame svg', { timeout: 90_000 })
    expect(await page.locator('[data-testid=live-schematic] [role=alert]').count()).toBe(0)

    // ── a REAL mouse click while playback runs (no dispatchEvent: it skips hit-testing, and a paused view hid
    // a scope that never painted during playback). Click 3 px off a wire's centre line, inside its hit width.
    const target = await page.evaluate(() => {
      const root = document.querySelector('[data-testid=live-schematic]')
      for (const p of root.querySelectorAll('path.sch-wire')) {
        if (!p.dataset.node || p.dataset.node === '0' || p.classList.contains('live-nodata')) continue
        const L = p.getTotalLength(); if (L < 20) continue
        const a = p.getPointAtLength(L * 0.5), b = p.getPointAtLength(L * 0.5 + 1)
        const m = p.getScreenCTM()
        const sx = (x, y) => x * m.a + y * m.c + m.e, sy = (x, y) => x * m.b + y * m.d + m.f
        const dx = sx(b.x, b.y) - sx(a.x, a.y), dy = sy(b.x, b.y) - sy(a.x, a.y), n = Math.hypot(dx, dy) || 1
        const x = sx(a.x, a.y) - dy / n * 3, y = sy(a.x, a.y) + dx / n * 3      // 3 px to the side of the stroke
        const hit = document.elementFromPoint(x, y)
        if (hit?.dataset?.wire === p.dataset.wire) return { x, y, wire: p.dataset.wire }
      }
      return null
    })
    expect(target, 'no wire can be hit by a mouse 3 px off its centre line').not.toBeNull()
    expect(await page.getByTestId('live-play').textContent(), 'playback should be running here').toContain('Pause')
    await page.mouse.click(target.x, target.y)
    await expect(page.getByTestId('live-chip')).toHaveCount(1)
    await expect(page.getByTestId('live-scope')).toBeVisible()
    // the canvas is sized to its box and has painted traces while playback keeps running
    await page.waitForTimeout(500)
    const painted = await page.getByTestId('live-scope-canvas').evaluate((c) => {
      const r = c.getBoundingClientRect()
      const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data
      const colours = new Set()
      for (let i = 0; i < d.length; i += 4 * 7) colours.add((d[i] << 16) | (d[i + 1] << 8) | d[i + 2])
      return { w: c.width, cssW: Math.round(r.width * devicePixelRatio), colours: colours.size }
    })
    expect(painted.w, 'scope canvas never sized while playing').toBe(painted.cssW)
    expect(painted.colours, 'scope canvas is blank while playing').toBeGreaterThan(4)
    await page.getByTestId('live-chip').locator('button.ls-x').click()   // remove it again: later steps start empty
    await expect(page.getByTestId('live-chip')).toHaveCount(0)

    await page.getByTestId('live-play').click()           // pause
    const N = Number(await page.getByTestId('live-time').getAttribute('max')) + 1
    expect(N).toBe(128)
    // compare several sample pairs: on-state vs off-state lands in at least one of them for any duty
    const samples = [5, 37, 69, 101]
    const shots = []
    for (const k of samples) { await setSample(page, k); shots.push(await snapshot(page)) }
    const a = shots[0]
    console.log(`${id}: ${a.wires} wires (${a.noData} no data), ${a.dotGroups} segments with current dots`)
    expect(a.wires).toBeGreaterThan(0)
    expect(a.dotGroups, 'no wire segment carries a current').toBeGreaterThan(0)
    // every wire that has data has a colour
    for (const s of shots) s.colours.forEach((c, i) => { if (s.volts[i] !== '') expect(c, `wire ${i} has volts but no colour`).not.toBe('') })
    const differs = (key) => shots.some((s) => s[key].some((v, i) => v !== a[key][i]))
    expect(differs('colours'), 'no wire changed colour across the period').toBe(true)
    expect(differs('amps'), 'no segment current changed across the period').toBe(true)
    expect(differs('radii'), 'no dot changed size across the period').toBe(true)

    // hover a part: its readout names it
    const hot = page.locator('[data-testid=live-schematic] g.sch-hot[data-ref]:not(.sch-ann)').first()
    const ref = await hot.getAttribute('data-ref')
    await hot.hover({ force: true })
    await expect(page.getByTestId('live-readout')).toContainText(ref)

    // probe a wire that has data -> the scope draws
    // the wire with the largest voltage swing over the sampled instants (a switching node, not ground)
    const swing = (i) => { const v = shots.map((s) => Number(s.volts[i])); return Math.max(...v) - Math.min(...v) }
    const wi = a.volts.map((_, i) => i).filter((i) => a.volts[i] !== '').sort((x, y) => swing(y) - swing(x))[0]
    await page.locator(`[data-testid=live-schematic] path.sch-wire[data-wire="${wi}"]`).dispatchEvent('click')
    await expect(page.getByTestId('live-scope')).toBeVisible()

    await setSample(page, samples[0])
    await page.locator('[data-testid=live-schematic]').screenshot({ path: path.join(SHOTS, `${id}-t${samples[0]}.png`) })
    await setSample(page, samples[2])
    await page.locator('[data-testid=live-schematic]').screenshot({ path: path.join(SHOTS, `${id}-t${samples[2]}.png`) })

    // ── panels (part 2): summary, parts table, energy ledger ──
    const live = page.locator('[data-testid=live-schematic]')
    // (in the pane the first probe docks the scope under the drawing; the side column shows the panels)
    await page.getByTestId('live-tab-summary').click()
    const summary = page.getByTestId('live-summary')
    await expect(summary).toBeVisible()
    const eff = Number(await summary.getAttribute('data-eff'))
    const resRel = Number(await summary.getAttribute('data-residual-rel'))
    console.log(`${id}: efficiency ${eff.toFixed(4)}, power-balance residual ${(100 * resRel).toFixed(4)} % of Pin`)
    expect(eff, 'simulated efficiency').toBeGreaterThan(0)
    expect(eff, 'simulated efficiency').toBeLessThan(1)
    expect(Math.abs(resRel), 'power balance residual').toBeLessThan(0.02)

    await page.getByTestId('live-tab-parts').click()
    const run = await page.evaluate(() => ({ comps: window.__bench.componentRun.components.length, windings: window.__bench.componentRun.schematic.windings.length }))
    const rows = page.getByTestId('live-part-row')
    await expect(rows).toHaveCount(run.comps + run.windings)
    const vip = await rows.evaluateAll((els) => els.map((e) => [e.dataset.id, e.dataset.v, e.dataset.i, e.dataset.p]))
    for (const [rid, v, i, p] of vip) for (const [q, x] of [['V', v], ['I', i], ['P', p]]) expect(Number.isFinite(Number(x)) && x !== '', `${rid} ${q} = '${x}'`).toBe(true)
    // a row click selects that part on the drawing
    const pick = vip.find(([rid]) => !rid.includes('|') && !/^Csw|^Rsn|^Csn|^Dq/.test(rid))[0]
    await page.locator(`[data-testid=live-part-row][data-id="${pick}"]`).click()
    await expect(live.locator(`g.sch-hot.selected[data-ref="${pick}"]`)).toHaveCount(1)
    await live.screenshot({ path: path.join(SHOTS2, `${id}-parts.png`) })

    await page.getByTestId('live-tab-ledger').click()
    const totalRel = Number(await page.getByTestId('live-ledger').getAttribute('data-total-rel'))
    expect(Math.abs(totalRel), 'ledger total (= residual) relative to Pin').toBeLessThan(0.02)
    await live.screenshot({ path: path.join(SHOTS2, `${id}-ledger.png`) })
    await page.getByTestId('live-tab-summary').click()

    // ── scope: click a wire replaces, Shift+click a part / another wire adds; each trace marked on the drawing ──
    const byVolts = a.volts.map((_, i) => i).filter((i) => a.volts[i] !== '').sort((x, y) => swing(y) - swing(x))
    const nodeOf = async (i) => page.locator(`[data-testid=live-schematic] path.sch-wire[data-wire="${i}"]`).getAttribute('data-node')
    const second = []
    for (const i of byVolts.slice(1)) if ((await nodeOf(i)) !== (await nodeOf(wi))) { second.push(i); break }
    await page.locator(`[data-testid=live-schematic] path.sch-wire[data-wire="${wi}"]`).dispatchEvent('click')
    await expect(page.getByTestId('live-chip')).toHaveCount(1)
    await live.locator(`g.sch-hot[data-ref="${pick}"]`).dispatchEvent('click', { shiftKey: true })
    await page.locator(`[data-testid=live-schematic] path.sch-wire[data-wire="${second[0]}"]`).dispatchEvent('click', { altKey: true })
    const nChips = await page.getByTestId('live-chip').count()
    expect(nChips, 'traces added by Shift/Alt+click').toBeGreaterThanOrEqual(3)
    expect(await live.locator('g.live-probe-marks .live-mark').count(), 'every probed target marked on the drawing').toBeGreaterThanOrEqual(3)
    await expect(page.getByTestId('live-meas-row')).toHaveCount(nChips)
    // the chips read each trace at the playback cursor: they follow the slider
    const chipVals = () => page.getByTestId('live-chip').evaluateAll((els) => els.map((e) => Number(e.dataset.value)))
    await setSample(page, samples[0]); const c0 = await chipVals()
    await setSample(page, samples[2]); const c2 = await chipVals()
    for (const v of [...c0, ...c2]) expect(Number.isFinite(v)).toBe(true)
    expect(c0.some((v, i) => v !== c2[i]), 'no chip value moved with the time slider').toBe(true)
    // the measurement cursors give a Δ column
    await page.getByTestId('live-cursors').check()
    await expect(page.getByTestId('live-meas-row').first().locator('td[data-k=dv]')).toHaveCount(1)

    // ── zoom: the wheel zooms the drawing (its viewBox) and the scope's time axis; double-click fits both ──
    const frameEl = live.locator('.live-frame')
    const vbOf = () => live.locator('.live-frame svg').getAttribute('viewBox')
    const vbFit = await vbOf()
    const fb = await frameEl.boundingBox()
    await page.mouse.move(fb.x + fb.width / 2, fb.y + fb.height / 2)
    await page.mouse.wheel(0, -300)
    await expect.poll(vbOf).not.toBe(vbFit)
    await frameEl.dblclick({ position: { x: 5, y: 5 } })
    await expect.poll(vbOf).toBe(vbFit)
    const scopeEl = page.getByTestId('live-scope')
    const viewFit = await scopeEl.getAttribute('data-view')
    const cb = await page.getByTestId('live-scope-canvas').boundingBox()
    await page.mouse.move(cb.x + cb.width / 2, cb.y + cb.height / 2)
    await page.mouse.wheel(0, -300)
    await expect.poll(() => scopeEl.getAttribute('data-view')).not.toBe(viewFit)
    await page.getByTestId('live-scope-canvas').dblclick()
    await expect.poll(() => scopeEl.getAttribute('data-view')).toBe(viewFit)

    // ── maximize / restore: the drawing grows, Esc restores ──
    const area = async () => { const b = await live.locator('.live-frame svg').boundingBox(); return b.width * b.height }
    const before = await area()
    await page.locator('[data-testid=live-schematic] .live-frame').screenshot({ path: path.join(SHOTS2, `${id}-normal-drawing.png`) })
    await live.screenshot({ path: path.join(SHOTS2, `${id}-normal.png`) })
    await page.getByTestId('live-maximize').click()
    await expect(live).toHaveAttribute('data-maximized', '1')
    // maximized: the scope docks under the drawing with every trace still there
    await expect(page.getByTestId('live-chip')).toHaveCount(nChips)
    await page.waitForTimeout(200)
    const big = await area()
    console.log(`${id}: drawing area ${before.toFixed(0)} px² -> maximized ${big.toFixed(0)} px²`)
    expect(big, 'maximized drawing is larger').toBeGreaterThan(before * 1.2)
    await page.screenshot({ path: path.join(SHOTS2, `${id}-maximized.png`) })
    // a magnetic the analytical solver also gives waveforms for: its probed current carries the dashed overlay
    const anaRefs = await page.evaluate(() => Object.keys(window.__bench.result?.analyticalWaveforms ?? {}))
    const anaRef = anaRefs.find((r) => vip.some(([rid]) => rid.startsWith(`${r}|`)))
    if (anaRef) {
      await live.locator(`g.sch-hot[data-ref="${anaRef}"]`).dispatchEvent('click', { shiftKey: true })
      await expect(page.getByTestId('live-chip').filter({ hasText: '+ana' }).first()).toBeVisible()
      await page.screenshot({ path: path.join(SHOTS2, `${id}-maximized-analytical.png`) })
    }
    await page.keyboard.press('Escape')
    await expect(live).toHaveAttribute('data-maximized', '0')
    await page.waitForTimeout(200)
    expect(Math.abs(await area() - before) / before, 'restored to its pane size').toBeLessThan(0.05)
    expect(errors, `console errors: ${errors.join(' | ')}`).toEqual([])
  })
}

// ── the scope grows like BetterSPICE's split view: drawing above, scope below a draggable divider, a divider
// widening the side column, and an "Enlarge" that gives the scope the whole Live sim area. REAL mouse and
// keyboard input throughout (no dispatchEvent), while playback keeps running.
const scopeCanvas = (page) => page.getByTestId('live-scope-canvas').evaluate((c) => {
  const r = c.getBoundingClientRect()
  const d = c.width && c.height ? c.getContext('2d').getImageData(0, 0, c.width, c.height).data : []
  const colours = new Set()
  for (let i = 0; i < d.length; i += 4 * 7) colours.add((d[i] << 16) | (d[i + 1] << 8) | d[i + 2])
  return { w: c.width, h: c.height, cssW: Math.round(r.width * devicePixelRatio), cssH: Math.round(r.height * devicePixelRatio),
    boxW: r.width, boxH: r.height, colours: colours.size }
})
// sized to its box (backing store = CSS size × devicePixelRatio) and painted
function expectLive(m, what) {
  expect(m.w, `${what}: canvas width not re-sized`).toBe(m.cssW)
  expect(m.h, `${what}: canvas height not re-sized`).toBe(m.cssH)
  expect(m.colours, `${what}: canvas is blank`).toBeGreaterThan(4)
}
const centre = async (loc) => { const b = await loc.boundingBox(); return { x: b.x + b.width / 2, y: b.y + b.height / 2 } }

test('buck: the scope grows with its dividers and enlarges to the whole Live sim area', async ({ page }) => {
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push(String(e)))
  await boot(page)
  await selectTopology(page, 'buck')
  const err = await solve(page, 'analytical')
  expect(err, `solve error: ${err}`).toBeNull()
  await page.locator('.pane-select').first().selectOption('live')
  await page.getByTestId('live-run').click()
  await page.waitForSelector('[data-testid=live-schematic] .live-frame svg', { timeout: 90_000 })
  const live = page.locator('[data-testid=live-schematic]')
  const playing = async () => expect(await page.getByTestId('live-play').textContent(), 'playback should be running').toContain('Pause')

  // a real click on a wire with a voltage (3 px off its centre line)
  const target = await page.evaluate(() => {
    const root = document.querySelector('[data-testid=live-schematic]')
    for (const p of root.querySelectorAll('path.sch-wire')) {
      if (!p.dataset.node || p.dataset.node === '0' || p.classList.contains('live-nodata')) continue
      const L = p.getTotalLength(); if (L < 20) continue
      const a = p.getPointAtLength(L * 0.5), b = p.getPointAtLength(L * 0.5 + 1)
      const m = p.getScreenCTM()
      const sx = (x, y) => x * m.a + y * m.c + m.e, sy = (x, y) => x * m.b + y * m.d + m.f
      const dx = sx(b.x, b.y) - sx(a.x, a.y), dy = sy(b.x, b.y) - sy(a.x, a.y), n = Math.hypot(dx, dy) || 1
      const x = sx(a.x, a.y) - dy / n * 3, y = sy(a.x, a.y) + dx / n * 3
      if (document.elementFromPoint(x, y)?.dataset?.wire === p.dataset.wire) return { x, y }
    }
    return null
  })
  expect(target, 'no wire can be hit by a mouse').not.toBeNull()
  await playing()
  await page.mouse.click(target.x, target.y)
  await expect(page.getByTestId('live-chip')).toHaveCount(1)

  // the first trace in the pane docks the scope UNDER the drawing at a usable height (~40 % of the column)
  const divider = page.getByTestId('live-split-under')
  await expect(divider).toBeVisible()
  const share = await live.evaluate((el) => el.querySelector('.live-scope-dock').getBoundingClientRect().height / el.querySelector('.live-left').getBoundingClientRect().height)
  console.log(`buck: first trace docks under the drawing at ${(100 * share).toFixed(1)} % of the column`)
  expect(share).toBeGreaterThan(0.3)
  expect(share).toBeLessThan(0.5)
  await page.waitForTimeout(300)
  const m0 = await scopeCanvas(page)
  expectLive(m0, 'docked under')

  // drag the divider up 150 px (the default pane is ~470 px tall: the drawing may shrink to a 60 px strip); mid-drag the canvas has already re-sized and painted (playback running)
  const d0 = await centre(divider)
  await page.mouse.move(d0.x, d0.y)
  await page.mouse.down()
  await page.mouse.move(d0.x, d0.y - 75, { steps: 6 })
  await page.waitForTimeout(150)
  const mMid = await scopeCanvas(page)
  expectLive(mMid, 'mid-drag')
  expect(mMid.boxH, 'canvas grows during the drag').toBeGreaterThan(m0.boxH + 50)
  await page.mouse.move(d0.x, d0.y - 150, { steps: 6 })
  await page.mouse.up()
  await page.waitForTimeout(300)
  await playing()
  const m1 = await scopeCanvas(page)
  console.log(`buck: scope canvas ${m0.boxW.toFixed(0)}×${m0.boxH.toFixed(0)} -> dragged ${m1.boxW.toFixed(0)}×${m1.boxH.toFixed(0)} px`)
  expectLive(m1, 'after the drag')
  expect(m1.boxH, 'the dragged divider enlarges the scope').toBeGreaterThan(m0.boxH + 120)
  const stored = await page.evaluate(() => JSON.parse(localStorage.getItem('kh.livesim.split.v1') ?? '{}'))
  expect(stored.underPane, 'the split is remembered').toBeGreaterThan(share)
  await live.screenshot({ path: path.join(SHOTS2, 'buck-scope-enlarged.png') })

  // keyboard: the divider is focusable, ArrowDown shrinks the scope
  await divider.focus()
  await page.keyboard.press('ArrowDown')
  await page.keyboard.press('Shift+ArrowDown')
  await page.waitForTimeout(200)
  const mKey = await scopeCanvas(page)
  expect(mKey.boxH, 'arrow keys resize the scope (20 px + 80 px)').toBeLessThan(m1.boxH - 80)
  // double-click resets to the default share
  const d1 = await centre(divider)
  await page.mouse.dblclick(d1.x, d1.y)
  await page.waitForTimeout(300)
  const mReset = await scopeCanvas(page)
  expect(Math.abs(mReset.boxH - m0.boxH), 'double-click resets the split').toBeLessThan(4)

  // enlarge: the scope takes the whole Live sim area, the drawing is hidden; Esc restores
  const max = page.getByTestId('live-scope-max')
  const b0 = await centre(max)
  await page.mouse.click(b0.x, b0.y)
  await expect(live).toHaveAttribute('data-scope-max', '1')
  await expect(live.locator('.live-frame')).toBeHidden()
  await page.waitForTimeout(300)
  await playing()
  const mBig = await scopeCanvas(page)
  console.log(`buck: enlarged scope canvas ${mBig.boxW.toFixed(0)}×${mBig.boxH.toFixed(0)} px (docked ${mReset.boxH.toFixed(0)} px tall)`)
  expectLive(mBig, 'enlarged')
  expect(mBig.boxH, 'the enlarged scope is at least ~2x taller').toBeGreaterThan(1.9 * mReset.boxH)
  await page.screenshot({ path: path.join(SHOTS2, 'buck-scope-maximized.png') })
  await page.keyboard.press('Escape')
  await expect(live).toHaveAttribute('data-scope-max', '0')
  await expect(live.locator('.live-frame')).toBeVisible()
  await page.waitForTimeout(300)
  const mBack = await scopeCanvas(page)
  expect(Math.abs(mBack.boxH - mReset.boxH), 'restore returns the docked size').toBeLessThan(4)
  expectLive(mBack, 'restored')

  // the same inside the window-maximized view: Esc restores the scope first, then the view
  await page.getByTestId('live-maximize').click()
  await expect(live).toHaveAttribute('data-maximized', '1')
  await page.waitForTimeout(300)
  const mWin = await scopeCanvas(page)
  const b1 = await centre(max)
  await page.mouse.click(b1.x, b1.y)
  await expect(live).toHaveAttribute('data-scope-max', '1')
  await page.waitForTimeout(300)
  const mWinBig = await scopeCanvas(page)
  console.log(`buck: maximized view, scope ${mWin.boxH.toFixed(0)} px -> enlarged ${mWinBig.boxH.toFixed(0)} px tall`)
  expectLive(mWinBig, 'enlarged in the maximized view')
  expect(mWinBig.boxH).toBeGreaterThan(1.9 * mWin.boxH)
  await page.screenshot({ path: path.join(SHOTS2, 'buck-scope-maximized-window.png') })
  await page.keyboard.press('Escape')
  await expect(live).toHaveAttribute('data-scope-max', '0')
  await expect(live).toHaveAttribute('data-maximized', '1')
  await page.keyboard.press('Escape')
  await expect(live).toHaveAttribute('data-maximized', '0')

  // side dock: the vertical divider widens the side column, and with it the scope
  await page.getByTestId('live-scope-dock').click()
  await expect(page.getByTestId('live-tab-scope')).toHaveAttribute('aria-selected', 'true')
  await page.waitForTimeout(300)
  const s0 = await scopeCanvas(page)
  expectLive(s0, 'side dock')
  const side = page.getByTestId('live-split-side')
  const v0 = await centre(side)
  await page.mouse.move(v0.x, v0.y)
  await page.mouse.down()
  await page.mouse.move(v0.x - 300, v0.y, { steps: 8 })
  await page.mouse.up()
  await page.waitForTimeout(300)
  await playing()
  const s1 = await scopeCanvas(page)
  console.log(`buck: side-docked scope canvas ${s0.boxW.toFixed(0)} -> ${s1.boxW.toFixed(0)} px wide`)
  expectLive(s1, 'side dock widened')
  expect(s1.boxW, 'the side divider widens the scope').toBeGreaterThan(s0.boxW + 250)
  expect(errors, `console errors: ${errors.join(' | ')}`).toEqual([])
})
