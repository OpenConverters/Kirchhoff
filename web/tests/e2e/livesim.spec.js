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
    // (in the pane the scope sits in the side column's Scope tab, opened by the probe above)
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
