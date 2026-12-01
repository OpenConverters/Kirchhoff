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
    expect(errors, `console errors: ${errors.join(' | ')}`).toEqual([])
  })
}
