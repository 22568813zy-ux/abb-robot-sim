import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high';
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1600, height: 900, deviceScaleFactor: 1 });
const errs = [];
page.on('pageerror', (e) => { errs.push(e.message); console.log('[pageerror]', e.message); });
page.on('console', (m) => { if (m.type() === 'error') { errs.push(m.text()); console.log('[console error]', m.text()); } else if (m.text().includes('[optimize]')) console.log(m.text()); });
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await wait(300);
const info = await page.evaluate(() => ({ calls: __app.renderer.info.render.calls, tris: __app.renderer.info.render.triangles, geos: __app.renderer.info.memory.geometries, tex: __app.renderer.info.memory.textures }));
await page.evaluate(() => __app.renderNow());
const info2 = await page.evaluate(() => ({ calls: __app.renderer.info.render.calls, tris: __app.renderer.info.render.triangles }));
console.log('renderer info:', info, 'after renderNow:', info2);
await page.screenshot({ path: join(here, '..', 'screenshots', 'web_default_ui.png') });
await page.evaluate(() => { document.querySelectorAll('.panel,.hint,#toast').forEach((el) => { el.style.visibility = 'hidden'; }); });
const views = {
  overall: { pos: [1.80, 1.60, 2.52], tgt: [0.01, 0.94, 0.0], fov: 35.1 },
  tabletop: { pos: [1.02, 2.12, 1.62], tgt: [0.04, 0.84, 0.06], fov: 33.1 },
  feeder: { pos: [-1.72, 1.52, 0.05], tgt: [-0.60, 0.97, -0.17], fov: 23.8 },
};
for (const [name, v] of Object.entries(views)) {
  await page.evaluate((v) => {
    __app.camera.position.set(...v.pos); __app.controls.target.set(...v.tgt); __app.camera.fov = v.fov; __app.camera.updateProjectionMatrix(); __app.controls.update(); __app.renderNow();
  }, v);
  await wait(250);
  await page.screenshot({ path: join(here, '..', 'screenshots', `web_${name}.png`) });
}
console.log('errors:', errs.length, errs.slice(0, 5));
await browser.close();
