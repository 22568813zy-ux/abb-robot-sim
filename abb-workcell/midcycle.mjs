import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high&program=sort';
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1600, height: 900, deviceScaleFactor: 1 });
const errs = []; page.on('pageerror', (e) => errs.push(e.message));
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await wait(200);
await page.evaluate(() => { document.querySelectorAll('.panel,.hint,#toast').forEach((el) => { el.style.visibility = 'hidden'; }); });
await page.evaluate(() => __app.resetAll(true));
await page.evaluate(() => __app.advance(0.9));
await page.evaluate(() => __app.onStart());
// advance until part is gripped (state held, step 5)
let st = null;
for (let i = 0; i < 600; i++) {
  st = await page.evaluate(() => { __app.advance(0.05); return { step: __app.M.step, part: __app.M.part ? __app.M.part.state : null, grip: +__app.M.gripper.toFixed(2), placed: __app.M.placed.length }; });
  if (st.step >= 6 && st.placed >= 1) break;
  if (i === 0) {}
  // capture at lift step
  if (st.step === 5 && st.part === 'held') { break; }
}
console.log('midcycle:', st);
// frame at current camera default (overall) but closer to robot for clip check
await page.evaluate(() => {
  __app.camera.position.set(1.15, 1.45, 1.85); __app.controls.target.set(-0.15, 1.05, 0.02);
  __app.camera.fov = 32; __app.camera.updateProjectionMatrix(); __app.controls.update(); __app.renderNow();
});
await wait(200);
await page.screenshot({ path: join(here, '..', 'screenshots', 'web_midcycle_grip.png') });
console.log('errors:', errs.length);
await browser.close();
