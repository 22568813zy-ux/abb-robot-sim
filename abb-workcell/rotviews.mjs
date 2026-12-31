import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high';
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1200, height: 675, deviceScaleFactor: 1 });
const errs = []; page.on('pageerror', (e) => { errs.push(e.message); console.log('ERR', e.message); });
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await wait(250);
await page.evaluate(() => { document.querySelectorAll('.panel,.hint,#toast').forEach((el) => { el.style.visibility = 'hidden'; }); });
for (const [name, th] of [['left', -1.30], ['right', 1.30]]) {
  await page.evaluate((th) => {
    const tgt = { x: 0, y: 0.95, z: 0 };
    const r = 3.25, h = 1.55;
    __app.camera.position.set(tgt.x + r * Math.sin(th), h, tgt.z + r * Math.cos(th));
    __app.controls.target.set(tgt.x, tgt.y, tgt.z);
    __app.camera.fov = 35.1; __app.camera.updateProjectionMatrix(); __app.controls.update(); __app.renderNow();
  }, th);
  await wait(200);
  await page.screenshot({ path: join(here, '..', 'screenshots', `web_rot_${name}.png`) });
}
const lim = await page.evaluate(() => ({ minAz: __app.controls.minAzimuthAngle, maxAz: __app.controls.maxAzimuthAngle, maxDist: __app.controls.maxDistance }));
console.log(JSON.stringify({ errs: errs.length, lim }));
await browser.close();
