import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high';
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1600, height: 900, deviceScaleFactor: 1 });
const errs = []; page.on('pageerror', (e) => { errs.push(e.message); console.log('ERR', e.message); });
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await wait(250);
// 3D screen click (start button region on HMI canvas: px 525, py 116 of 660x440)
const pt = await page.evaluate(() => {
  const cam = __app.camera; cam.updateMatrixWorld(); cam.updateProjectionMatrix();
  const scr = __app.HMI.screen; scr.updateWorldMatrix(true, false);
  const u = 525 / 660, v = 1 - 116 / 440;
  const p = scr.position.clone(); p.set((u - 0.5) * scr.geometry.parameters.width, (v - 0.5) * scr.geometry.parameters.height, 0); // 屏幕网格局部坐标
  const w = p.clone().applyMatrix4(scr.matrixWorld);
  const ndc = w.clone().project(cam);
  const r = __app.renderer.domElement.getBoundingClientRect();
  return { x: r.left + (ndc.x + 1) / 2 * r.width, y: r.top + (1 - ndc.y) / 2 * r.height };
});
await page.evaluate(() => { document.querySelectorAll('.panel,.hint,#toast').forEach((el) => { el.style.pointerEvents = 'none'; }); });
await page.mouse.click(pt.x, pt.y);
const scrClick = await page.evaluate(() => ({ running: __app.M.running, started: __app.M.started }));
// 3D physical green button click
const pt2 = await page.evaluate(() => {
  __app.onStop(); __app.resetAll(true); __app.renderNow();
  const cam = __app.camera; cam.updateMatrixWorld(); cam.updateProjectionMatrix();
  const g = __app.HMI.btnGreen; g.updateWorldMatrix(true, true);
  const w = g.getWorldPosition(g.position.clone());
  const ndc = w.clone().project(cam);
  const r = __app.renderer.domElement.getBoundingClientRect();
  return { x: r.left + (ndc.x + 1) / 2 * r.width, y: r.top + (1 - ndc.y) / 2 * r.height };
});
await page.mouse.click(pt2.x, pt2.y);
const btnClick = await page.evaluate(() => ({ running: __app.M.running, started: __app.M.started }));
// 3D door click (left door)
await page.evaluate(() => { __app.resetAll(true); __app.renderNow(); });
const pt3 = await page.evaluate(() => {
  const cam = __app.camera; cam.updateMatrixWorld(); cam.updateProjectionMatrix();
  const w = __app.DOORS.L.group.localToWorld(__app.DOORS.L.group.position.clone().set(0.55, -0.08, 0.03));
  const ndc = w.clone().project(cam);
  const r = __app.renderer.domElement.getBoundingClientRect();
  return { x: r.left + (ndc.x + 1) / 2 * r.width, y: r.top + (1 - ndc.y) / 2 * r.height };
});
await page.mouse.click(pt3.x, pt3.y);
await page.evaluate(() => __app.advance(1.0));
const doorClick = await page.evaluate(() => ({ L: +__app.DOORS.L.k.toFixed(2), R: +__app.DOORS.R.k.toFixed(2) }));
console.log(JSON.stringify({ scrClick, btnClick, doorClick, errors: errs.length }));
await browser.close();
