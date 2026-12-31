import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?quality=high';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-angle=d3d11','--enable-gpu','--ignore-gpu-blocklist','--enable-webgl','--disable-software-rasterizer'], defaultViewport: { width: 1600, height: 900 } });
const page = await browser.newPage();
page.on('pageerror', (e) => console.log('ERR', e.message));
await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 });
await page.waitForFunction('window.__ready === true', { timeout: 30000 });
await sleep(900);
const gpu = await page.evaluate(() => { const gl = __app.renderer.getContext(); const ext = gl.getExtension('WEBGL_debug_renderer_info'); return ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER); });
const info = await page.evaluate(() => { __app.renderer.info.autoReset = false; __app.renderer.info.reset(); __app.renderNow(); const r = { calls: __app.renderer.info.render.calls, tris: __app.renderer.info.render.triangles }; __app.renderer.info.autoReset = true; return r; });
async function measure(ms) {
  return await page.evaluate((ms) => new Promise((res) => {
    let n = 0; const t0 = performance.now();
    function tick(t) { n++; if (t - t0 < ms) requestAnimationFrame(tick); else res(+(n / ((t - t0) / 1000)).toFixed(1)); }
    requestAnimationFrame(tick);
  }), ms);
}
const idle = await measure(2000);
// rotate by dragging via mouse events
await page.evaluate(() => { window.__fpsCount = 0; window.__fpsRun = true; (function tick() { if (!window.__fpsRun) return; window.__fpsCount++; requestAnimationFrame(tick); })(); });
const cx = 800, cy = 450, t0 = Date.now();
await page.mouse.move(cx, cy); await page.mouse.down();
for (let i = 0; i < 60; i++) {
  const a = i / 60 * Math.PI * 2 * 0.7;
  await page.mouse.move(cx + Math.cos(a) * 230, cy + Math.sin(a) * 45);
  await sleep(22);
}
await page.mouse.up();
const elapsed = (Date.now() - t0) / 1000;
const rot = await page.evaluate(() => { window.__fpsRun = false; return window.__fpsCount; });
await sleep(400);
const idle2 = await measure(1500);
const cam = await page.evaluate(() => ({ pos: __app.camera.position.toArray().map(v=>+v.toFixed(2)), tgt: __app.controls.target.toArray().map(v=>+v.toFixed(2)) }));
console.log(JSON.stringify({ gpu, info, idleFps: idle, rotFps: +(rot / elapsed).toFixed(1), rotFrames: rot, rotSec: +elapsed.toFixed(2), idleAfter: idle2, cam }));
await browser.close();
