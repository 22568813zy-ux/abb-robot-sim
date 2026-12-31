import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?quality=high';
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-angle=d3d11','--enable-gpu','--ignore-gpu-blocklist','--enable-webgl','--disable-software-rasterizer'], defaultViewport: { width: 1440, height: 810, deviceScaleFactor: 1.5 } });
const page = await browser.newPage();
await page.goto(url, { waitUntil: 'domcontentloaded', timeout: 60000 });
await page.waitForFunction('window.__ready === true', { timeout: 30000 });
await sleep(900);
async function measure(ms) { return await page.evaluate((ms) => new Promise((res) => { let n = 0; const t0 = performance.now(); function tick(t) { n++; if (t - t0 < ms) requestAnimationFrame(tick); else res(+(n / ((t - t0) / 1000)).toFixed(1)); } requestAnimationFrame(tick); }), ms); }
const idle = await measure(1500);
await page.evaluate(() => { window.__c = 0; window.__r = true; (function tick() { if (!window.__r) return; window.__c++; requestAnimationFrame(tick); })(); });
const cx = 720, cy = 405, t0 = Date.now();
await page.mouse.move(cx, cy); await page.mouse.down();
for (let i = 0; i < 50; i++) { const a = i / 50 * Math.PI * 2 * 0.7; await page.mouse.move(cx + Math.cos(a) * 220, cy + Math.sin(a) * 40); await sleep(22); }
await page.mouse.up();
const el = (Date.now() - t0) / 1000;
const rot = await page.evaluate(() => { window.__r = false; return window.__c; });
console.log(JSON.stringify({ dpr: 1.5, idleFps: idle, rotFps: +(rot / el).toFixed(1) }));
await browser.close();
