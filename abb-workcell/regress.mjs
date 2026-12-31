import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high&program=sort';
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--hide-scrollbars','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
await page.setViewport({ width: 1600, height: 900, deviceScaleFactor: 1 });
const errs = [];
page.on('pageerror', (e) => { errs.push(e.message); console.log('[pageerror]', e.message); });
page.on('console', (m) => { if (m.type() === 'error') { errs.push(m.text()); console.log('[console error]', m.text()); } });
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await wait(250);
// doors
await page.click('#btnDoors'); await page.evaluate(() => __app.advance(1.0));
const op = await page.evaluate(() => ({ L: +__app.DOORS.L.k.toFixed(2), R: +__app.DOORS.R.k.toFixed(2), label: document.getElementById('btnDoors').textContent }));
await page.click('#btnDoors'); await page.evaluate(() => __app.advance(1.0));
const cl = await page.evaluate(() => ({ L: +__app.DOORS.L.k.toFixed(2), R: +__app.DOORS.R.k.toFixed(2) }));
console.log('doors open/close:', op, cl);
// full auto cycle until 1 placed
await page.click('#btnReset'); await page.evaluate(() => __app.advance(0.9));
await page.click('#btnStart');
let st = null;
for (let i = 0; i < 1200; i++) {
  st = await page.evaluate(() => { __app.advance(0.05); return { count: __app.M.count, placed: __app.M.placed.length, step: __app.M.step, rt: +__app.M.runtime.toFixed(2), running: __app.M.running, part: !!__app.M.part, grip: +__app.M.gripper.toFixed(2), tubes: [__app.M.tubes.round.blocks.length, __app.M.tubes.square.blocks.length, __app.M.tubes.hex.blocks.length] }; });
  if (st.placed >= 1) break;
}
console.log('cycle placed:', st);
// estop / reset
await page.click('#btnEstop');
console.log('estop:', await page.evaluate(() => ({ estop: __app.M.estop, running: __app.M.running })));
await page.click('#btnReset'); await page.evaluate(() => __app.advance(0.9));
console.log('reset:', await page.evaluate(() => ({ estop: __app.M.estop, step: __app.M.step, count: __app.M.count, placed: __app.M.placed.length, tubes: [__app.M.tubes.round.blocks.length, __app.M.tubes.square.blocks.length, __app.M.tubes.hex.blocks.length] })));
// manual type + add + push empty/full
await page.evaluate(() => __app.setMode('manual'));
await page.click('.fbtn[data-add="square"]'); await page.click('#btnPush'); await page.evaluate(() => __app.advance(0.4));
console.log('manual:', await page.evaluate(() => ({ mode: __app.M.mode, sel: __app.M.selType, push: __app.M.push ? __app.M.push.type : null, tubes: [__app.M.tubes.round.blocks.length, __app.M.tubes.square.blocks.length, __app.M.tubes.hex.blocks.length] })));
console.log('errors:', errs.length, errs.slice(0, 4));
await browser.close();
