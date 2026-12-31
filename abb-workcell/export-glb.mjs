import puppeteer from 'puppeteer-core';
import { pathToFileURL, fileURLToPath } from 'node:url';
import { join, dirname } from 'node:path';
import { writeFileSync, statSync } from 'node:fs';
const here = dirname(fileURLToPath(import.meta.url));
const url = pathToFileURL(join(here, '..', 'abb-robot-workcell.html')).href + '?test=1&quality=high';
const browser = await puppeteer.launch({ executablePath: 'C:/Program Files/Google/Chrome/Application/chrome.exe', headless: 'new', args: ['--no-sandbox','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader'] });
const page = await browser.newPage();
page.on('pageerror', (e) => console.log('[pageerror]', e.message));
page.on('console', (m) => { if (m.type() === 'error') console.log('[console error]', m.text()); });
await page.goto(url, { waitUntil: 'load', timeout: 90000 });
await page.waitForFunction('window.__ready === true', { timeout: 90000 });
await page.addScriptTag({ path: join(here, 'export-bundle.js') });
const info = await page.evaluate(async () => {
  const { GLTFExporter, mergeGeometries } = EXPORTLIB;
  const world = __app.scene.getObjectByName('world');
  world.updateMatrixWorld(true);
  let MeshCtor = null, Matrix4Ctor = null;
  const insts = [];
  world.traverse((o) => {
    if (!MeshCtor && o.isMesh && !o.isInstancedMesh) MeshCtor = o.constructor;
    if (o.isInstancedMesh) { insts.push(o); Matrix4Ctor = o.matrixWorld.constructor; }
  });
  // 把动态零件（料筒内的 12 个料块等 scene 根节点下的网格）并入 world
  const scene = __app.scene;
  for (const c of Array.from(scene.children)) {
    if (c === world) continue;
    if (c.isMesh && c.material && c.material.name !== 'floor' && c.material.name !== 'yellowLine') {
      c.updateWorldMatrix(true, false);
      scene.remove(c); world.add(c);
    }
  }
  // 去掉地面与黄色警示线（Blender 里重新布置实训室地面/光照）
  const toRemove = [];
  world.traverse((o) => {
    if (o.isMesh && o.geometry && o.geometry.type === 'CircleGeometry') toRemove.push(o);
    if (o.isMesh && o.material && o.material.name === 'yellowLine') toRemove.push(o);
  });
  for (const o of toRemove) { if (o.parent) o.parent.remove(o); }
  world.updateMatrixWorld(true);
  let instCount = 0;
  const meshes = [];
  for (const im of insts) {
    const geos = [];
    const tmp = new Matrix4Ctor();
    for (let i = 0; i < im.count; i++) {
      im.getMatrixAt(i, tmp);
      const g = im.geometry.clone();
      const mat = new Matrix4Ctor().multiplyMatrices(im.matrixWorld, tmp);
      g.applyMatrix4(mat);
      geos.push(g);
    }
    const merged = mergeGeometries(geos, false);
    for (const g of geos) g.dispose();
    if (!merged) { console.log('merge failed', im.name); continue; }
    const mesh = new MeshCtor(merged, im.material);
    mesh.name = 'baked_' + (im.name || 'inst');
    mesh.castShadow = im.castShadow; mesh.receiveShadow = im.receiveShadow;
    meshes.push(mesh);
    instCount += im.count;
  }
  for (const im of insts) im.parent.remove(im);
  for (const mesh of meshes) world.add(mesh);
  const exporter = new GLTFExporter();
  const buf = await new Promise((resolve, reject) => {
    exporter.parse(world, (res) => resolve(res), (err) => reject(err), { binary: true, onlyVisible: true, maxTextureSize: 2048 });
  });
  const bytes = new Uint8Array(buf);
  let bin = '';
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) bin += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk));
  return { b64: btoa(bin), instBaked: insts.length, instCount, size: bytes.length };
});
const out = join(here, '..', 'blender', 'workcell.glb');
writeFileSync(out, Buffer.from(info.b64, 'base64'));
console.log('GLB written:', out, (statSync(out).size / 1048576).toFixed(2) + ' MB', 'instanced meshes baked:', info.instBaked, 'instances:', info.instCount);
await browser.close();
