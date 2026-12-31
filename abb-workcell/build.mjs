// 构建：把 three.js + 所需 addons 打包为内联库，再与可读的 app.js 一起注入单文件 HTML
import { build } from 'esbuild';
import { readFileSync, writeFileSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';

const here = dirname(fileURLToPath(import.meta.url));
const outFile = join(here, '..', 'abb-robot-workcell.html');

const libRes = await build({
  entryPoints: [join(here, 'src/lib-entry.js')],
  bundle: true,
  format: 'iife',
  globalName: 'LIB',
  minify: true,
  write: false,
  target: ['es2020'],
  legalComments: 'none',
});
let lib = libRes.outputFiles[0].text;
const app = readFileSync(join(here, 'src/app.js'), 'utf8');
const tpl = readFileSync(join(here, 'src/template.html'), 'utf8');
// 蓝色校徽原图（裁剪为圆形透明 PNG）内嵌进单文件
const badgeUri = 'data:image/png;base64,' + readFileSync(join(here, 'src/badge.png')).toString('base64');

const safe = (s) => s.replace(/<\/script/gi, '<\\/script');
const html = tpl
  .replace('/*__BADGE__*/', () => badgeUri)
  .replace('/*__CABINET__*/', () => 'data:image/jpeg;base64,' + readFileSync(join(here, 'src/cabinet.jpg')).toString('base64'))
  .replace('/*__DRIVE__*/', () => 'data:image/png;base64,' + readFileSync(join(here, 'src/drive-labels.png')).toString('base64'))
  .replace('/*__LIB__*/', () => safe(lib))
  .replace('/*__APP__*/', () => safe(app));
writeFileSync(outFile, html);
console.log('built', outFile, (statSync(outFile).size / 1024).toFixed(0) + ' KB');
