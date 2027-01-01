// 构建：把 three.js + 所需 addons 打包为内联库，再与可读的 app.js 一起注入单文件 HTML
import { build } from 'esbuild';
import { readFileSync, writeFileSync, statSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';

const here = dirname(fileURLToPath(import.meta.url));
const outFile = join(here, '..', 'abb-robot-workcell.html');

// 可显式复用同版本离线库。只提取库脚本，不复制旧应用和照片。
const previous=process.env.WORKCELL_LIB_HTML;
const libRes = previous ? null : await build({
  entryPoints: [join(here, 'src/lib-entry.js')],
  bundle: true,
  format: 'iife',
  globalName: 'LIB',
  minify: true,
  write: false,
  target: ['es2020'],
  legalComments: 'none',
});
const lib = previous ? readFileSync(previous,'utf8').match(/<script>(var LIB=[\s\S]*?)<\/script>/)?.[1] : libRes.outputFiles[0].text;
if(!lib)throw Error('找不到内嵌 LIB 脚本');
const app = readFileSync(join(here, 'src/app.js'), 'utf8');
const tpl = readFileSync(join(here, 'src/template.html'), 'utf8');
// 蓝色校徽原图（裁剪为圆形透明 PNG）内嵌进单文件
const badgeUri = 'data:image/png;base64,' + readFileSync(join(here, 'src/badge.png')).toString('base64');

const safe = (s) => s.replace(/<\/script/gi, '<\\/script');
// 实拍含教室人员。默认构建不含实拍，仅在本机指定已确认的离线稿时嵌入。
let photos=[];
const local=process.env.LOCAL_REVIEW_HTML;
if(local){
  const data=readFileSync(local,'utf8');
  const line=data.split('\n').find(s=>s.startsWith('const items='));
  const embedded=data.match(/<script type="application\/json" id="photos">([^<]+)<\/script>/)?.[1];
  photos=JSON.parse(embedded || line.slice('const items='.length)).map(({key,name,art,real})=>{
    if(!/^data:image\/png;base64,[A-Za-z0-9+/=]+$/.test(art) || !/^data:image\/jpeg;base64,[A-Za-z0-9+/=]+$/.test(real))throw Error('图片格式不符');
    return {key,name,art,real};
  });
  if(photos.map(p=>p.key).join()!=='front,side,station,tools,left,back')throw Error('机位不符');
}

const html = tpl
  .replace("/*__PHOTOS__*/", () => JSON.stringify(photos))
  .replace('/*__BADGE__*/', () => badgeUri)
  .replace('/*__CABINET__*/', () => 'data:image/jpeg;base64,' + readFileSync(join(here, 'src/cabinet.jpg')).toString('base64'))
  .replace('/*__DRIVE__*/', () => 'data:image/png;base64,' + readFileSync(join(here, 'src/drive-labels.png')).toString('base64'))
  .replace('/*__LIB__*/', () => safe(lib))
  .replace('/*__APP__*/', () => safe(app));
writeFileSync(outFile, html);
console.log('built', outFile, (statSync(outFile).size / 1024).toFixed(0) + ' KB');
