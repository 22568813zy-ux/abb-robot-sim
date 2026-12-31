import { build } from 'esbuild';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
const here = dirname(fileURLToPath(import.meta.url));
const res = await build({
  entryPoints: [join(here, 'src/export-entry.js')],
  bundle: true, format: 'iife', globalName: 'EXPORTLIB', minify: false, write: false, target: ['es2020'],
});
import { writeFileSync } from 'node:fs';
writeFileSync(join(here, 'export-bundle.js'), res.outputFiles[0].text);
console.log('export bundle', (res.outputFiles[0].text.length / 1024).toFixed(0) + ' KB');
