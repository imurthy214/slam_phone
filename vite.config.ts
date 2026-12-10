import {defineConfig} from 'vite';
import {fileURLToPath} from 'node:url';

const root=fileURLToPath(new URL('.',import.meta.url));
export default defineConfig({
  root:fileURLToPath(new URL('apps/web',import.meta.url)),
  base:'./',
  build:{outDir:fileURLToPath(new URL('dist',import.meta.url)),emptyOutDir:true,target:'es2022'},
  server:{host:true,fs:{allow:[root]}},
  preview:{host:true},
});
