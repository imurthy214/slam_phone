// Build core/generated/phone_ekf.wasm with clang's wasm32 target (LLVM 17 or
// later; set CLANG to its path if it is not on PATH). No libc: sqrt is a wasm
// instruction and sin, cos, exp and atan2 are imported from JavaScript's Math.
import {execFileSync} from 'node:child_process';
import {fileURLToPath} from 'node:url';

const root=fileURLToPath(new URL('..',import.meta.url));
const clang=process.env.CLANG??'clang';
execFileSync(clang,['--target=wasm32','-O2','-nostdlib','-ffreestanding',
  '-I','core/native/include','-I','core/generated',
  '-Wl,--no-entry','-Wl,--allow-undefined','-Wl,-z,stack-size=262144','-Wl,--strip-all',
  '-o','core/generated/phone_ekf.wasm','core/native/ekf_host.c','core/generated/PhoneMotionEKF_ode.c'],
  {cwd:root,stdio:'inherit'});
console.log('Wrote core/generated/phone_ekf.wasm');
