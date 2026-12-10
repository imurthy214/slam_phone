// Regenerate core/generated/PhoneMotionEKF_ode.{c,h} from models/PhoneMotionEKF.mo
// with Rumoca's c-ode target. The npm package bundles the compiler but not
// the target templates, so the pinned templates live in scripts/templates.
import init,* as rumoca from '@cognipilot/rumoca';
import {readFile,writeFile} from 'node:fs/promises';

const pkg=new URL('node_modules/@cognipilot/rumoca/',new URL('..',import.meta.url));
const root=new URL('..',import.meta.url);
const wasm=await readFile(new URL('rumoca_bind_wasm_bg.wasm',pkg));
await init({module_or_path:wasm});
const template=name=>readFile(new URL(`scripts/templates/c-ode/${name}`,root),'utf8');
const manifest=await template('target.toml');
const templates={'model_ode.c.jinja':await template('model_ode.c.jinja'),'model_ode.h.jinja':await template('model_ode.h.jinja')};
const source=await readFile(new URL('models/PhoneMotionEKF.mo',root),'utf8');
const result=rumoca.render_target_for_source(source,'PhoneMotionEKF','c-ode',manifest,JSON.stringify(templates));
if(!result?.ok)throw new Error('Rumoca c-ode render failed');
for(const file of result.files)await writeFile(new URL(`core/generated/${file.path}`,root),file.content);
console.log(`Rumoca ${rumoca.get_version()} (${rumoca.get_git_commit()}): wrote ${result.files.map(f=>f.path).join(', ')}`);
