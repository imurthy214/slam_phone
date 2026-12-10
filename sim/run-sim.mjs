// Build SLAM Lab's simulator with an iPhone camera, without changing slam_web:
// clone slam_web at a pinned commit into a temporary folder, apply
// iphone-camera.patch (an "iPhone LiDAR · 640 × 480" camera mode), install,
// build and serve it. Then open Configuration, choose that camera under
// "RGB + depth resolution" and "Native Modelica SLAM" under Estimator.
//
// Usage: node sim/run-sim.mjs [--dir <folder>] [--no-serve]
// Needs git and Node 22+. The folder is disposable (default: system temp).
import {execFileSync} from 'node:child_process';
import {existsSync,mkdirSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {fileURLToPath} from 'node:url';
import {parseArgs} from 'node:util';

export const SLAM_WEB_REPOSITORY='https://github.com/CogniPilot/slam_web.git';
/** The upstream commit the patch was made and tested against. */
export const SLAM_WEB_REVISION='79a5b6c345a9063fb7882d87c816037ac8cb4ec0';

const {values}=parseArgs({options:{dir:{type:'string'},'no-serve':{type:'boolean'}}});
const dir=values.dir??join(tmpdir(),'slam_phone-sim','slam_web');
const patch=fileURLToPath(new URL('iphone-camera.patch',import.meta.url));
const npm=process.platform==='win32'?'npm.cmd':'npm';
const run=(command,args,cwd=dir)=>execFileSync(command,args,{cwd,stdio:'inherit',shell:process.platform==='win32'&&command===npm});

if(!existsSync(join(dir,'.git'))){
  mkdirSync(dir,{recursive:true});
  run('git',['clone','--filter=blob:none',SLAM_WEB_REPOSITORY,dir],process.cwd());
}
run('git',['fetch','origin',SLAM_WEB_REVISION]);
run('git',['checkout','--force','--detach',SLAM_WEB_REVISION]);
run('git',['submodule','update','--init','--recursive']);
run('git',['apply','--check',patch]);
run('git',['apply',patch]);
console.log(`slam_web ${SLAM_WEB_REVISION.slice(0,7)} + iPhone camera mode in ${dir}`);
run(npm,['ci']);
// Pinned native SLAM programs (about 45 MB): the iPhone mode runs the 640x480 one.
run('node',['scripts/slam-native-assets.mjs','--package']);
run(npm,['run','build']);
if(!values['no-serve'])run(npm,['run','preview','--','--port','4173']);
