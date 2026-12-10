// Build SLAM Lab's simulator with an iPhone camera, without changing slam_web:
// clone slam_web at a pinned commit into a temporary folder, apply
// iphone-camera.patch (an "iPhone LiDAR · 640 × 480" camera mode), install,
// build and serve it. Then open Configuration, choose that camera under
// "RGB + depth resolution" and "Native Modelica SLAM" under Estimator.
//
// Usage: node sim/run-sim.mjs [--dir <folder>] [--no-serve]
// Needs git and Node 22+. The folder is disposable (default: system temp).
import {execFileSync} from 'node:child_process';
import {cpSync,existsSync,mkdirSync,mkdtempSync,readFileSync,rmSync} from 'node:fs';
import {homedir,tmpdir} from 'node:os';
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
// Keep files byte-exact (no CRLF conversion on Windows): the native SLAM
// delivery is pinned to a hash of the Modelica sources.
const git=(args,cwd=dir)=>run('git',['-c','core.autocrlf=false',...args],cwd);

if(!existsSync(join(dir,'.git'))){
  mkdirSync(dir,{recursive:true});
  git(['clone','--filter=blob:none','--no-checkout',SLAM_WEB_REPOSITORY,dir],process.cwd());
  git(['config','core.autocrlf','false']);
}
git(['fetch','origin',SLAM_WEB_REVISION]);
git(['checkout','--force','--detach',SLAM_WEB_REVISION]);
// Only the Modelica library; its own nested tool checkouts are not needed.
git(['submodule','update','--init','--force','models/Libraries/CogniPilot']);
git(['-C','models/Libraries/CogniPilot','config','core.autocrlf','false']);
git(['-C','models/Libraries/CogniPilot','checkout','--force','HEAD','--','.']);
// A rerun reuses the folder: drop files an earlier patch added.
git(['clean','-fdq','--','src','tests']);
git(['apply','--check',patch]);
git(['apply',patch]);
console.log(`slam_web ${SLAM_WEB_REVISION.slice(0,7)} + iPhone camera mode in ${dir}`);
run(npm,['ci']);
// Compiler, 3D models and textures into public/, as slam_web's `npm run assets`.
run('node',['scripts/assets.mjs']);
// Pinned native SLAM programs (about 45 MB): the iPhone mode runs the 640x480 one.
try{run('node',['scripts/slam-native-assets.mjs','--package']);}
catch(error){
  if(process.platform!=='win32')throw error;
  installNativeOnWindows();
}
run(npm,['run','build']);
if(!values['no-serve'])run(npm,['run','preview','--','--port','4173']);

/** slam_web's installer runs whichever `tar` is first on PATH; Git Bash's
 * cannot open C:\ paths and Windows' prints CRLF listings it rejects. The
 * installer has already downloaded and hash-checked the archive, so unpack
 * it with Windows' tar and check the manifest against the pin here. */
function installNativeOnWindows(){
  const pin=JSON.parse(readFileSync(join(dir,'slam-native-package.json'),'utf8'));
  const cacheRoot=process.env.SLAM_NATIVE_CACHE_ROOT||join(homedir(),'scratch/slam_web/downloads/native-slam');
  const archive=join(cacheRoot,pin.sha256,pin.asset);
  if(!existsSync(archive))throw new Error(`Native SLAM download missing: ${archive}`);
  const unpacked=mkdtempSync(join(tmpdir(),'slam_phone-native-'));
  try{
    const tar=join(process.env.SystemRoot??'C:\\Windows','System32','tar.exe');
    const entries=execFileSync(tar,['--list','--file',archive],{encoding:'utf8'}).split(/\r?\n/).filter(Boolean);
    if(entries.some(e=>e!=='.'&&e!=='./'&&!/^(?:\.\/)?(?:manifest\.json|[a-f0-9]{16}-[A-Za-z0-9_.-]+)$/.test(e)))throw new Error('Unexpected native SLAM package entry');
    execFileSync(tar,['-xf',archive,'-C',unpacked]);
    const manifest=JSON.parse(readFileSync(join(unpacked,'manifest.json'),'utf8'));
    if((manifest.baseSourceSha256??manifest.sourceSha256)!==pin.sourceSha256||!manifest.profiles?.['640x480'])throw new Error('Native SLAM package manifest mismatch');
    const destination=join(dir,'public','vendor','slam');
    rmSync(destination,{recursive:true,force:true});mkdirSync(join(dir,'public','vendor'),{recursive:true});
    cpSync(unpacked,destination,{recursive:true});
    console.log('Pinned native SLAM assets ready (unpacked with Windows tar)');
  }finally{rmSync(unpacked,{recursive:true,force:true});}
}
