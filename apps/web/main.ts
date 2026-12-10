import ekfUrl from '../../core/generated/phone_ekf.wasm?url';
import {PhoneEkf} from '../../core/src/ekf';
import {RateMeter,SampleClock,eulerDegrees,initialTilt,type MotionSample} from '../../core/src/motion';
import {DeviceMotionSource,bestImuSource,type ImuSource} from '../../core/src/imu-sources';
import {BrowserCamera,NativeCamera} from '../../core/src/camera';
import {fieldOfViewDegrees} from '../../core/src/camera-profiles';
import {ImuCameraSync} from '../../core/src/rgbd';
import {NATIVE_BRIDGE} from '../../core/src/native-bridge';

const $=<T extends HTMLElement>(id:string)=>document.getElementById(id) as T;
const imuButton=$<HTMLButtonElement>('imu-toggle'),imuStatus=$('imu-status'),rate=$<HTMLSelectElement>('prediction-rate');
const cameraButton=$<HTMLButtonElement>('camera-toggle'),cameraStatus=$('camera-status');
const horizon=$<HTMLCanvasElement>('horizon').getContext('2d')!;
const DEG=180/Math.PI;

const ekfReady=PhoneEkf.load(ekfUrl);
const clock=new SampleClock(),sensorRate=new RateMeter(),sync=new ImuCameraSync();
let source:ImuSource|undefined,ekf:PhoneEkf|undefined,seeded=false,substeps=0,stepTime=0,steps=0,lastSampleTime=0;

function onSample(sample:MotionSample,timestampMs:number){
  if(!ekf)return;
  sensorRate.add(timestampMs);sync.addImu(sample,timestampMs/1000);lastSampleTime=timestampMs;
  const dt=clock.next(timestampMs);
  if(dt==='skip')return;
  if(dt==='first'||dt==='restart'||!seeded){
    // Seed tilt from this sample, so the estimate is right from the first frame.
    ekf.reset(initialTilt(sample.accel));ekf.maxStep=Number(rate.value);seeded=true;return;
  }
  const start=performance.now();
  substeps+=ekf.step(sample.accel,sample.gyro,dt);
  stepTime+=performance.now()-start;steps++;
}

async function startImu(){
  imuButton.disabled=true;
  try{
    source=bestImuSource();
    // iOS shows its motion prompt only from a tap: ask before any other await.
    const permission=source instanceof DeviceMotionSource?DeviceMotionSource.requestPermission():Promise.resolve();
    ekf=await ekfReady;await permission;
    seeded=false;clock.reset();
    await source.start(onSample);
    imuButton.textContent='Stop sensors';imuButton.setAttribute('aria-pressed','true');
    imuStatus.textContent=`Running · ${source.label}, requested ${source.requestedHz} Hz. Hold still for a moment.`;
  }catch(error){
    source?.stop();source=undefined;
    imuStatus.textContent=error instanceof Error?error.message:String(error);
  }finally{imuButton.disabled=false;}
}
function stopImu(){
  source?.stop();source=undefined;
  imuButton.textContent='Start sensors';imuButton.setAttribute('aria-pressed','false');
  imuStatus.textContent='Stopped.';
}
imuButton.addEventListener('click',()=>source?stopImu():startImu());
rate.addEventListener('change',()=>{if(ekf)ekf.maxStep=Number(rate.value);});

function drawHorizon(roll:number,pitch:number){
  const c=horizon.canvas,w=c.width,h=c.height;
  horizon.save();horizon.clearRect(0,0,w,h);
  horizon.beginPath();horizon.arc(w/2,h/2,w/2,0,2*Math.PI);horizon.clip();
  horizon.translate(w/2,h/2);horizon.rotate(-roll/DEG);
  const offset=Math.max(-90,Math.min(90,pitch))*h/180;
  horizon.fillStyle='#2b6cb0';horizon.fillRect(-w,-2*h,2*w,2*h+offset);
  horizon.fillStyle='#7a5232';horizon.fillRect(-w,offset,2*w,2*h);
  horizon.strokeStyle='#fff';horizon.lineWidth=2;
  horizon.beginPath();horizon.moveTo(-w,offset);horizon.lineTo(w,offset);horizon.stroke();
  horizon.restore();
  horizon.strokeStyle='#52e0b0';horizon.lineWidth=4;
  horizon.beginPath();horizon.moveTo(w*.3,h/2);horizon.lineTo(w*.45,h/2);horizon.moveTo(w*.55,h/2);horizon.lineTo(w*.7,h/2);horizon.stroke();
}

function readout(list:HTMLElement,rows:[string,string][]){
  list.replaceChildren(...rows.flatMap(([term,value])=>{
    const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=term;dd.textContent=value;return [dt,dd];
  }));
}

let lastUi=performance.now();
function frame(now:number){
  requestAnimationFrame(frame);
  if(now-lastUi<33)return;// 30 Hz display; the EKF itself runs at the sensor's rate
  const elapsed=(now-lastUi)/1000;lastUi=now;
  if(!ekf||!seeded){drawHorizon(0,0);return;}
  const s=ekf.state,e=eulerDegrees(s.quaternion);
  drawHorizon(e.roll,e.pitch);
  const prediction=substeps/elapsed,cost=steps?stepTime*1000/steps:0;
  substeps=0;stepTime=0;steps=0;
  readout($('imu-readout'),[
    ['Roll · pitch',`${e.roll.toFixed(1)}° · ${e.pitch.toFixed(1)}°`],
    ['Heading',`${e.yaw.toFixed(1)}° (gyro only, drifts)`],
    ['Tilt σ',`${(s.attitudeStd[0]*DEG).toFixed(2)}° / ${(s.attitudeStd[1]*DEG).toFixed(2)}°`],
    ['Gyro bias',s.gyroBias.map(b=>(b*DEG).toFixed(3)).join(' ')+' °/s'],
    ['Stillness',`${Math.round(s.stationarity*100)}%`],
    ['Sensor rate',source&&now-lastSampleTime<500?`${sensorRate.hz.toFixed(0)} Hz (${source.label})`:'—'],
    ['EKF prediction',`${prediction.toFixed(0)} Hz, ${cost.toFixed(0)} µs per sample`],
  ]);
}
requestAnimationFrame(frame);

// Camera: RGB only in a browser; frames are paired with the IMU motion since
// the previous frame, the input a visual-inertial SLAM step takes.
const video=$<HTMLVideoElement>('camera');
let camera:BrowserCamera|NativeCamera|undefined,cameraRate=new RateMeter(),lastIntervals=0,frames=0,depthFrames=0;
cameraButton.addEventListener('click',async()=>{
  if(camera){
    camera.stop();camera=undefined;video.hidden=true;sync.reset();
    cameraButton.textContent='Start camera';cameraButton.setAttribute('aria-pressed','false');
    cameraStatus.textContent='Stopped.';return;
  }
  cameraButton.disabled=true;
  try{
    camera=NativeCamera.available()?new NativeCamera():new BrowserCamera(video);video.hidden=camera instanceof NativeCamera;
    await camera.start(frame=>{
      cameraRate.add(frame.time*1000);frames++;if(frame.depth)depthFrames++;
      const intervals=sync.addFrame(frame.time);
      if(intervals)lastIntervals=intervals.length;
    });
    cameraButton.textContent='Stop camera';cameraButton.setAttribute('aria-pressed','true');
    const k=camera.intrinsics;
    cameraStatus.textContent=camera instanceof NativeCamera?'ARKit camera and LiDAR depth from the iOS app.':
      `${k!.width}×${k!.height} · ${fieldOfViewDegrees(k!).horizontal.toFixed(0)}° × ${fieldOfViewDegrees(k!).vertical.toFixed(0)}° field of view (nominal iPhone wide lens). Depth needs the iOS app's LiDAR.`;
  }catch(error){
    camera?.stop();camera=undefined;video.hidden=true;
    cameraStatus.textContent=error instanceof Error?error.message:String(error);
  }finally{cameraButton.disabled=false;}
});
setInterval(()=>{
  if(!camera?.intrinsics)return;
  const k=camera.intrinsics;
  readout($('camera-readout'),[
    ['Frame rate',`${cameraRate.hz.toFixed(0)} Hz`],
    ['Intrinsics',`fx ${k.fx.toFixed(0)} · fy ${k.fy.toFixed(0)} · cx ${k.cx.toFixed(0)} · cy ${k.cy.toFixed(0)}`],
    ['IMU per frame',source?`${lastIntervals} samples`:'start sensors to align IMU'],
    ['Frames',depthFrames?`${frames} (${depthFrames} with LiDAR depth)`:String(frames)],
  ]);
},500);

NATIVE_BRIDGE.onStatus(message=>{imuStatus.textContent=message;});
