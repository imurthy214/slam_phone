import ekfUrl from '../../core/generated/phone_ekf.wasm?url';
import {PhoneEkf} from '../../core/src/ekf';
import {RateMeter,SampleClock,cameraHorizon,facingHeadingDegrees,initialTilt,initialYaw,phoneHorizon,type MotionSample} from '../../core/src/motion';
import {DeviceMotionSource,bestImuSource,type ImuSource} from '../../core/src/imu-sources';
import {AidingSources,type BaroReading,type CompassReading} from '../../core/src/aiding-sources';
import {BrowserCamera,NativeCamera} from '../../core/src/camera';
import {fieldOfViewDegrees} from '../../core/src/camera-profiles';
import {ImuCameraSync,type RgbdFrame} from '../../core/src/rgbd';
import {NATIVE_BRIDGE} from '../../core/src/native-bridge';

const $=<T extends HTMLElement>(id:string)=>document.getElementById(id) as T;
const imuButton=$<HTMLButtonElement>('imu-toggle'),imuStatus=$('imu-status'),rate=$<HTMLSelectElement>('prediction-rate');
const useCompass=$<HTMLInputElement>('use-compass'),useBaro=$<HTMLInputElement>('use-baro');
const cameraButton=$<HTMLButtonElement>('camera-toggle'),cameraStatus=$('camera-status');
const DEG=180/Math.PI;

const ekfReady=PhoneEkf.load(ekfUrl);
const clock=new SampleClock(),sensorRate=new RateMeter(),sync=new ImuCameraSync();
let source:ImuSource|undefined,ekf:PhoneEkf|undefined,seeded=false,substeps=0,stepTime=0,steps=0,lastSampleTime=0;

// ---- Compass and barometer -------------------------------------------------
let compass:CompassReading|undefined,compassTime=0,baro:BaroReading|undefined,baroTime=0;
const aiding=new AidingSources(reading=>{
  compass=reading;compassTime=performance.now();
  ekf?.aid({mag:reading.mag,magWeight:useCompass.checked?reading.weight:0});
},reading=>{
  baro=reading;baroTime=performance.now();
  ekf?.aid({baroHeight:reading.height-baroZero,baroWeight:useBaro.checked?1:0});
});
// The barometer's zero is wherever the EKF was last reset.
let baroZero=0;
useCompass.addEventListener('change',()=>ekf?.aid({magWeight:useCompass.checked&&compass?compass.weight:0}));
useBaro.addEventListener('change',()=>ekf?.aid({baroWeight:useBaro.checked&&baro?1:0}));
const fresh=(time:number)=>performance.now()-time<3000;

function onSample(sample:MotionSample,timestampMs:number){
  if(!ekf)return;
  sensorRate.add(timestampMs);sync.addImu(sample,timestampMs/1000);lastSampleTime=timestampMs;
  alignPendingFrames();
  const dt=clock.next(timestampMs);
  if(dt==='skip')return;
  if(dt==='first'||dt==='restart'||!seeded){
    // Seed tilt, and heading when the compass is already reading, from this
    // sample, so the estimate is right from the first frame.
    const seed=compass&&fresh(compassTime)&&compass.weight>0&&useCompass.checked
      ?{initialYaw:initialYaw(sample.accel,compass.mag),initialHeadingStd:.15}:{};
    ekf.reset({...initialTilt(sample.accel),...seed});ekf.maxStep=Number(rate.value);
    baroZero=baro?.height??0;
    ekf.aid({mag:compass?.mag??[0,1,0],magWeight:useCompass.checked&&compass?compass.weight:0,
      baroHeight:0,baroWeight:useBaro.checked&&baro?1:0});
    seeded=true;history.length=0;return;
  }
  const start=performance.now();
  substeps+=ekf.step(sample.accel,sample.gyro,dt);
  stepTime+=performance.now()-start;steps++;
  // An impossible reading can break the estimate for good: start again from the next sample.
  if(!ekf.state.quaternion.every(Number.isFinite))seeded=false;
}

async function startImu(){
  if(source)return;
  imuButton.disabled=true;
  try{
    source=bestImuSource();
    // iOS shows its motion prompt only from a tap: ask before any other await.
    const permission=source instanceof DeviceMotionSource?DeviceMotionSource.requestPermission():Promise.resolve();
    const orientation=AidingSources.requestPermission().catch(()=>{});
    ekf=await ekfReady;await permission;await orientation;
    seeded=false;clock.reset();
    await source.start(onSample);
    aiding.start();
    imuButton.textContent='Stop sensors';imuButton.setAttribute('aria-pressed','true');
    imuStatus.textContent=`Running · ${source.label}, requested ${source.requestedHz} Hz. Hold still for a moment.`;
  }catch(error){
    source?.stop();source=undefined;aiding.stop();
    imuStatus.textContent=error instanceof Error?error.message:String(error);
  }finally{imuButton.disabled=false;}
}
function stopImu(){
  source?.stop();source=undefined;aiding.stop();
  imuButton.textContent='Start sensors';imuButton.setAttribute('aria-pressed','false');
  imuStatus.textContent='Stopped.';
}
imuButton.addEventListener('click',()=>source?stopImu():startImu());
rate.addEventListener('change',()=>{if(ekf)ekf.maxStep=Number(rate.value);});

// ---- Views ------------------------------------------------------------------
type View='horizon'|'compass'|'hud';
let view:View='horizon';
const tabs:Record<View,HTMLButtonElement>={horizon:$('view-horizon'),compass:$('view-compass'),hud:$('view-hud')};
const panels:Record<View,HTMLElement>={horizon:$('panel-horizon'),compass:$('panel-compass'),hud:$('panel-hud')};
const video=$<HTMLVideoElement>('camera');
function show(next:View){
  view=next;
  for(const name of Object.keys(tabs) as View[]){
    tabs[name].setAttribute('aria-selected',String(name===next));panels[name].hidden=name!==next;
  }
  // The one <video> moves between the camera card and the HUD stage.
  const home=next==='hud'?$('hud-stage'):$('camera-home');
  if(video.parentElement!==home){home.prepend(video);if(video.srcObject)video.play().catch(()=>{});}
}
tabs.horizon.addEventListener('click',()=>show('horizon'));
tabs.compass.addEventListener('click',()=>show('compass'));
tabs.hud.addEventListener('click',()=>{
  show('hud');
  // One tap: sensors first (their permission prompt needs this tap), then the camera.
  const sensors=startImu();
  if(!camera)void sensors.then(()=>startCamera());
});

// ---- Drawing helpers ----------------------------------------------------------
function sizeCanvas(canvas:HTMLCanvasElement){
  const ratio=Math.min(devicePixelRatio||1,2),w=Math.round(canvas.clientWidth*ratio),h=Math.round(canvas.clientHeight*ratio);
  if(w&&h&&(canvas.width!==w||canvas.height!==h)){canvas.width=w;canvas.height=h;}
  return ratio;
}

const horizon=$<HTMLCanvasElement>('horizon').getContext('2d')!;
/** rotation: clockwise on screen, rad; elevation: line below the centre, rad. */
function drawHorizon(rotation:number,elevation:number){
  const c=horizon.canvas,w=c.width,h=c.height;
  horizon.save();horizon.clearRect(0,0,w,h);
  horizon.beginPath();horizon.arc(w/2,h/2,w/2,0,2*Math.PI);horizon.clip();
  horizon.translate(w/2,h/2);horizon.rotate(rotation);
  const offset=elevation*DEG*h/180;
  horizon.fillStyle='#2b6cb0';horizon.fillRect(-w,-2*h,2*w,2*h+offset);
  horizon.fillStyle='#7a5232';horizon.fillRect(-w,offset,2*w,2*h);
  horizon.strokeStyle='#fff';horizon.lineWidth=2;
  horizon.beginPath();horizon.moveTo(-w,offset);horizon.lineTo(w,offset);horizon.stroke();
  horizon.restore();
  horizon.strokeStyle='#52e0b0';horizon.lineWidth=4;
  horizon.beginPath();horizon.moveTo(w*.3,h/2);horizon.lineTo(w*.45,h/2);horizon.moveTo(w*.55,h/2);horizon.lineTo(w*.7,h/2);horizon.stroke();
}

const compassCanvas=$<HTMLCanvasElement>('compass').getContext('2d')!;
function drawCompass(heading:number,aided:boolean){
  const g=compassCanvas,c=g.canvas,w=c.width,r=w/2-8;
  g.clearRect(0,0,w,w);
  g.save();g.translate(w/2,w/2);
  g.fillStyle='#0b1220';g.beginPath();g.arc(0,0,r,0,2*Math.PI);g.fill();
  g.strokeStyle='#26324a';g.lineWidth=4;g.stroke();
  // The dial turns so the facing direction is at the top.
  g.rotate(-heading/DEG);
  for(let d=0;d<360;d+=5){
    const major=d%30===0;
    g.strokeStyle=major?'#e6edf7':'#5b6b86';g.lineWidth=major?4:2;
    g.beginPath();g.moveTo(0,-r+4);g.lineTo(0,-r+(major?36:20));g.stroke();
    if(major){
      const label=({0:'N',90:'E',180:'S',270:'W'} as Record<number,string>)[d]??String(d);
      g.fillStyle=d===0?'#fc8181':'#e6edf7';g.font=`600 ${label.length===1?44:28}px system-ui, sans-serif`;
      g.textAlign='center';g.textBaseline='middle';g.fillText(label,0,-r+66);
    }
    g.rotate(5/DEG);
  }
  g.restore();
  // Fixed lubber line and the heading in the middle.
  g.fillStyle='#52e0b0';g.beginPath();g.moveTo(w/2,4);g.lineTo(w/2-16,34);g.lineTo(w/2+16,34);g.closePath();g.fill();
  g.fillStyle='#e6edf7';g.font='700 88px system-ui, sans-serif';g.textAlign='center';g.textBaseline='middle';
  g.fillText(`${Math.round(heading)%360}°`,w/2,w/2-10);
  g.fillStyle=aided?'#52e0b0':'#f6ad55';g.font='500 28px system-ui, sans-serif';
  g.fillText(aided?'compass-corrected':'gyro only · drifts',w/2,w/2+56);
}

// The last minute of height: the EKF's and the barometer's.
const history:{t:number;ekf:number;baro?:number}[]=[];
const altitudeCanvas=$<HTMLCanvasElement>('altitude').getContext('2d')!;
function drawAltitude(now:number){
  const g=altitudeCanvas,c=g.canvas,w=c.width,h=c.height,pad=36;
  g.clearRect(0,0,w,h);
  while(history.length&&now-history[0].t>60_000)history.shift();
  const values=history.flatMap(p=>p.baro===undefined?[p.ekf]:[p.ekf,p.baro]);
  let lo=Math.min(-.5,...values),hi=Math.max(.5,...values);
  const span=hi-lo;lo-=span*.1;hi+=span*.1;
  const x=(t:number)=>pad+(w-pad-8)*(1-(now-t)/60_000),y=(v:number)=>h-20-(h-36)*(v-lo)/(hi-lo);
  g.strokeStyle='#26324a';g.lineWidth=1;g.fillStyle='#9aa8bf';g.font='20px system-ui, sans-serif';g.textAlign='right';g.textBaseline='middle';
  const step=span>8?2:span>3?1:.5;
  for(let v=Math.ceil(lo/step)*step;v<=hi;v+=step){g.beginPath();g.moveTo(pad,y(v));g.lineTo(w-8,y(v));g.stroke();g.fillText(`${v.toFixed(step<1?1:0)}`,pad-6,y(v));}
  g.textAlign='left';g.fillText('m · last 60 s',pad+6,14);
  const line=(pick:(p:typeof history[number])=>number|undefined,color:string)=>{
    g.strokeStyle=color;g.lineWidth=3;g.beginPath();let started=false;
    for(const p of history){const v=pick(p);if(v===undefined){started=false;continue;}
      if(started)g.lineTo(x(p.t),y(v));else{g.moveTo(x(p.t),y(v));started=true;}}
    g.stroke();
  };
  line(p=>p.baro,'#f6ad55');line(p=>p.ekf,'#52e0b0');
}

// ---- Camera HUD -------------------------------------------------------------------
const hud=$<HTMLCanvasElement>('hud').getContext('2d')!,hudBackground=$<HTMLCanvasElement>('hud-background').getContext('2d')!;
let nativeImage:ImageData|undefined,nativeImageDrawn=true,centreDepth:number|undefined;
const nativeCanvas=document.createElement('canvas'),nativeContext=nativeCanvas.getContext('2d')!;

function drawNativeBackground(){
  // ARKit frames are landscape (sensor orientation): turn them 90° clockwise for portrait.
  if(!nativeImage||nativeImageDrawn)return;
  nativeImageDrawn=true;
  nativeCanvas.width=nativeImage.width;nativeCanvas.height=nativeImage.height;nativeContext.putImageData(nativeImage,0,0);
  const g=hudBackground,c=g.canvas;sizeCanvas(c);
  const scale=Math.max(c.width/nativeImage.height,c.height/nativeImage.width);
  g.save();g.clearRect(0,0,c.width,c.height);g.translate(c.width/2,c.height/2);g.rotate(Math.PI/2);g.scale(scale,scale);
  g.drawImage(nativeCanvas,-nativeImage.width/2,-nativeImage.height/2);g.restore();
}

/** Focal length in screen pixels of the picture as shown (object-fit: cover). */
function displayFocal(c:HTMLCanvasElement){
  const k=camera?.intrinsics;
  if(!k){
    // Before the camera reports: nominal iPhone wide lens, 62° across the long side.
    return Math.max(c.width,c.height)/2/Math.tan(31/DEG);
  }
  if(camera instanceof NativeCamera){
    // Rotated a quarter turn: the image's width spans the screen's height.
    const scale=Math.max(c.width/k.height,c.height/k.width);return k.fx*scale;
  }
  const scale=Math.max(c.width/(video.videoWidth||k.width),c.height/(video.videoHeight||k.height));
  return k.fx*(video.videoWidth||k.width)/k.width*scale;
}

function panel(g:CanvasRenderingContext2D,x:number,y:number,lines:string[],ratio:number,align:'left'|'right'='left'){
  const size=13*ratio,lh=size*1.35,pad=8*ratio;
  g.font=`600 ${size}px ui-monospace, SFMono-Regular, Menlo, monospace`;
  const width=Math.max(...lines.map(l=>g.measureText(l).width))+2*pad,height=lines.length*lh+2*pad-(lh-size);
  const left=align==='left'?x:x-width;
  g.fillStyle='rgba(11,18,32,.8)';g.beginPath();g.roundRect(left,y,width,height,8*ratio);g.fill();
  g.fillStyle='#e6edf7';g.textAlign='left';g.textBaseline='top';
  lines.forEach((l,i)=>g.fillText(l,left+pad,y+pad+i*lh));
}

function drawHud(measurements:[string,string][],heading:number,aided:boolean,height:number,heightStd:number,q:readonly number[]|undefined){
  if(camera instanceof NativeCamera)drawNativeBackground();
  const g=hud,c=g.canvas,ratio=sizeCanvas(c),w=c.width,h=c.height;
  g.clearRect(0,0,w,h);
  if(!camera){
    g.fillStyle='#9aa8bf';g.font=`500 ${15*ratio}px system-ui, sans-serif`;g.textAlign='center';g.textBaseline='middle';
    g.fillText('Starting the camera…',w/2,h/2);
  }
  if(q){
    const {rotation,elevation}=cameraHorizon(q),f=displayFocal(c);
    g.save();g.translate(w/2,h/2);g.rotate(rotation);
    // Pitch ladder every 10° and the horizon itself.
    g.textBaseline='middle';g.font=`600 ${12*ratio}px system-ui, sans-serif`;
    for(let a=-60;a<=60;a+=10){
      const t=elevation-a/DEG;
      if(Math.abs(t)>1.2)continue;
      const y=f*Math.tan(t);
      if(Math.abs(y)>Math.hypot(w,h))continue;
      if(a===0){
        // A dark line underneath for contrast; canvas shadows are slow on phones.
        g.beginPath();g.moveTo(-w,y);g.lineTo(w,y);
        g.strokeStyle='rgba(0,0,0,.45)';g.lineWidth=7*ratio;g.stroke();
        g.strokeStyle='#52e0b0';g.lineWidth=3*ratio;g.stroke();
        g.fillStyle='#52e0b0';g.textAlign='right';g.fillText('HORIZON',w/2-10*ratio,y-12*ratio);
      }else{
        const half=(a%30===0?70:40)*ratio;
        g.strokeStyle='rgba(230,237,247,.75)';g.lineWidth=1.5*ratio;g.setLineDash(a<0?[6*ratio,5*ratio]:[]);
        g.beginPath();g.moveTo(-half,y);g.lineTo(half,y);g.stroke();g.setLineDash([]);
        g.fillStyle='rgba(230,237,247,.85)';g.textAlign='left';g.fillText(`${a>0?'+':''}${a}°`,half+6*ratio,y);
      }
    }
    g.restore();
    // Near flat the camera cannot see the horizon: point to it instead.
    const side=Math.sign(elevation)||1,down=f*Math.tan(Math.min(Math.abs(elevation),1.5))*side;
    const x=w/2-down*Math.sin(rotation),y=h/2+down*Math.cos(rotation);
    if(x<0||x>w||y<0||y>h){
      const reach=Math.min(w,h)*.22;
      g.save();g.translate(w/2,h/2);g.rotate(rotation+(side<0?Math.PI:0));g.translate(0,reach);
      g.fillStyle='#52e0b0';g.beginPath();g.moveTo(0,16*ratio);g.lineTo(-13*ratio,-6*ratio);g.lineTo(13*ratio,-6*ratio);g.closePath();g.fill();
      g.restore();
      g.fillStyle='#52e0b0';g.font=`600 ${13*ratio}px system-ui, sans-serif`;g.textAlign='center';g.textBaseline='middle';
      g.fillText(`Horizon ${Math.round(Math.abs(elevation)*DEG)}° away`,w/2,h/2+30*ratio);
    }
  }
  // Centre reticle: where the camera points.
  g.strokeStyle='#fff';g.lineWidth=2*ratio;
  g.beginPath();g.moveTo(w/2-22*ratio,h/2);g.lineTo(w/2-8*ratio,h/2);g.moveTo(w/2+8*ratio,h/2);g.lineTo(w/2+22*ratio,h/2);
  g.moveTo(w/2,h/2-8*ratio);g.lineTo(w/2,h/2-16*ratio);g.stroke();
  g.beginPath();g.arc(w/2,h/2,3*ratio,0,2*Math.PI);g.stroke();

  // Heading tape along the top.
  const tapeY=14*ratio,tapeH=34*ratio,pxPerDeg=w/90;
  g.fillStyle='rgba(11,18,32,.62)';g.fillRect(0,tapeY,w,tapeH);
  g.save();g.beginPath();g.rect(0,tapeY,w,tapeH);g.clip();
  g.textAlign='center';g.textBaseline='bottom';
  for(let d=Math.floor(heading-50);d<=heading+50;d++){
    if(d%5)continue;
    const x=w/2+(d-heading)*pxPerDeg,deg=((d%360)+360)%360,major=deg%15===0;
    g.strokeStyle='#e6edf7';g.lineWidth=(major?2:1)*ratio;
    g.beginPath();g.moveTo(x,tapeY);g.lineTo(x,tapeY+(major?10:6)*ratio);g.stroke();
    if(deg%45===0||deg%30===0){
      const label=({0:'N',45:'NE',90:'E',135:'SE',180:'S',225:'SW',270:'W',315:'NW'} as Record<number,string>)[deg]??String(deg);
      g.fillStyle=deg===0?'#fc8181':'#e6edf7';g.font=`600 ${13*ratio}px system-ui, sans-serif`;g.fillText(label,x,tapeY+tapeH-3*ratio);
    }
  }
  g.restore();
  g.fillStyle=aided?'#52e0b0':'#f6ad55';
  g.beginPath();g.moveTo(w/2,tapeY+tapeH);g.lineTo(w/2-7*ratio,tapeY+tapeH+10*ratio);g.lineTo(w/2+7*ratio,tapeY+tapeH+10*ratio);g.closePath();g.fill();
  g.font=`700 ${15*ratio}px system-ui, sans-serif`;g.textAlign='center';g.textBaseline='top';
  g.fillText(`${Math.round(heading)%360}°${aided?'':' (drifts)'}`,w/2,tapeY+tapeH+12*ratio);

  // Height box on the right, then the full measurement list at the bottom.
  panel(g,w-10*ratio,h*.38,['HEIGHT',`${height>=0?'+':''}${height.toFixed(2)} m`,`±${heightStd.toFixed(2)} m`],ratio,'right');
  grid(g,measurements,ratio);
}

/** Measurements in a compact two-column strip along the bottom. */
function grid(g:CanvasRenderingContext2D,rows:[string,string][],ratio:number){
  const c=g.canvas,w=c.width,h=c.height,size=12*ratio,lh=size*1.45,pad=8*ratio,perColumn=Math.ceil(rows.length/2);
  const height=perColumn*lh+2*pad-(lh-size),top=h-height-8*ratio,colW=(w-16*ratio)/2;
  g.fillStyle='rgba(11,18,32,.86)';g.beginPath();g.roundRect(8*ratio,top,w-16*ratio,height,8*ratio);g.fill();
  g.textBaseline='top';
  rows.forEach(([label,value],i)=>{
    const col=Math.floor(i/perColumn),x=8*ratio+col*colW+pad,y=top+pad+(i%perColumn)*lh;
    g.font=`600 ${size}px system-ui, sans-serif`;g.fillStyle='#9aa8bf';g.textAlign='left';g.fillText(label,x,y);
    g.font=`600 ${size}px ui-monospace, SFMono-Regular, Menlo, monospace`;g.fillStyle='#e6edf7';g.textAlign='right';
    g.fillText(value,x+colW-2*pad,y);
  });
}

// ---- Main display loop ------------------------------------------------------------
function readout(list:HTMLElement,rows:[string,string][]){
  list.replaceChildren(...rows.flatMap(([term,value])=>{
    const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=term;dd.textContent=value;return [dt,dd];
  }));
}

let lastUi=performance.now(),lastHistory=0,lastText=0,lastRates=performance.now(),prediction=0,cost=0;
let measurements:[string,string][]=[];
// Flat/upright reference of the horizon, and the step left to ease out after it changes.
let upright=false,shownElevation=0,horizonStep=0;
function frame(now:number){
  requestAnimationFrame(frame);
  if(now-lastUi<12)return;// up to 60 Hz, so the picture follows the phone; the EKF runs at the sensor's rate
  const elapsed=(now-lastUi)/1000;lastUi=now;
  const running=!!ekf&&seeded,s=running?ekf!.state:undefined;
  const level=s?phoneHorizon(s.quaternion,upright):{upright:false,rotation:0,elevation:0};
  if(level.upright!==upright){horizonStep=shownElevation-level.elevation;upright=level.upright;}
  horizonStep*=Math.exp(-elapsed/.1);shownElevation=level.elevation+horizonStep;
  const compassOn=!!compass&&fresh(compassTime)&&useCompass.checked&&compass.weight>0;
  const baroOn=!!baro&&fresh(baroTime)&&useBaro.checked;
  const heading=s?facingHeadingDegrees(s.quaternion):0;
  const height=s?s.position[2]:0,heightStd=s?s.heightStd:0;
  if(now-lastRates>=250){
    prediction=substeps*1000/(now-lastRates);cost=steps?stepTime*1000/steps:0;
    substeps=0;stepTime=0;steps=0;lastRates=now;
  }
  // Numbers change ten times a second: readable, and cheap enough not to hold up the drawing.
  const text=now-lastText>=100;if(text)lastText=now;
  if(s&&now-lastHistory>250){
    lastHistory=now;history.push({t:now,ekf:height,baro:baro&&fresh(baroTime)?baro.height-baroZero:undefined});
  }

  if(view==='horizon')drawHorizon(level.rotation,shownElevation);
  if(view==='compass'){drawCompass(heading,compassOn);drawAltitude(now);}
  const sensorHz=source&&now-lastSampleTime<500?sensorRate.hz:0;
  if(view==='hud'){
    const cam=s?cameraHorizon(s.quaternion):undefined;
    if(text||!measurements.length)measurements=[
      // Angles of the camera itself: up/down from level, and horizon tilt.
      ['PITCH',cam?`${(cam.elevation*DEG).toFixed(1)}°`:'—'],['ROLL',cam?`${(-cam.rotation*DEG).toFixed(1)}°`:'—'],
      ['HDG',`${heading.toFixed(0)}° ${compassOn?'mag':'gyro'}`],['TILT σ',s?`${(s.tiltStd*DEG).toFixed(2)}°`:'—'],
      ['BIAS',s?`${(Math.hypot(...s.gyroBias)*DEG).toFixed(3)}°/s`:'—'],['STILL',s?`${Math.round(s.stationarity*100)}%`:'—'],
      ['IMU',`${sensorHz.toFixed(0)} Hz`],['EKF',`${prediction.toFixed(0)} Hz`],
      ['CAM',camera?`${cameraRate.hz.toFixed(0)} Hz`:'—'],['IMU/FR',camera&&source?String(lastIntervals):'—'],
      ...(baroOn&&baro?.pressureKPa?[['BARO',`${baro.pressureKPa.toFixed(2)} kPa`] as [string,string]]:[]),
      ...(centreDepth!==undefined?[['DEPTH',`${centreDepth.toFixed(2)} m`] as [string,string]]:[]),
    ];
    drawHud(measurements,heading,compassOn,height,heightStd,s?.quaternion);
  }
  if(!s||!text)return;
  readout($('imu-readout'),[
    ['Roll · pitch',`${(-level.rotation*DEG).toFixed(1)}° · ${(level.elevation*DEG).toFixed(1)}° (${upright?'held upright':'lying flat'})`],
    ['Heading',`${heading.toFixed(1)}° ${compassOn?'(compass-corrected)':'(gyro only, drifts)'}`],
    ['Tilt σ · heading σ',`${(s.tiltStd*DEG).toFixed(2)}° · ${(s.headingStd*DEG).toFixed(1)}°`],
    ['Gyro bias',s.gyroBias.map(b=>(b*DEG).toFixed(3)).join(' ')+' °/s'],
    ['Stillness',`${Math.round(s.stationarity*100)}%`],
    ['Sensor rate',sensorHz?`${sensorHz.toFixed(0)} Hz (${source!.label})`:'—'],
    ['EKF prediction',`${prediction.toFixed(0)} Hz, ${cost.toFixed(0)} µs per sample`],
  ]);
  if(view==='compass')readout($('compass-readout'),[
    ['Compass',compass&&fresh(compassTime)?`${compass.source}${compass.accuracyDegrees!==undefined&&compass.accuracyDegrees>=0?`, ±${compass.accuracyDegrees.toFixed(0)}°`:''}${compass.weight===0?' (uncalibrated: wave the phone in a figure 8)':''}`:'not reading'],
    ['Compass vs EKF',compassOn?`${(s.headingInnovation*DEG).toFixed(1)}°`:'—'],
    ['Heading σ',`${(s.headingStd*DEG).toFixed(1)}°`],
    ['EKF height',`${height.toFixed(2)} m ± ${heightStd.toFixed(2)} m`],
    ['Barometer',baro&&fresh(baroTime)?`${(baro.height-baroZero).toFixed(2)} m${baro.pressureKPa?` · ${baro.pressureKPa.toFixed(2)} kPa`:''}`:'needs the iOS app (browsers have no barometer)'],
  ]);
}
requestAnimationFrame(frame);

// ---- Camera ------------------------------------------------------------------------
// RGB only in a browser; frames are paired with the IMU motion since the
// previous frame, the input a visual-inertial SLAM step takes.
let camera:BrowserCamera|NativeCamera|undefined,cameraRate=new RateMeter(),lastIntervals=0,frames=0,depthFrames=0;

// A frame can arrive before the IMU samples that cover it (they come in
// batches), so its time waits here until the IMU catches up.
const pendingFrames:number[]=[];
function alignPendingFrames(){
  while(pendingFrames.length){
    const intervals=sync.addFrame(pendingFrames[0]);
    if(!intervals)return;
    pendingFrames.shift();lastIntervals=intervals.length;
  }
}
function onCameraFrame(frame:RgbdFrame){
  cameraRate.add(frame.time*1000);frames++;
  pendingFrames.push(frame.time);if(pendingFrames.length>30)pendingFrames.shift();
  alignPendingFrames();
  if(frame.depth&&frame.depthIntrinsics){
    depthFrames++;
    const k=frame.depthIntrinsics,d=frame.depth[Math.round(k.cy)*k.width+Math.round(k.cx)];
    centreDepth=d>0&&Number.isFinite(d)?d:undefined;
  }
  if(camera instanceof NativeCamera&&view==='hud'){
    const image=new ImageData(frame.width,frame.height);
    for(let i=0,j=0;j<frame.rgb.length;i+=4,j+=3){image.data[i]=frame.rgb[j];image.data[i+1]=frame.rgb[j+1];image.data[i+2]=frame.rgb[j+2];image.data[i+3]=255;}
    nativeImage=image;nativeImageDrawn=false;
  }
}

async function startCamera(){
  if(camera)return;
  cameraButton.disabled=true;
  try{
    camera=NativeCamera.available()?new NativeCamera():new BrowserCamera(video);
    video.hidden=camera instanceof NativeCamera;
    await camera.start(onCameraFrame);
    cameraButton.textContent='Stop camera';cameraButton.setAttribute('aria-pressed','true');
    const k=camera.intrinsics;
    cameraStatus.textContent=camera instanceof NativeCamera?'ARKit camera and LiDAR depth from the iOS app.':
      `${k!.width}×${k!.height} · ${fieldOfViewDegrees(k!).horizontal.toFixed(0)}° × ${fieldOfViewDegrees(k!).vertical.toFixed(0)}° field of view (nominal iPhone wide lens). Depth needs the iOS app's LiDAR.`;
  }catch(error){
    camera?.stop();camera=undefined;video.hidden=true;
    cameraStatus.textContent=error instanceof Error?error.message:String(error);
  }finally{cameraButton.disabled=false;}
}
function stopCamera(){
  camera?.stop();camera=undefined;video.hidden=true;sync.reset();pendingFrames.length=0;centreDepth=undefined;nativeImage=undefined;
  hudBackground.clearRect(0,0,hudBackground.canvas.width,hudBackground.canvas.height);
  cameraButton.textContent='Start camera';cameraButton.setAttribute('aria-pressed','false');
  cameraStatus.textContent='Stopped.';
}
cameraButton.addEventListener('click',()=>camera?stopCamera():startCamera());
setInterval(()=>{
  if(!camera?.intrinsics)return;
  const k=camera.intrinsics;
  readout($('camera-readout'),[
    ['Frame rate',`${cameraRate.hz.toFixed(0)} Hz`],
    ['Intrinsics',`fx ${k.fx.toFixed(0)} · fy ${k.fy.toFixed(0)} · cx ${k.cx.toFixed(0)} · cy ${k.cy.toFixed(0)}`],
    ['IMU per frame',source?`${lastIntervals} samples`:'start sensors to align IMU'],
    ['Frames',depthFrames?`${frames} (${depthFrames} with LiDAR depth)`:String(frames)],
    ...(centreDepth!==undefined?[['Depth at centre',`${centreDepth.toFixed(2)} m`] as [string,string]]:[]),
  ]);
},500);

NATIVE_BRIDGE.onStatus(message=>{imuStatus.textContent=message;});
