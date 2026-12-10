import {AccelSignDetector,motionSample,type MotionSample} from './motion';
import {NATIVE_BRIDGE,type NativeImuSample} from './native-bridge';

/** One IMU stream. Samples are in the device frame (x right, y toward the top
 * of the screen, z out of the screen), specific force in m/s², rate in rad/s;
 * timestamps are milliseconds on one monotonic clock. */
export interface ImuSource {
  readonly id:'native'|'generic-sensor'|'device-motion';
  readonly label:string;
  /** Rate the source asked for; the delivered rate is measured separately. */
  readonly requestedHz:number;
  start(onSample:(sample:MotionSample,timestampMs:number)=>void):Promise<void>;
  stop():void;
}

/** Native app bridge (apps/ios): CoreMotion at 100 Hz or more. */
export class NativeImuSource implements ImuSource {
  readonly id='native';readonly label='iOS app · CoreMotion';
  private off?:()=>void;
  constructor(readonly requestedHz=100){}
  static available(){return typeof window!=='undefined'&&!!window.webkit?.messageHandlers?.slamPhone;}
  async start(onSample:(sample:MotionSample,timestampMs:number)=>void){
    this.off=NATIVE_BRIDGE.onImu((s:NativeImuSample)=>onSample({accel:s.accel,gyro:s.gyro},s.t*1000));
    NATIVE_BRIDGE.send({type:'start-imu',hz:this.requestedHz});
  }
  stop(){this.off?.();this.off=undefined;NATIVE_BRIDGE.send({type:'stop-imu'});}
}

interface SensorLike extends EventTarget {x?:number|null;y?:number|null;z?:number|null;timestamp?:number|null;start():void;stop():void}
type SensorConstructor=new (options:{frequency:number;referenceFrame?:'device'|'screen'})=>SensorLike;

/** Generic Sensor API (Chrome on Android). It accepts a requested frequency,
 * which the browser clamps to what the device and its policy allow. Each
 * gyroscope reading is paired with the latest accelerometer reading. */
export class GenericSensorSource implements ImuSource {
  readonly id='generic-sensor';readonly label='Generic Sensor API';
  private sensors:SensorLike[]=[];
  constructor(readonly requestedHz=200){}
  static available(){
    const w=globalThis as unknown as Record<string,unknown>;
    return typeof w.Accelerometer==='function'&&typeof w.Gyroscope==='function';
  }
  async start(onSample:(sample:MotionSample,timestampMs:number)=>void){
    const w=globalThis as unknown as {Accelerometer:SensorConstructor;Gyroscope:SensorConstructor};
    const permissions=(navigator as Navigator&{permissions?:Permissions}).permissions;
    for(const name of ['accelerometer','gyroscope']){
      const state=await permissions?.query({name:name as PermissionName}).then(s=>s.state,()=>'prompt');
      if(state==='denied')throw new Error(`Permission for the ${name} was denied`);
    }
    const accel=new w.Accelerometer({frequency:this.requestedHz,referenceFrame:'device'});
    const gyro=new w.Gyroscope({frequency:this.requestedHz,referenceFrame:'device'});
    let force:[number,number,number]|undefined;
    accel.addEventListener('reading',()=>{
      if([accel.x,accel.y,accel.z].every(Number.isFinite))force=[accel.x!,accel.y!,accel.z!];
    });
    gyro.addEventListener('reading',()=>{
      if(!force||![gyro.x,gyro.y,gyro.z].every(Number.isFinite))return;
      onSample({accel:[...force],gyro:[gyro.x!,gyro.y!,gyro.z!]},gyro.timestamp??performance.now());
    });
    const failed=new Promise<never>((_,reject)=>{
      for(const sensor of [accel,gyro])sensor.addEventListener('error',event=>
        reject(new Error((event as Event&{error?:Error}).error?.message??'Sensor error')),{once:true});
    });
    accel.start();gyro.start();this.sensors=[accel,gyro];
    // Surface a start-up error (no sensor, blocked by policy) promptly.
    await Promise.race([failed,new Promise(resolve=>setTimeout(resolve,300))]);
  }
  stop(){for(const sensor of this.sensors)sensor.stop();this.sensors=[];}
}

type MotionPermission={requestPermission?:()=>Promise<'granted'|'denied'>};

/** DeviceMotion events (Safari on iOS, and the fallback elsewhere). Browsers
 * fix the rate, about 60 Hz on iPhone. Call start() from a tap: iOS asks for
 * permission only in response to one. */
export class DeviceMotionSource implements ImuSource {
  readonly id='device-motion';readonly label='DeviceMotion events';readonly requestedHz=60;
  private listeners:[string,EventListener][]=[];
  static available(){return typeof window!=='undefined'&&'DeviceMotionEvent' in window;}
  static async requestPermission(){
    for(const api of [globalThis.DeviceMotionEvent,globalThis.DeviceOrientationEvent] as unknown as MotionPermission[]){
      if(typeof api?.requestPermission==='function'&&await api.requestPermission()!=='granted')
        throw new Error('Motion access was not allowed. Allow Motion & Orientation Access for this site, then reload.');
    }
  }
  async start(onSample:(sample:MotionSample,timestampMs:number)=>void){
    await DeviceMotionSource.requestPermission();
    const sign=new AccelSignDetector();
    const orientation=(event:Event)=>{
      const e=event as DeviceOrientationEvent,last=latest;
      if(last&&e.beta!==null&&e.gamma!==null)sign.add(last,e.beta,e.gamma);
    };
    let latest:[number,number,number]|undefined;
    const motion=(event:Event)=>{
      const e=event as DeviceMotionEvent,raw=motionSample(e);
      if(!raw)return;latest=raw.accel;
      onSample(motionSample(e,sign.sign)!,e.timeStamp);
    };
    window.addEventListener('deviceorientation',orientation);
    window.addEventListener('devicemotion',motion);
    this.listeners=[['deviceorientation',orientation],['devicemotion',motion]];
  }
  stop(){for(const [type,listener] of this.listeners)window.removeEventListener(type,listener);this.listeners=[];}
}

/** The fastest source this browser offers. */
export function bestImuSource():ImuSource {
  if(NativeImuSource.available())return new NativeImuSource();
  if(GenericSensorSource.available())return new GenericSensorSource();
  return new DeviceMotionSource();
}
