/** Message protocol between the web app and the native iOS app
 * (apps/ios), which hosts this web app in a WKWebView.
 *
 * Native → web: the app calls `window.slamPhoneNative.receive(json)` with
 * one message, or a batch array, at a time.
 * Web → native: `window.webkit.messageHandlers.slamPhone.postMessage(msg)`.
 *
 * Times are seconds on the device's monotonic clock (ProcessInfo.systemUptime,
 * the clock CoreMotion and ARKit stamp their samples with), so IMU and camera
 * samples line up without any conversion. */
export interface NativeImuSample {
  type:'imu';t:number;
  /** Specific force, m/s², device frame (x right, y up the screen, z out). */
  accel:[number,number,number];
  /** Angular rate, rad/s, device frame. */
  gyro:[number,number,number];
}
export interface NativeCameraIntrinsics {fx:number;fy:number;cx:number;cy:number;width:number;height:number}
/** One ARKit frame: camera image and LiDAR depth, already downsampled by the
 * app. Pixel buffers travel as base64 so the message stays JSON. */
export interface NativeRgbdFrame {
  type:'rgbd';t:number;
  rgb:{width:number;height:number;base64:string};
  /** Little-endian float32 metres, row-major, top row first; 0 = no return. */
  depth?:{width:number;height:number;base64:string;confidenceBase64?:string};
  /** Intrinsics of the rgb image as sent (ARKit's, scaled to its size). */
  intrinsics:NativeCameraIntrinsics;
  /** ARKit's own camera pose, column-major 4×4, for comparison only. */
  arkitPose?:number[];
}
/** Calibrated magnetic field from CMDeviceMotion, µT, device frame;
 * accuracy is CMMagneticFieldCalibrationAccuracy (-1 uncalibrated … 2 high). */
export interface NativeMagSample {type:'mag';t:number;field:[number,number,number];accuracy:number}
/** CMAltimeter: height relative to the start, m, and pressure, kPa. */
export interface NativeBaroSample {type:'baro';t:number;height:number;pressure:number}
export type NativeMessage=NativeImuSample|NativeRgbdFrame|NativeMagSample|NativeBaroSample|{type:'status';message:string};
export type WebMessage={type:'start-imu';hz:number}|{type:'stop-imu'}|{type:'start-aiding'}|{type:'stop-aiding'}|
  {type:'start-camera';fps:number;width:number;height:number;depth:boolean}|{type:'stop-camera'};

declare global {
  interface Window {
    webkit?:{messageHandlers?:{slamPhone?:{postMessage(message:WebMessage):void}}};
    slamPhoneNative?:{receive(json:string):void};
  }
}

type Listener<T>=(message:T)=>void;

class Bridge {
  private imu=new Set<Listener<NativeImuSample>>();
  private rgbd=new Set<Listener<NativeRgbdFrame>>();
  private status=new Set<Listener<string>>();
  private mag=new Set<Listener<NativeMagSample>>();
  private baro=new Set<Listener<NativeBaroSample>>();
  constructor(){
    if(typeof window!=='undefined')window.slamPhoneNative={receive:json=>this.receive(json)};
  }
  receive(json:string){
    const parsed=JSON.parse(json) as NativeMessage|NativeMessage[];
    for(const message of Array.isArray(parsed)?parsed:[parsed]){
      if(message.type==='imu')for(const listener of this.imu)listener(message);
      else if(message.type==='rgbd')for(const listener of this.rgbd)listener(message);
      else if(message.type==='mag')for(const listener of this.mag)listener(message);
      else if(message.type==='baro')for(const listener of this.baro)listener(message);
      else if(message.type==='status')for(const listener of this.status)listener(message.message);
    }
  }
  send(message:WebMessage){window.webkit?.messageHandlers?.slamPhone?.postMessage(message);}
  onImu(listener:Listener<NativeImuSample>){this.imu.add(listener);return ()=>{this.imu.delete(listener);};}
  onRgbd(listener:Listener<NativeRgbdFrame>){this.rgbd.add(listener);return ()=>{this.rgbd.delete(listener);};}
  onMag(listener:Listener<NativeMagSample>){this.mag.add(listener);return ()=>{this.mag.delete(listener);};}
  onBaro(listener:Listener<NativeBaroSample>){this.baro.add(listener);return ()=>{this.baro.delete(listener);};}
  onStatus(listener:Listener<string>){this.status.add(listener);return ()=>{this.status.delete(listener);};}
}

export const NATIVE_BRIDGE=new Bridge();

export function decodeBase64(base64:string){
  const binary=atob(base64),bytes=new Uint8Array(binary.length);
  for(let i=0;i<binary.length;i++)bytes[i]=binary.charCodeAt(i);
  return bytes;
}
