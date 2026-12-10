import type {MotionSample} from './motion';
import {IPHONE_LIDAR_MODEL,scaleIntrinsics,type DepthSensorModel,type PinholeCamera} from './camera-profiles';

/** One camera frame, with optional registered depth, on the IMU's clock. */
export interface RgbdFrame {
  /** Seconds on the same clock as the IMU samples. */
  time:number;
  /** RGB8, row-major, top row first. */
  rgb:Uint8Array;width:number;height:number;intrinsics:PinholeCamera;
  /** Metres, row-major, top row first; 0 or NaN = no return. */
  depth?:Float32Array;depthIntrinsics?:PinholeCamera;
}

export interface ImuInterval {time:number;dt:number;imu:{accel:number[];gyro:number[]}}

/** Buffers IMU samples and cuts them at camera timestamps into contiguous
 * held intervals: the visual-inertial input a SLAM step needs (the IMU
 * motion between the previous frame and this one). A sample holds from its
 * own time until the next sample's. */
export class ImuCameraSync {
  private samples:{t:number;s:MotionSample}[]=[];
  private lastFrame:number|undefined;
  constructor(private readonly maxBuffer=4000){}
  addImu(sample:MotionSample,timeSeconds:number){
    const last=this.samples.at(-1);
    if(last&&timeSeconds<=last.t)return;
    this.samples.push({t:timeSeconds,s:sample});
    if(this.samples.length>this.maxBuffer)this.samples.splice(0,this.samples.length-this.maxBuffer);
  }
  /** IMU intervals covering (previous frame, frameTime], or undefined while the
   * IMU has not yet reached frameTime. The first frame only sets the origin. */
  addFrame(frameTime:number):ImuInterval[]|undefined{
    if(this.lastFrame===undefined){this.lastFrame=frameTime;this.drop(frameTime);return [];}
    if(frameTime<=this.lastFrame)return undefined;
    const last=this.samples.at(-1);
    if(!last||last.t<frameTime)return undefined;
    const start=this.lastFrame,intervals:ImuInterval[]=[];
    // The sample in force at `start` is the latest one at or before it.
    let i=0;while(i+1<this.samples.length&&this.samples[i+1].t<=start)i++;
    let t=start;
    for(;i<this.samples.length&&t<frameTime;i++){
      const end=Math.min(i+1<this.samples.length?this.samples[i+1].t:frameTime,frameTime);
      if(end>t){
        const s=this.samples[i].s;
        intervals.push({time:end,dt:end-t,imu:{accel:[...s.accel],gyro:[...s.gyro]}});
        t=end;
      }
    }
    this.lastFrame=frameTime;this.drop(frameTime);
    return intervals;
  }
  private drop(before:number){
    let i=0;while(i+1<this.samples.length&&this.samples[i+1].t<=before)i++;
    if(i)this.samples.splice(0,i);
  }
  reset(){this.samples=[];this.lastFrame=undefined;}
}

/** Camera-frame points (x right, y down, z forward), metres, from a depth map. */
export function backproject(depth:Float32Array,k:PinholeCamera,stride=1,model:DepthSensorModel=IPHONE_LIDAR_MODEL){
  const points:number[]=[];
  for(let v=0;v<k.height;v+=stride)for(let u=0;u<k.width;u+=stride){
    const z=depth[v*k.width+u];
    if(!(z>=model.near&&z<=model.far))continue;
    points.push((u-k.cx)*z/k.fx,(v-k.cy)*z/k.fy,z);
  }
  return new Float32Array(points);
}

/** Nearest-neighbour resample of a registered depth map to another size. */
export function resampleDepth(depth:Float32Array,from:{width:number;height:number},to:{width:number;height:number}){
  const out=new Float32Array(to.width*to.height);
  for(let v=0;v<to.height;v++){
    const sv=Math.min(from.height-1,Math.floor((v+.5)*from.height/to.height));
    for(let u=0;u<to.width;u++){
      const su=Math.min(from.width-1,Math.floor((u+.5)*from.width/to.width));
      out[v*to.width+u]=depth[sv*from.width+su];
    }
  }
  return out;
}

/** The slam_web native RGB-D SLAM program has fixed image sizes; 640×480 is
 * the one with the iPhone's 4:3 aspect. */
export const SLAM_WEB_IMAGE={width:640,height:480} as const;

/** slam_web models depth noise as stereo disparity noise,
 * σz = z²·σd/(fx·baseline). Choose σd so that this matches the LiDAR model at
 * `fitRange` (σz grows faster than LiDAR noise beyond it, slower before). */
export function lidarAsDisparityNoise(fx:number,baseline=.05,fitRange=2,model:DepthSensorModel=IPHONE_LIDAR_MODEL){
  return {baseline,disparityNoise:model.std(fitRange)*fx*baseline/(fitRange*fitRange),noiseReferenceFx:fx};
}

/** Phone device frame (x right, y up the screen, z out of the screen) from
 * the rear camera's optical frame (x right, y down, z forward through the
 * back of the phone). Row-major, body = R·optical. */
export const REAR_CAMERA_OPTICAL_TO_DEVICE=Object.freeze([1,0,0, 0,-1,0, 0,0,-1]);

/** The same for ARKit's capturedImage and depth map, which stay in the
 * sensor's native landscape-right orientation (top of the phone on the
 * left): image right is the device's -y and image down is its -x. To confirm
 * on a device: rotate about the phone's y axis and check the image flow. */
export const ARKIT_OPTICAL_TO_DEVICE=Object.freeze([0,-1,0, -1,0,0, 0,0,-1]);

/** The camera inputs slam_web's native Modelica SLAM step takes, built from an
 * iPhone frame: RGB8 and Z16 (millimetres) at 640×480, separate RGB and
 * depth intrinsics (identical here, because ARKit registers them), stereo-
 * equivalent noise and the rear camera's extrinsics in the device frame. */
export function toSlamWebCamera(frame:RgbdFrame,opticalToDevice:readonly number[]=REAR_CAMERA_OPTICAL_TO_DEVICE){
  const {width,height}=SLAM_WEB_IMAGE;
  if(frame.width!==width||frame.height!==height)throw new Error(`slam_web SLAM needs ${width}×${height} RGB; resize the image first`);
  if(!frame.depth||!frame.depthIntrinsics)throw new Error('slam_web RGB-D SLAM needs a depth map');
  const k=frame.intrinsics;
  const metres=resampleDepth(frame.depth,frame.depthIntrinsics,SLAM_WEB_IMAGE);
  const z16=new Uint16Array(metres.length);
  for(let i=0;i<metres.length;i++){
    const z=metres[i];
    z16[i]=z>=IPHONE_LIDAR_MODEL.near&&z<=IPHONE_LIDAR_MODEL.far?Math.round(z*1000):0;
  }
  const depthK=scaleIntrinsics(frame.depthIntrinsics,width,height);
  return {
    frameTime:frame.time,rgb:frame.rgb,depth:z16,depthUnits:.001,
    rgbCalibration:[k.fx,k.fy,k.cx,k.cy],depthCalibration:[depthK.fx,depthK.fy,depthK.cx,depthK.cy],
    opticalToBody:[...opticalToDevice],cameraOriginBody:[0,0,0],
    ...lidarAsDisparityNoise(depthK.fx),
  };
}
