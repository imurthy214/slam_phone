import {expect,it} from 'vitest';
import {IPHONE_LIDAR_DEPTH,IPHONE_WIDE_ARKIT,IPHONE_LIDAR_MODEL,browserCameraIntrinsics,cropIntrinsics,fieldOfViewDegrees,scaleIntrinsics} from '../core/src/camera-profiles';
import {ARKIT_OPTICAL_TO_DEVICE,ImuCameraSync,REAR_CAMERA_OPTICAL_TO_DEVICE,SLAM_WEB_IMAGE,backproject,lidarAsDisparityNoise,resampleDepth,toSlamWebCamera} from '../core/src/rgbd';
import {RateMeter,SampleClock} from '../core/src/motion';

it('describes the iPhone wide camera and its registered LiDAR depth',()=>{
  const fov=fieldOfViewDegrees(IPHONE_WIDE_ARKIT);
  expect(fov.horizontal).toBeCloseTo(62.2,1);expect(fov.vertical).toBeCloseTo(48.7,1);
  // Same lens at 256×192: same field of view.
  expect(fieldOfViewDegrees(IPHONE_LIDAR_DEPTH).horizontal).toBeCloseTo(fov.horizontal,6);
  expect(IPHONE_LIDAR_DEPTH.fx).toBeCloseTo(212,0);
  const k=scaleIntrinsics(IPHONE_WIDE_ARKIT,640,480);
  expect([k.fx,k.cx,k.cy]).toEqual([530,319.5,239.5]);
});

it('crops 16:9 browser video from the 4:3 sensor without changing pixel scale',()=>{
  const k=cropIntrinsics(IPHONE_WIDE_ARKIT,1920,1080);
  expect(k.fx).toBe(1590);expect(k.cy).toBeCloseTo(539.5,9);
  expect(fieldOfViewDegrees(k).horizontal).toBeCloseTo(62.2,1);
  expect(browserCameraIntrinsics(640,480).fx).toBeCloseTo(530,9);
});

it('cuts IMU samples at camera times into contiguous held intervals',()=>{
  const sync=new ImuCameraSync(),gyro=(v:number)=>({accel:[0,0,9.81] as [number,number,number],gyro:[v,0,0] as [number,number,number]});
  for(let k=0;k<=40;k++)sync.addImu(gyro(k),k/100);          // 100 Hz IMU
  expect(sync.addFrame(.05)).toEqual([]);                      // origin
  expect(sync.addFrame(.5)).toBeUndefined();                   // IMU not there yet
  const intervals=sync.addFrame(.083)!;                        // 30 Hz camera, off-grid
  expect(intervals.map(i=>i.imu.gyro[0])).toEqual([5,6,7,8]);
  expect(intervals.reduce((s,i)=>s+i.dt,0)).toBeCloseTo(.033,12);
  expect(intervals[0].time).toBeCloseTo(.06,12);expect(intervals.at(-1)!.time).toBeCloseTo(.083,12);
  for(let i=1;i<intervals.length;i++)expect(intervals[i].time-intervals[i].dt).toBeCloseTo(intervals[i-1].time,12);
});

it('backprojects LiDAR depth and drops out-of-range returns',()=>{
  const k={width:3,height:1,fx:1,fy:1,cx:1,cy:0};
  expect(Array.from(backproject(new Float32Array([2,1,9]),k))).toEqual([-2,0,2, 0,0,1]);
  expect(Array.from(resampleDepth(new Float32Array([1,2,3,4]),{width:2,height:2},{width:4,height:2}))).toEqual([1,1,2,2,3,3,4,4]);
});

it('builds slam_web native SLAM camera inputs from an iPhone RGB-D frame',()=>{
  const {width,height}=SLAM_WEB_IMAGE,depth=new Float32Array(256*192).fill(1.5);depth[0]=0;depth[1]=7;
  const frame={time:1,rgb:new Uint8Array(width*height*3),width,height,
    intrinsics:scaleIntrinsics(IPHONE_WIDE_ARKIT,width,height),depth,depthIntrinsics:IPHONE_LIDAR_DEPTH};
  const camera=toSlamWebCamera(frame);
  expect(camera.depth.length).toBe(width*height);
  expect(camera.depth[0]).toBe(0);expect(camera.depth[3]).toBe(0);expect(camera.depth[width*height-1]).toBe(1500);
  camera.depthCalibration.forEach((v,i)=>expect(v).toBeCloseTo(camera.rgbCalibration[i],9));
  expect(camera.opticalToBody).toEqual([...REAR_CAMERA_OPTICAL_TO_DEVICE]);
  // The stereo-equivalent noise equals the LiDAR model at 2 m.
  const n=lidarAsDisparityNoise(530);
  expect(4*n.disparityNoise/(530*n.baseline)).toBeCloseTo(IPHONE_LIDAR_MODEL.std(2),12);
  expect(()=>toSlamWebCamera({...frame,width:320})).toThrow(/640×480/);
  // Both extrinsics are proper rotations (orthonormal, determinant +1).
  for(const r of [REAR_CAMERA_OPTICAL_TO_DEVICE,ARKIT_OPTICAL_TO_DEVICE]){
    const det=r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6]);
    expect(det).toBe(1);
  }
  expect(toSlamWebCamera(frame,ARKIT_OPTICAL_TO_DEVICE).opticalToBody).toEqual([...ARKIT_OPTICAL_TO_DEVICE]);
});

it('turns sensor timestamps into intervals and measures the delivered rate',()=>{
  const clock=new SampleClock(.2),meter=new RateMeter();
  expect(clock.next(0)).toBe('first');expect(clock.next(10)).toBeCloseTo(.01,12);
  expect(clock.next(10)).toBe('skip');expect(clock.next(500)).toBe('restart');expect(clock.next(510)).toBe('first');
  for(let k=0;k<=200;k++)meter.add(k*5);
  expect(meter.hz).toBeCloseTo(200,6);
});
