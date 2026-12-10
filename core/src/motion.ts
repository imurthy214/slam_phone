/** One phone IMU sample in the device frame: x right, y toward the top of the
 * screen, z out of the screen. Specific force in m/s², rate in rad/s. */
export interface MotionSample {accel:[number,number,number];gyro:[number,number,number]}
interface MotionEventLike {
  accelerationIncludingGravity:{x:number|null;y:number|null;z:number|null}|null;
  rotationRate:{alpha:number|null;beta:number|null;gamma:number|null}|null;
}
const DEG=Math.PI/180;

/** DeviceMotion reports rotationRate in deg/s as alpha about z, beta about x
 * and gamma about y; reorder to the x, y, z body axes. */
export function motionSample(event:MotionEventLike,accelSign=1):MotionSample|undefined{
  const a=event.accelerationIncludingGravity,r=event.rotationRate;
  if(!a||!r)return undefined;
  const values=[a.x,a.y,a.z,r.beta,r.gamma,r.alpha];
  if(!values.every(value=>typeof value==='number'&&Number.isFinite(value)))return undefined;
  const [ax,ay,az,rx,ry,rz]=values as number[];
  return {accel:[accelSign*ax,accelSign*ay,accelSign*az],gyro:[rx*DEG,ry*DEG,rz*DEG]};
}

/** Upward gravity reaction in the device frame from DeviceOrientation beta and
 * gamma (degrees, intrinsic Z-X'-Y''), per unit g. Flat and face up is {0,0,1}. */
export function expectedGravity(beta:number,gamma:number):[number,number,number]{
  const b=beta*DEG,c=gamma*DEG;
  return [-Math.cos(b)*Math.sin(c),Math.sin(b),Math.cos(b)*Math.cos(c)];
}

/** The specification reports +g on z for a phone lying face up, but some
 * browsers have shipped the opposite sign. Orientation angles settle it. */
export class AccelSignDetector {
  private agreement=0;private samples=0;
  constructor(private readonly needed=20){}
  add(accelIncludingGravity:[number,number,number],beta:number,gamma:number){
    if(this.done)return;
    const norm=Math.hypot(...accelIncludingGravity);
    if(!(norm>4&&norm<16))return;
    const expected=expectedGravity(beta,gamma);
    this.agreement+=accelIncludingGravity.reduce((sum,value,i)=>sum+value*expected[i],0)/norm;
    this.samples++;
  }
  get done(){return this.samples>=this.needed;}
  /** 1 follows the specification; -1 inverts every axis. */
  get sign(){return this.agreement<0?-1:1;}
}

/** Roll and pitch that make the filter's initial gravity match this sample. */
export function initialTilt(accel:readonly number[]){
  const [x,y,z]=accel;
  return {initialRoll:Math.atan2(y,z),initialPitch:Math.atan2(-x,Math.hypot(y,z))};
}

/** ZYX roll, pitch and yaw in degrees from a body-to-world {w,x,y,z} quaternion. */
export function eulerDegrees(q:readonly number[]){
  const [w,x,y,z]=q;
  return {
    roll:Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))/DEG,
    pitch:Math.asin(Math.max(-1,Math.min(1,2*(w*y-z*x))))/DEG,
    yaw:Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))/DEG,
  };
}

/** Turns sensor timestamps into hold intervals. A gap longer than maxDt (a
 * backgrounded tab, a stalled sensor) reports 'restart' instead of
 * integrating one long interval. */
export class SampleClock {
  private last:number|undefined;
  constructor(private readonly maxDt=.2){}
  /** Seconds since the previous sample; 'first' for the first sample. */
  next(timestampMs:number):number|'first'|'restart'|'skip'{
    if(!Number.isFinite(timestampMs))return 'skip';
    if(this.last===undefined){this.last=timestampMs;return 'first';}
    const dt=(timestampMs-this.last)/1000;
    if(dt<=1e-4)return 'skip';
    this.last=timestampMs;
    if(dt>this.maxDt){this.last=undefined;return 'restart';}
    return dt;
  }
  reset(){this.last=undefined;}
}

/** Measured sample rate over a sliding window of timestamps. */
export class RateMeter {
  private times:number[]=[];
  constructor(private readonly windowMs=2000){}
  add(timestampMs:number){
    this.times.push(timestampMs);
    while(this.times.length>2&&timestampMs-this.times[0]>this.windowMs)this.times.shift();
  }
  get hz(){
    const n=this.times.length;
    return n<2?0:(n-1)*1000/(this.times[n-1]-this.times[0]);
  }
}

/** Body-to-world rotation matrix (row-major) of a {w,x,y,z} quaternion. */
export function quaternionMatrix(q:readonly number[]){
  const [w,x,y,z]=q;
  return [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),
    2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),
    2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
}
const mul=(m:readonly number[],v:readonly number[])=>[0,1,2].map(i=>m[3*i]*v[0]+m[3*i+1]*v[1]+m[3*i+2]*v[2]);

/** The EKF's initialYaw (rad, counter-clockwise about world up) that makes
 * this magnetometer reading point north (world +y) at the accelerometer's
 * tilt: the EKF's world frame is then east-north-up. */
export function initialYaw(accel:readonly number[],mag:readonly number[]){
  const {initialRoll:r,initialPitch:p}=initialTilt(accel);
  const tilt=quaternionMatrix([Math.cos(p/2)*Math.cos(r/2),Math.cos(p/2)*Math.sin(r/2),Math.sin(p/2)*Math.cos(r/2),-Math.sin(p/2)*Math.sin(r/2)]);
  const [east,north]=mul(tilt,mag);
  return Math.atan2(east,north);
}

/** Compass heading in degrees clockwise from magnetic north, of the
 * direction the top of the phone points when it lies flat (the world yaw of
 * the device's y axis). */
export function compassHeadingDegrees(q:readonly number[]){
  const m=quaternionMatrix(q);
  // Device y axis in world ENU: column 2.
  const heading=Math.atan2(m[1],m[4])*180/Math.PI;
  return (heading+360)%360;
}

/** A unit "magnetic north" vector in device coordinates from absolute
 * DeviceOrientation angles (degrees; alpha counter-clockwise from north,
 * Z-X'-Y''): what a magnetometer would read, without the dip. Browsers give
 * orientation, not the raw field, so this lets the same EKF input take it. */
export function northInDevice(alpha:number,beta:number,gamma:number):[number,number,number]{
  const [a,b,g]=[alpha,beta,gamma].map(d=>d*DEG);
  const ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),cg=Math.cos(g),sg=Math.sin(g);
  // R = Rz(a)*Rx(b)*Ry(g), device to world (x east, y north, z up).
  const R=[ca*cg-sa*sb*sg,-sa*cb,ca*sg+sa*sb*cg,
    sa*cg+ca*sb*sg,ca*cb,sa*sg-ca*sb*cg,
    -cb*sg,sb,cb*cg];
  // North (0,1,0) in device coordinates: R^T * north, the second row of R.
  return [R[3],R[4],R[5]];
}

/** Heading, degrees clockwise from magnetic north, of the way the phone
 * "faces": the rear camera when held upright, the top edge when lying flat
 * (as a compass app does). */
export function facingHeadingDegrees(q:readonly number[]){
  const m=quaternionMatrix(q);
  // Rear camera axis (device -z) in world ENU, or the top edge (device +y).
  const [east,north]=Math.abs(m[8])<.7?[-m[2],-m[5]]:[m[1],m[4]];
  return (Math.atan2(east,north)*180/Math.PI+360)%360;
}

/** Where the true horizon falls in an upright camera image: the rotation
 * of the horizon line (rad, clockwise on screen) and the camera's elevation
 * above the horizon (rad). The line sits f·tan(elevation) below the centre,
 * measured along the rotated screen's down direction. */
export function cameraHorizon(q:readonly number[]){
  const m=quaternionMatrix(q);
  // World up in device coordinates: row 3 of the body-to-world matrix.
  return {rotation:Math.atan2(m[6],m[7]),elevation:Math.asin(Math.max(-1,Math.min(1,-m[8])))};
}

/** The horizon for an attitude indicator on the phone's screen, as a rotation
 * (rad, clockwise on screen) and an elevation (rad, line below the centre).
 * Flat, the phone's top edge is the nose, so the line is centred when it lies
 * level; upright, the rear camera is, exactly as in cameraHorizon. Pass the
 * previous `upright` so the choice does not flicker halfway between. Both
 * give the same rotation at the changeover; only the elevation steps. */
export function phoneHorizon(q:readonly number[],wasUpright=false){
  const m=quaternionMatrix(q),[right,top,face]=[m[6],m[7],m[8]];// world up in device axes
  const upright=Math.abs(top)>Math.abs(face)+(wasUpright?-.12:.12);
  return upright?{upright,...cameraHorizon(q)}:
    {upright,rotation:Math.atan2(right,face),elevation:Math.asin(Math.max(-1,Math.min(1,top)))};
}
