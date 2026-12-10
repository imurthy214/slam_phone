/** Compiled PhoneMotionEKF: Rumoca's C export of models/PhoneMotionEKF.mo,
 * stepped with fixed-step RK4 by core/native/ekf_host.c and built to
 * WebAssembly with a single linear memory, so it loads in Safari as well as
 * Chrome. Each IMU sample is held over its interval and integrated in
 * substeps no longer than `maxStep` (default 5 ms, a 200 Hz prediction rate,
 * like a flight controller's EKF), whatever rate the sensor delivers. */
export interface EkfState {
  position:[number,number,number];velocity:[number,number,number];
  /** Unit quaternion {w,x,y,z}, body to world ENU. */
  quaternion:[number,number,number,number];
  gyroBias:[number,number,number];attitudeStd:[number,number,number];
  stationarity:number;gravityWeight:number;filteredAccel:[number,number,number];
  time:number;
}
export type EkfParameters=Partial<Record<
  'gravity'|'accelTimeConstant'|'gyroNoise'|'gyroBiasWalk'|'accelNoise'|'gravityNoise'|'accelGate'|
  'zeroVelocityNoise'|'stationaryAccel'|'stationaryRate'|'initialRoll'|'initialPitch'|
  'initialVelocityStd'|'initialAttitudeStd'|'initialBiasStd',number>>;

interface Exports {
  memory:WebAssembly.Memory;
  ekf_defaults():number;ekf_reset():number;ekf_set_max_step(seconds:number):void;
  ekf_step(ax:number,ay:number,az:number,gx:number,gy:number,gz:number,dt:number):number;
  ekf_outputs():number;ekf_output_count():number;ekf_params():number;ekf_param_count():number;
  ekf_time():number;ekf_name_buffer():number;ekf_param_slot():number;
}

const IMPORTS={env:{sin:Math.sin,cos:Math.cos,exp:Math.exp}};

export class PhoneEkf {
  private outputs:Float64Array;private params:Float64Array;
  private constructor(private readonly x:Exports){
    x.ekf_defaults();
    this.outputs=new Float64Array(x.memory.buffer,x.ekf_outputs(),x.ekf_output_count());
    this.params=new Float64Array(x.memory.buffer,x.ekf_params(),x.ekf_param_count());
    if(x.ekf_reset()!==0)throw new Error('PhoneMotionEKF failed to initialize');
  }

  /** Instantiate from the module bytes or an already compiled module. */
  static async create(source:BufferSource|WebAssembly.Module){
    const module=source instanceof WebAssembly.Module?source:await WebAssembly.compile(source);
    const instance=await WebAssembly.instantiate(module,IMPORTS);
    return new PhoneEkf(instance.exports as unknown as Exports);
  }

  /** Fetch and instantiate the bundled module. */
  static async load(url:string|URL){
    const response=await fetch(url);
    if(!response.ok)throw new Error(`PhoneMotionEKF module unavailable (HTTP ${response.status})`);
    return this.create(await response.arrayBuffer());
  }

  private slot(name:string){
    const bytes=new TextEncoder().encode(name);
    if(bytes.length>=64)throw new Error(`Parameter name too long: ${name}`);
    const buffer=new Uint8Array(this.x.memory.buffer,this.x.ekf_name_buffer(),64);
    buffer.fill(0);buffer.set(bytes);
    const slot=this.x.ekf_param_slot();
    if(slot<0)throw new Error(`Unknown PhoneMotionEKF parameter: ${name}`);
    return slot;
  }

  /** Restore defaults, apply `parameters`, and restart from their start values. */
  reset(parameters:EkfParameters={}){
    this.x.ekf_defaults();
    for(const [name,value] of Object.entries(parameters)){
      if(value===undefined)continue;
      if(!Number.isFinite(value))throw new Error(`Parameter ${name} must be finite`);
      this.params[this.slot(name)]=value;
    }
    if(this.x.ekf_reset()!==0)throw new Error('PhoneMotionEKF failed to initialize');
  }

  /** Longest internal RK4 substep, seconds (1e-5 to 0.05). */
  set maxStep(seconds:number){this.x.ekf_set_max_step(seconds);}

  /** Hold one sample (m/s², rad/s, body frame) for dt seconds. Returns the
   * number of substeps taken. */
  step(accel:readonly number[],gyro:readonly number[],dt:number){
    const n=this.x.ekf_step(accel[0],accel[1],accel[2],gyro[0],gyro[1],gyro[2],dt);
    if(n<0)throw new Error(`PhoneMotionEKF step failed (${n})`);
    return n;
  }

  get state():EkfState{
    const o=this.outputs,v=(i:number,n:number)=>Array.from(o.subarray(i,i+n));
    return {position:v(0,3) as EkfState['position'],velocity:v(3,3) as EkfState['velocity'],
      quaternion:v(6,4) as EkfState['quaternion'],gyroBias:v(10,3) as EkfState['gyroBias'],
      attitudeStd:v(13,3) as EkfState['attitudeStd'],stationarity:o[16],gravityWeight:o[17],
      filteredAccel:v(18,3) as EkfState['filteredAccel'],time:this.x.ekf_time()};
  }
}
