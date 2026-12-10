import {describe,expect,it} from 'vitest';
import {readFileSync} from 'node:fs';
import init,* as rumoca from '@cognipilot/rumoca';
import {PhoneEkf} from '../core/src/ekf';
import {compassHeadingDegrees,eulerDegrees,initialTilt,initialYaw,northInDevice,quaternionMatrix} from '../core/src/motion';

const wasm=()=>readFileSync(new URL('../core/generated/phone_ekf.wasm',import.meta.url));
const g=9.81,roll30=[0,g*Math.sin(Math.PI/6),g*Math.cos(Math.PI/6)];

/** Hold one sample for `seconds` at `hz`, like a phone at rest. */
function hold(ekf:PhoneEkf,accel:number[],gyro:number[],seconds:number,hz=60){
  for(let k=0;k<Math.round(seconds*hz);k++)ekf.step(accel,gyro,1/hz);
  return ekf.state;
}

describe('compiled PhoneMotionEKF',()=>{
  it('is one WebAssembly memory, so Safari can load it',()=>{
    const module=new WebAssembly.Module(wasm());
    const memories=WebAssembly.Module.exports(module).filter(e=>e.kind==='memory').length
      +WebAssembly.Module.imports(module).filter(e=>e.kind==='memory').length;
    expect(memories).toBe(1);
    expect(WebAssembly.Module.imports(module).map(i=>`${i.module}.${i.name}`).sort()).toEqual(['env.atan2','env.cos','env.exp','env.sin']);
  });

  it('starts level and pulls a 30° roll in through gravity',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    ekf.state.quaternion.forEach((value,i)=>expect(value).toBeCloseTo([1,0,0,0][i],12));
    const state=hold(ekf,roll30,[0,0,0],10);
    expect(eulerDegrees(state.quaternion).roll).toBeCloseTo(30,0);
    expect(state.attitudeStd[0]).toBeLessThan(.1);
    expect(state.stationarity).toBeGreaterThan(.9);
  });

  it('has no transient when seeded from the first sample',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    ekf.reset(initialTilt(roll30));
    const state=hold(ekf,roll30,[0,0,0],5);
    expect(eulerDegrees(state.quaternion).roll).toBeCloseTo(30,3);
    expect(Math.hypot(...state.position)).toBeLessThan(1e-3);
  });

  it('learns a tilt-axis gyro bias, which would roll an integrator 17° in 30 s',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    const state=hold(ekf,[0,0,g],[.01,0,0],30);
    expect(state.gyroBias[0]).toBeCloseTo(.01,3);
    expect(Math.abs(eulerDegrees(state.quaternion).roll)).toBeLessThan(.5);
    expect(Math.abs(state.position[1])).toBeLessThan(.5);
  });

  it('predicts at 200 Hz internally whatever the sensor rate',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    expect(ekf.step([0,0,g],[0,0,0],1/60)).toBe(4);   // 60 Hz phone: 4 substeps
    expect(ekf.step([0,0,g],[0,0,0],1/100)).toBe(2);  // 100 Hz CoreMotion
    expect(ekf.step([0,0,g],[0,0,0],1/400)).toBe(1);  // a 400 Hz flight IMU
    ekf.maxStep=.001;
    expect(ekf.step([0,0,g],[0,0,0],1/100)).toBe(10);
  });

  it('matches Rumoca\'s own simulation of the model',async()=>{
    await init({module_or_path:readFileSync(new URL('../node_modules/@cognipilot/rumoca/rumoca_bind_wasm_bg.wasm',import.meta.url))});
    const source=readFileSync(new URL('../models/PhoneMotionEKF.mo',import.meta.url),'utf8');
    const level='[["accel[1]",0],["accel[2]",0],["accel[3]",9.81],["gyro[1]",0],["gyro[2]",0],["gyro[3]",0],["mag[1]",0],["mag[2]",20],["mag[3]",-40],["magWeight",0],["baroHeight",0],["baroWeight",0]]';
    const reference=rumoca.WasmSimulationSession.withInteractiveOptions(source,'PhoneMotionEKF',.005,'rk-like',1e-10,1e-8,level);
    const ekf=await PhoneEkf.create(wasm());
    try{
      // A phone being waved: rotation about every axis and changing force.
      for(let k=1;k<=180;k++){
        const t=k/60,accel=[1.5*Math.sin(3*t),g*Math.sin(.4*Math.sin(t)),g*Math.cos(.4*Math.sin(t))+Math.cos(5*t)];
        const gyro=[.4*Math.cos(t),.3*Math.sin(2*t),-.2];
        const mag=[20*Math.sin(t),20*Math.cos(t),-40],baroHeight=.3*Math.sin(t);
        reference.set_inputs(JSON.stringify([...accel.map((v,i)=>[`accel[${i+1}]`,v]),...gyro.map((v,i)=>[`gyro[${i+1}]`,v]),
          ...mag.map((v,i)=>[`mag[${i+1}]`,v]),['magWeight',1],['baroHeight',baroHeight],['baroWeight',1]]));
        reference.advance_to(t);
        ekf.aid({mag,magWeight:1,baroHeight,baroWeight:1});
        ekf.step(accel,gyro,1/60);
      }
      const names=[...[1,2,3,4].map(i=>`quaternion[${i}]`),...[1,2,3].map(i=>`velocity[${i}]`),...[1,2,3].map(i=>`gyroBias[${i}]`),'position[3]'];
      const values:Record<string,number>=Object.fromEntries(names.map(name=>[name,reference.get(name) as number]));
      const state=ekf.state;
      state.quaternion.forEach((v,i)=>expect(v).toBeCloseTo(values[`quaternion[${i+1}]`],4));
      state.velocity.forEach((v,i)=>expect(v).toBeCloseTo(values[`velocity[${i+1}]`],3));
      state.gyroBias.forEach((v,i)=>expect(v).toBeCloseTo(values[`gyroBias[${i+1}]`],5));
      expect(state.position[2]).toBeCloseTo(values['position[3]'],3);
    }finally{reference.free();}
  },120_000);

  // Earth's field here: 20 µT north, 40 µT down. Flat phone, top toward yaw ψ.
  const fieldAt=(yawRad:number)=>{
    const m=quaternionMatrix([Math.cos(yawRad/2),0,0,Math.sin(yawRad/2)]);
    const world=[0,20,-40];
    return [0,1,2].map(j=>m[j]*world[0]+m[3+j]*world[1]+m[6+j]*world[2]);
  };

  it('holds heading with the compass despite a heading-axis gyro bias',async()=>{
    const free=await PhoneEkf.create(wasm()),aided=await PhoneEkf.create(wasm());
    aided.aid({mag:fieldAt(0),magWeight:1});
    const bias=[0,0,.01];
    const drifted=hold(free,[0,0,g],bias,30),held=hold(aided,[0,0,g],bias,30);
    expect(Math.abs(eulerDegrees(drifted.quaternion).yaw)).toBeGreaterThan(10);
    expect(Math.abs(eulerDegrees(held.quaternion).yaw)).toBeLessThan(1);
    expect(held.gyroBias[2]).toBeCloseTo(.01,2);
  });

  it('turns to the compass heading and ignores the field\'s dip',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    ekf.aid({mag:fieldAt(40*Math.PI/180),magWeight:1});
    const state=hold(ekf,[0,0,g],[0,0,0],20);
    expect(eulerDegrees(state.quaternion).yaw).toBeCloseTo(40,0);
    expect(Math.abs(eulerDegrees(state.quaternion).roll)).toBeLessThan(.1);
    expect(compassHeadingDegrees(state.quaternion)).toBeCloseTo(320,0);
    // Flat: heading uncertainty is about body z, tilt about x and y.
    expect(state.headingStd).toBeCloseTo(state.attitudeStd[2],6);
    expect(state.tiltStd).toBeCloseTo(Math.hypot(state.attitudeStd[0],state.attitudeStd[1]),2);
  });

  it('seeds heading from the first compass sample, tilted',async()=>{
    // A phone rolled 30° with its top toward yaw 70°.
    const yaw=70*Math.PI/180,tilt=initialTilt(roll30);
    const ekf=await PhoneEkf.create(wasm());
    ekf.reset({...tilt,initialYaw:yaw,initialHeadingStd:.1});
    const m=quaternionMatrix(ekf.state.quaternion),world=[0,20,-40];
    const mag=[0,1,2].map(j=>m[j]*world[0]+m[3+j]*world[1]+m[6+j]*world[2]);
    expect(initialYaw(roll30,mag)).toBeCloseTo(yaw,9);
    ekf.aid({mag,magWeight:1});
    const state=hold(ekf,roll30,[0,0,0],5);
    expect(eulerDegrees(state.quaternion).yaw).toBeCloseTo(70,2);
  });

  it('reads browser orientation as a north direction',()=>{
    // Flat (beta=gamma=0), alpha 90°: the top points west, so north is to the right (+x).
    northInDevice(90,0,0).forEach((v,i)=>expect(v).toBeCloseTo([1,0,0][i],12));
    northInDevice(0,0,0).forEach((v,i)=>expect(v).toBeCloseTo([0,1,0][i],12));
  });

  it('follows the barometer\'s height and stays put without it',async()=>{
    const free=await PhoneEkf.create(wasm()),aided=await PhoneEkf.create(wasm());
    aided.aid({baroHeight:1,baroWeight:1});
    expect(hold(free,[0,0,g],[0,0,0],10).position[2]).toBeCloseTo(0,3);
    const state=hold(aided,[0,0,g],[0,0,0],10);
    expect(state.position[2]).toBeCloseTo(1,1);
    expect(state.heightStd).toBeLessThan(free.state.heightStd/2);
  });

  it('limits vertical drift from an accelerometer bias while moving',async()=>{
    // Waving the phone (so zero-velocity does not hold) with a 0.05 m/s² bias.
    const run=async(baro:boolean)=>{
      const ekf=await PhoneEkf.create(wasm());
      if(baro)ekf.aid({baroHeight:0,baroWeight:1});
      for(let k=0;k<1800;k++){const t=k/60;ekf.step([0,0,g+.05],[.6*Math.sin(2*t),0,0],1/60);}
      return Math.abs(ekf.state.position[2]);
    };
    const free=await run(false),aided=await run(true);
    console.log(`height error after 30 s: ${free.toFixed(2)} m without, ${aided.toFixed(2)} m with the barometer`);
    expect(aided).toBeLessThan(.5);
    expect(aided).toBeLessThan(free/3);
  });

  it('costs microseconds per sample',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    const start=performance.now(),n=6000;
    for(let k=0;k<n;k++)ekf.step([.1,0,g],[.01,0,0],1/100);
    const ms=(performance.now()-start)/n;
    console.log(`compiled EKF: ${(ms*1000).toFixed(1)} µs per 100 Hz sample (2 RK4 substeps)`);
    expect(ms).toBeLessThan(1);
  });
});

describe('settling after a movement',()=>{
  /** Lift the phone from flat to upright in one second with the hand moving it
   * 25 cm, then hold still. Returns the tilt error in degrees at a time. */
  async function lift(){
    const ekf=await PhoneEkf.create(wasm()),dt=1/60,h=1e-3,errors:number[]=[];
    const s=(t:number)=>{const u=Math.min(1,Math.max(0,t-2));return u*u*u*(10-15*u+6*u*u);};
    const tip=(t:number)=>Math.PI/2*s(t);
    const at=(t:number)=>[.1*s(t),.25*s(t)-.35*Math.cos(tip(t)),.35*Math.sin(tip(t))];
    for(let k=0;k<60*8;k++){
      const t=k*dt,a=tip(t),[p0,p1,p2]=[at(t-h),at(t),at(t+h)];
      const [x,y,z]=[0,1,2].map(i=>(p2[i]-2*p1[i]+p0[i])/(h*h)+(i===2?g:0));
      const accel=[x,Math.cos(a)*y+Math.sin(a)*z,-Math.sin(a)*y+Math.cos(a)*z];
      ekf.step(accel,[(tip(t+h)-tip(t-h))/(2*h)+.004,0,0],dt);
      const m=quaternionMatrix(ekf.state.quaternion);
      errors.push(Math.acos(Math.min(1,m[7]*Math.sin(a)+m[8]*Math.cos(a)))*180/Math.PI);
    }
    return (t:number)=>errors[Math.round(t*60)-1];
  }
  it('is not pulled off by the hand, and is back on the horizon at once',async()=>{
    const error=await lift();
    expect(error(3)).toBeLessThan(.8);
    expect(error(3.25)).toBeLessThan(.3);
    expect(error(4)).toBeLessThan(.2);
  });
  it('survives the hardest knock a phone sensor can report (16 g)',async()=>{
    const ekf=await PhoneEkf.create(wasm());hold(ekf,[0,0,g],[0,0,0],2);
    ekf.step([157,-157,157],[20,-20,20],1/60);
    const state=hold(ekf,[0,0,g],[0,0,0],10),m=quaternionMatrix(state.quaternion);
    expect(Math.acos(Math.min(1,m[8]))*180/Math.PI).toBeLessThan(.5);
  });
});
