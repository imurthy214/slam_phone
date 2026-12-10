import {describe,expect,it} from 'vitest';
import {readFileSync} from 'node:fs';
import init,* as rumoca from '@cognipilot/rumoca';
import {PhoneEkf} from '../core/src/ekf';
import {eulerDegrees,initialTilt} from '../core/src/motion';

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
    expect(WebAssembly.Module.imports(module).map(i=>`${i.module}.${i.name}`).sort()).toEqual(['env.cos','env.exp','env.sin']);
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
    const level='[["accel[1]",0],["accel[2]",0],["accel[3]",9.81],["gyro[1]",0],["gyro[2]",0],["gyro[3]",0]]';
    const reference=rumoca.WasmSimulationSession.withInteractiveOptions(source,'PhoneMotionEKF',.005,'rk-like',1e-10,1e-8,level);
    const ekf=await PhoneEkf.create(wasm());
    try{
      // A phone being waved: rotation about every axis and changing force.
      for(let k=1;k<=180;k++){
        const t=k/60,accel=[1.5*Math.sin(3*t),g*Math.sin(.4*Math.sin(t)),g*Math.cos(.4*Math.sin(t))+Math.cos(5*t)];
        const gyro=[.4*Math.cos(t),.3*Math.sin(2*t),-.2];
        reference.set_inputs(JSON.stringify([...accel.map((v,i)=>[`accel[${i+1}]`,v]),...gyro.map((v,i)=>[`gyro[${i+1}]`,v])]));
        reference.advance_to(t);
        ekf.step(accel,gyro,1/60);
      }
      const names=[...[1,2,3,4].map(i=>`quaternion[${i}]`),...[1,2,3].map(i=>`velocity[${i}]`),...[1,2,3].map(i=>`gyroBias[${i}]`)];
      const values:Record<string,number>=Object.fromEntries(names.map(name=>[name,reference.get(name) as number]));
      const state=ekf.state;
      state.quaternion.forEach((v,i)=>expect(v).toBeCloseTo(values[`quaternion[${i+1}]`],4));
      state.velocity.forEach((v,i)=>expect(v).toBeCloseTo(values[`velocity[${i+1}]`],3));
      state.gyroBias.forEach((v,i)=>expect(v).toBeCloseTo(values[`gyroBias[${i+1}]`],5));
    }finally{reference.free();}
  },120_000);

  it('costs microseconds per sample',async()=>{
    const ekf=await PhoneEkf.create(wasm());
    const start=performance.now(),n=6000;
    for(let k=0;k<n;k++)ekf.step([.1,0,g],[.01,0,0],1/100);
    const ms=(performance.now()-start)/n;
    console.log(`compiled EKF: ${(ms*1000).toFixed(1)} µs per 100 Hz sample (2 RK4 substeps)`);
    expect(ms).toBeLessThan(1);
  });
});
