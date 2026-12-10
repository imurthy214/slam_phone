/** Inputs for the FMU cross-check: a phone waved about every axis, with
 * compass and barometer aiding, sampled at 100 Hz for 6 s. */
export function scenarioInputs(){
  const g=9.81,rows:{t:number;accel:number[];gyro:number[];mag:number[];magWeight:number;baroHeight:number;baroWeight:number}[]=[];
  for(let k=0;k<600;k++){
    const t=k/100;
    rows.push({t,accel:[1.5*Math.sin(3*t),g*Math.sin(.4*Math.sin(t)),g*Math.cos(.4*Math.sin(t))+Math.cos(5*t)],
      gyro:[.4*Math.cos(t),.3*Math.sin(2*t),-.2],mag:[20*Math.sin(t),20*Math.cos(t),-40],magWeight:1,
      baroHeight:.3*Math.sin(t),baroWeight:1});
  }
  return rows;
}
