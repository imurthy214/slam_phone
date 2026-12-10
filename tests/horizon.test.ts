import {describe,expect,it} from 'vitest';
import {cameraHorizon,phoneHorizon} from '../core/src/motion';

const DEG=180/Math.PI;
type Q=[number,number,number,number];
const about=(axis:0|1|2,degrees:number):Q=>{const h=degrees/DEG/2,q:Q=[Math.cos(h),0,0,0];q[axis+1]=Math.sin(h);return q;};
const mul=([a,b,c,d]:Q,[w,x,y,z]:Q):Q=>[a*w-b*x-c*y-d*z,a*x+b*w+c*z-d*y,a*y-b*z+c*w+d*x,a*z+b*y-c*x+d*w];
const X=0,Y=1,Z=2;
const degrees=(q:Q,was=false)=>{const h=phoneHorizon(q,was);return {upright:h.upright,rotation:h.rotation*DEG,elevation:h.elevation*DEG};};

describe('phone horizon',()=>{
  it('is level and centred both lying flat and held upright',()=>{
    for(const yaw of [0,70,-140])for(const tip of [0,90]){
      const h=degrees(mul(about(Z,yaw),about(X,tip)));
      expect(h.upright).toBe(tip===90);
      expect(h.rotation).toBeCloseTo(0,6);expect(h.elevation).toBeCloseTo(0,6);
    }
  });
  it('never turns sideways while the phone is raised from flat to past upright',()=>{
    let was=false,changes=0;
    for(let tip=-30;tip<=130;tip++){
      const h=degrees(about(X,tip),was);
      if(h.upright!==was){changes++;was=h.upright;}
      expect(h.rotation).toBeCloseTo(0,6);
      expect(h.elevation).toBeCloseTo(h.upright?tip-90:tip,6);
    }
    expect(changes).toBe(1);
  });
  it('tilts the line the same way for a side lean, flat or upright',()=>{
    // Right edge down: the line's right end rises (counter-clockwise).
    expect(degrees(about(Y,25)).rotation).toBeCloseTo(-25,6);
    expect(degrees(mul(about(X,90),about(Z,-25))).rotation).toBeCloseTo(-25,6);
  });
  it('matches the camera view when upright',()=>{
    const q=mul(mul(about(Z,40),about(X,80)),about(Z,15)),h=phoneHorizon(q),c=cameraHorizon(q);
    expect(h).toEqual({upright:true,...c});
  });
  it('keeps its reference near the changeover, with no jump in rotation',()=>{
    const q=mul(about(X,45),about(Y,10));
    expect(phoneHorizon(q,false).upright).toBe(false);expect(phoneHorizon(q,true).upright).toBe(true);
    expect(Math.abs(phoneHorizon(q,true).rotation-phoneHorizon(q,false).rotation)*DEG).toBeLessThan(1);
  });
});
