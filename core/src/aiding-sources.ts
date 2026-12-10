import {NATIVE_BRIDGE} from './native-bridge';
import {northInDevice} from './motion';

/** Compass: a field direction in device coordinates, and how much to trust
 * it (0 to 1). Barometer: height relative to the start, m. */
export interface CompassReading {mag:[number,number,number];weight:number;source:string;accuracyDegrees?:number}
export interface BaroReading {height:number;pressureKPa?:number;source:string}

/** Compass and barometer, from the iOS app when it hosts this page, else
 * from the browser's absolute orientation (compass only: browsers expose no
 * barometer). Call start() from a tap on iOS (orientation permission). */
export class AidingSources {
  private stops:(()=>void)[]=[];
  constructor(private readonly onCompass:(reading:CompassReading)=>void,
    private readonly onBaro:(reading:BaroReading)=>void){}

  /** iOS asks once for motion and orientation; call from the tap, before any await. */
  static requestPermission():Promise<void>{
    const request=(globalThis.DeviceOrientationEvent as unknown as {requestPermission?:()=>Promise<string>}|undefined)?.requestPermission;
    if(AidingSources.native()||!request)return Promise.resolve();
    return request().then(state=>{if(state!=='granted')throw new Error('Compass access was not allowed');});
  }

  static native(){return typeof window!=='undefined'&&!!window.webkit?.messageHandlers?.slamPhone;}

  start(){
    this.stop();
    if(AidingSources.native()){
      this.stops.push(NATIVE_BRIDGE.onMag(m=>{
        // Uncalibrated (-1) is unusable; low (0) is down-weighted.
        const weight=m.accuracy<0?0:m.accuracy===0?.3:1;
        this.onCompass({mag:m.field,weight,source:'iPhone magnetometer'});
      }));
      this.stops.push(NATIVE_BRIDGE.onBaro(b=>this.onBaro({height:b.height,pressureKPa:b.pressure,source:'iPhone barometer'})));
      NATIVE_BRIDGE.send({type:'start-aiding'});
      this.stops.push(()=>NATIVE_BRIDGE.send({type:'stop-aiding'}));
      return;
    }
    // Safari: webkitCompassHeading (degrees clockwise from magnetic north).
    // Chrome: deviceorientationabsolute, whose alpha is already absolute.
    const listen=(type:string,handler:(event:DeviceOrientationEvent)=>void)=>{
      const listener=(event:Event)=>handler(event as DeviceOrientationEvent);
      window.addEventListener(type,listener);
      this.stops.push(()=>window.removeEventListener(type,listener));
    };
    listen('deviceorientation',event=>{
      const e=event as DeviceOrientationEvent&{webkitCompassHeading?:number;webkitCompassAccuracy?:number};
      if(e.webkitCompassHeading===undefined||e.webkitCompassHeading===null||e.beta===null||e.gamma===null)return;
      const accuracy=e.webkitCompassAccuracy??-1;
      const weight=accuracy<0?0:Math.min(1,15/Math.max(accuracy,15));
      this.onCompass({mag:northInDevice(-e.webkitCompassHeading,e.beta,e.gamma),weight,source:'Safari compass',accuracyDegrees:accuracy});
    });
    listen('deviceorientationabsolute',event=>{
      if(event.alpha===null||event.beta===null||event.gamma===null)return;
      this.onCompass({mag:northInDevice(event.alpha,event.beta,event.gamma),weight:1,source:'Absolute orientation'});
    });
  }
  stop(){for(const stop of this.stops.splice(0))stop();}
}
