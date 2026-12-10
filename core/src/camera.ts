import {browserCameraIntrinsics,scaleIntrinsics,type PinholeCamera} from './camera-profiles';
import {NATIVE_BRIDGE,decodeBase64,type NativeRgbdFrame} from './native-bridge';
import type {RgbdFrame} from './rgbd';

type FrameMetadata={captureTime?:number;presentationTime?:number;expectedDisplayTime?:number;mediaTime?:number};
type VideoWithFrameCallback=HTMLVideoElement&{
  requestVideoFrameCallback?(callback:(now:number,metadata:FrameMetadata)=>void):number;
  cancelVideoFrameCallback?(handle:number):void;
};

/** Rear camera through getUserMedia. Browsers give no depth (iPhone LiDAR
 * needs the native app), so frames carry RGB only. Timestamps use the
 * camera's capture time where the browser reports it, on the same
 * performance.now() clock as motion events.
 *
 * Copying a frame's pixels out of the video is slow enough to hold up motion
 * events, so `rgb` is read only when a consumer asks for it. Read it inside
 * the onFrame callback: later, the video has moved on. */
export class BrowserCamera {
  private stream?:MediaStream;private handle=0;private running=false;
  private canvas=document.createElement('canvas');
  private context=this.canvas.getContext('2d',{willReadFrequently:true})!;
  intrinsics?:PinholeCamera;
  constructor(readonly video:VideoWithFrameCallback,
    private readonly request={width:640,height:480,fps:30}){}

  async start(onFrame:(frame:RgbdFrame)=>void){
    if(!navigator.mediaDevices?.getUserMedia)throw new Error('This browser has no camera access (HTTPS is required)');
    this.stream=await navigator.mediaDevices.getUserMedia({audio:false,video:{facingMode:{ideal:'environment'},
      width:{ideal:this.request.width},height:{ideal:this.request.height},frameRate:{ideal:this.request.fps}}});
    this.video.srcObject=this.stream;this.video.muted=true;this.video.playsInline=true;
    await this.video.play();
    const width=this.video.videoWidth,height=this.video.videoHeight;
    this.canvas.width=width;this.canvas.height=height;
    this.intrinsics=browserCameraIntrinsics(width,height);
    this.running=true;
    const pixels=()=>{
      this.context.drawImage(this.video,0,0,width,height);
      const rgba=this.context.getImageData(0,0,width,height).data,rgb=new Uint8Array(width*height*3);
      for(let i=0,j=0;i<rgba.length;i+=4,j+=3){rgb[j]=rgba[i];rgb[j+1]=rgba[i+1];rgb[j+2]=rgba[i+2];}
      return rgb;
    };
    const grab=(time:number)=>{
      let rgb:Uint8Array|undefined;
      onFrame({time:time/1000,get rgb(){return rgb??=pixels();},width,height,intrinsics:this.intrinsics!});
    };
    if(this.video.requestVideoFrameCallback){
      const loop=(now:number,metadata:FrameMetadata)=>{
        if(!this.running)return;
        grab(metadata.captureTime??now);
        this.handle=this.video.requestVideoFrameCallback!(loop);
      };
      this.handle=this.video.requestVideoFrameCallback(loop);
    }else{
      const loop=()=>{if(!this.running)return;grab(performance.now());this.handle=requestAnimationFrame(loop);};
      this.handle=requestAnimationFrame(loop);
    }
  }

  stop(){
    this.running=false;
    if(this.video.cancelVideoFrameCallback)this.video.cancelVideoFrameCallback(this.handle);else cancelAnimationFrame(this.handle);
    for(const track of this.stream?.getTracks()??[])track.stop();
    this.stream=undefined;this.video.srcObject=null;
  }
}

/** ARKit camera with registered LiDAR depth, from the iOS app. */
export class NativeCamera {
  private off?:()=>void;
  intrinsics?:PinholeCamera;
  constructor(private readonly request={width:640,height:480,fps:10,depth:true}){}
  static available(){return typeof window!=='undefined'&&!!window.webkit?.messageHandlers?.slamPhone;}
  async start(onFrame:(frame:RgbdFrame)=>void){
    this.off=NATIVE_BRIDGE.onRgbd(message=>onFrame(this.frame(message)));
    NATIVE_BRIDGE.send({type:'start-camera',...this.request});
  }
  private frame(m:NativeRgbdFrame):RgbdFrame{
    const k=this.intrinsics={width:m.rgb.width,height:m.rgb.height,fx:m.intrinsics.fx,fy:m.intrinsics.fy,cx:m.intrinsics.cx,cy:m.intrinsics.cy};
    const frame:RgbdFrame={time:m.t,rgb:decodeBase64(m.rgb.base64),width:k.width,height:k.height,intrinsics:k};
    if(m.depth){
      const bytes=decodeBase64(m.depth.base64);
      frame.depth=new Float32Array(bytes.buffer,bytes.byteOffset,bytes.byteLength/4);
      frame.depthIntrinsics=scaleIntrinsics(k,m.depth.width,m.depth.height);
    }
    return frame;
  }
  stop(){this.off?.();this.off=undefined;NATIVE_BRIDGE.send({type:'stop-camera'});}
}
