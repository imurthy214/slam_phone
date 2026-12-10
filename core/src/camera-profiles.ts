/** Pinhole intrinsics in pixels for an image of the given size. */
export interface PinholeCamera {width:number;height:number;fx:number;fy:number;cx:number;cy:number}

export interface DepthSensorModel {
  /** Valid range, metres. */
  near:number;far:number;
  /** Depth noise standard deviation at range z, metres. */
  std(z:number):number;
}

export function fieldOfViewDegrees(k:PinholeCamera){
  return {horizontal:2*Math.atan(k.width/(2*k.fx))*180/Math.PI,vertical:2*Math.atan(k.height/(2*k.fy))*180/Math.PI};
}

/** Same lens, another image size: scales focal length and principal point
 * (pixel-centre convention), assuming the aspect ratio is kept. */
export function scaleIntrinsics(k:PinholeCamera,width:number,height:number):PinholeCamera{
  const sx=width/k.width,sy=height/k.height;
  return {width,height,fx:k.fx*sx,fy:k.fy*sy,cx:(k.cx+.5)*sx-.5,cy:(k.cy+.5)*sy-.5};
}

/** A centred crop to another aspect ratio at the same pixel scale (how a
 * phone delivers 16:9 video from its 4:3 sensor), then scaled to size. */
export function cropIntrinsics(k:PinholeCamera,width:number,height:number):PinholeCamera{
  const aspect=width/height,full=k.width/k.height;
  const cropW=aspect<full?k.height*aspect:k.width,cropH=aspect<full?k.height:k.width/aspect;
  const cropped={width:cropW,height:cropH,fx:k.fx,fy:k.fy,cx:k.cx-(k.width-cropW)/2,cy:k.cy-(k.height-cropH)/2};
  return scaleIntrinsics(cropped,width,height);
}

/** iPhone Pro main ("wide") camera as ARKit delivers it: 1920×1440 (4:3).
 * Nominal values from published ARKit recordings of iPhone 12–15 Pro; they
 * vary a few percent by model and focus. About 62° × 49° field of view. The
 * iOS app uses ARKit's per-frame intrinsics instead whenever it runs. */
export const IPHONE_WIDE_ARKIT:PinholeCamera=Object.freeze({width:1920,height:1440,fx:1590,fy:1590,cx:959.5,cy:719.5});

/** iPhone Pro LiDAR depth map (ARKit sceneDepth): 256×192, registered to the
 * wide camera, so its intrinsics are the wide camera's scaled to 256×192. */
export const IPHONE_LIDAR_DEPTH:PinholeCamera=Object.freeze(scaleIntrinsics(IPHONE_WIDE_ARKIT,256,192));

/** Nominal LiDAR behaviour: returns to about 5 m, roughly 1 cm noise plus
 * 0.5% of range. Not a measured calibration. */
export const IPHONE_LIDAR_MODEL:DepthSensorModel=Object.freeze({near:.1,far:5,std:(z:number)=>.01+.005*z});

/** Browser camera without depth: assume the wide camera's lens and fit the
 * delivered video size by centred crop. */
export function browserCameraIntrinsics(width:number,height:number){
  return cropIntrinsics(IPHONE_WIDE_ARKIT,width,height);
}
