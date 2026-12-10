# SLAM Phone for iOS

> **Status: not built yet.** These sources were written without a Mac and
> have never been compiled or run. Expect small fixes on the first build.

Safari gives web pages motion data at about 60 Hz and no LiDAR. This app
hosts the same web app (`apps/web`) in a `WKWebView` and feeds it what only
native code can read:

- **CoreMotion:** raw accelerometer and gyroscope at 100 Hz (up to 200 Hz),
  not the fused `CMDeviceMotion`, because the EKF estimates gyro bias itself.
- **ARKit:** the wide camera image (scaled to 640×480) with registered LiDAR
  depth (`sceneDepth`, 256×192 float32 metres, plus confidence) and ARKit's
  per-frame intrinsics.

Both use the device's uptime clock, so IMU and camera samples line up. The
messages are defined in `core/src/native-bridge.ts`.

## Build (needs a Mac with Xcode 15 or later)

1. In Xcode: File → New → Project → iOS App, named `SlamPhone`, interface
   SwiftUI. Delete the generated `ContentView.swift` and app file.
2. Drag the three `.swift` files from `SlamPhone/` into the project.
3. Build the web app (`npm run build` in the repository root) and drag the
   `dist` folder into the project as a **folder reference** named `web`
   (blue folder). Without it, the app loads the GitHub Pages site.
4. In the target's Info settings add:
   - `NSCameraUsageDescription`: "The camera and LiDAR feed visual SLAM."
   - `NSMotionUsageDescription`: "Motion sensors feed the orientation filter."
5. Choose your iPhone, set a signing team, and Run. LiDAR needs an iPhone
   12 Pro or later Pro model; other iPhones send images without depth.

## To check on the first run

- Gyro and accelerometer axes match the web app's device frame (tilt the
  phone: roll and pitch should match Safari's).
- The camera extrinsics constant `ARKIT_OPTICAL_TO_DEVICE` in
  `core/src/rgbd.ts` (ARKit images are in landscape orientation).
- JSON transfer of 640×480 frames is fine at about 10 Hz; faster camera
  rates need a binary channel.
