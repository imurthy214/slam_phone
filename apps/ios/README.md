# SLAM Phone for iOS

> **Status: compiles, not yet run on a phone.** GitHub Actions builds it on
> macOS (`.github/workflows/ios.yml`) with no errors or warnings and uploads
> an unsigned `SlamPhone-unsigned.ipa`. Nobody has installed or run it yet.

Safari gives web pages motion data at about 60 Hz and no LiDAR. This app
hosts the same web app (`apps/web`) in a `WKWebView` and feeds it what only
native code can read:

- **CoreMotion:** raw accelerometer and gyroscope at 100 Hz (up to 200 Hz),
  plus the calibrated magnetometer (20 Hz) and the barometer (`CMAltimeter`),
  not the fused `CMDeviceMotion`, because the EKF estimates gyro bias itself.
- **ARKit:** the wide camera image (scaled to 640×480) with registered LiDAR
  depth (`sceneDepth`, 256×192 float32 metres, plus confidence) and ARKit's
  per-frame intrinsics.

Both use the device's uptime clock, so IMU and camera samples line up. The
messages are defined in `core/src/native-bridge.ts`.

## Install without a Mac

1. Download `SlamPhone-unsigned-ipa` from the latest "iOS app" run under
   the repository's Actions tab, and unzip it.
2. Sign and install it with your Apple ID using a sideloading tool on
   Windows (for example Sideloadly, which needs Apple's iTunes installed).
   With a free Apple ID the app stops opening after 7 days; reinstall it.
3. On the iPhone: Settings → General → VPN & Device Management → trust your
   Apple ID, and turn on Developer Mode if asked.

## Build on a Mac (needs Xcode 15 or later)

The quickest route: `brew install xcodegen`, build the web app and copy
`dist` to `apps/ios/web`, then `xcodegen generate` in `apps/ios` and open
`SlamPhone.xcodeproj`. Or by hand:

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
