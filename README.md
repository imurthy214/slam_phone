# SLAM Phone

Phone sensor estimation for [SLAM Lab](https://github.com/CogniPilot/slam_web):
shared core code, plus apps for different phones.

**Try it:** <https://imurthy214.github.io/slam_phone/> (open on a phone, over HTTPS).

## What is here

| Path | What it is |
|---|---|
| `models/PhoneMotionEKF.mo` | The Modelica EKF: attitude, velocity, gyro bias and height, corrected by gravity, by zero velocity while the phone is still, by the compass (heading) and by the barometer (height). |
| `core/generated/` | Rumoca's C export of the model (`npm run codegen`) and its WebAssembly build (`npm run build:wasm`). |
| `core/native/ekf_host.c` | Steps the exported model with fixed-step RK4 at up to 200 Hz, whatever rate the sensor delivers. |
| `core/src/` | TypeScript core: the EKF wrapper, IMU sources, camera capture, iPhone camera and LiDAR intrinsics, IMU–camera time alignment, and the native-app bridge. |
| `apps/web/` | The phone web app, with three views: **Horizon**; **Compass & altitude** (compass dial plus a one-minute height chart of the EKF against the barometer); and **Camera HUD** (the camera picture with the EKF's horizon, pitch ladder, heading tape, height and every measurement drawn on top). |
| `sim/` | A patch and script that run slam_web's simulator and RGB-D SLAM with an iPhone camera, without changing slam_web. |
| `apps/ios/` | iOS host app (Swift) for CoreMotion at 100 Hz or more and ARKit LiDAR depth. Built by GitHub Actions into an unsigned `.ipa`; **not yet run on a phone** (see its README). |

## How the EKF runs

`slam_web` runs Modelica through Rumoca's interpreter on iPhone, because
Safari cannot load Rumoca's multi-memory WebAssembly. That costs about
3.4 ms per sample and a 37 MB compiler download.

Here the model is compiled ahead of time instead:

1. Rumoca exports `PhoneMotionEKF` as plain C (`c-ode` target).
2. clang builds it, with a small RK4 host, into a **60 KB WebAssembly module
   with one memory**, which Safari loads.
3. Each IMU sample is held over its interval and integrated in substeps of at
   most 5 ms: a **200 Hz prediction rate**, like a flight controller's EKF
   (500 Hz or 1000 Hz can be selected in the app).

A sample costs about **17 µs** on a desktop (two RK4 substeps), and a test
checks the compiled filter against Rumoca's own simulation of the model.

## Compass and barometer

| Sensor | iOS app | Browser |
|---|---|---|
| Compass | CoreMotion's calibrated magnetometer, 20 Hz | Safari: `webkitCompassHeading`; Chrome: absolute device orientation |
| Barometer | `CMAltimeter`, relative height about once a second | Not available |

The compass corrects **heading** only: the EKF uses the field's horizontal
direction, so the local dip angle does not matter, and trusts it less while
the phone accelerates or when the field is mostly vertical. Without it,
heading drifts with the gyro's bias (more than 10° in 30 s for a 0.01 rad/s
bias in a test; under 1° with the compass). The barometer corrects
**height**: with a 0.05 m/s² accelerometer bias while the phone moves, height
is off by 2.7 m after 30 s without it and 0.4 m with it. Both can be switched
off in the app to compare.

## Sensor rates

| Source | Where | Rate |
|---|---|---|
| DeviceMotion events | Safari on iPhone | Fixed by the browser, about 60 Hz |
| Generic Sensor API | Chrome on Android | Requests 200 Hz; the browser caps it |
| CoreMotion (iOS app) | Native | 100 Hz requested, up to 200 Hz |

The app shows the delivered sensor rate and the EKF prediction rate.
Flight-controller IMUs run at hundreds of hertz to a kilohertz; on an iPhone
only the native app gets close.

## Camera and RGB-D SLAM

- **Browser:** the rear camera at 640×480 through `getUserMedia`, with nominal
  iPhone wide-lens intrinsics (about 62° × 49°). Frames are time-aligned with
  the IMU (`ImuCameraSync`), giving the IMU motion between frames that a
  visual-inertial SLAM step takes. Browsers give no depth.
- **iOS app:** ARKit's camera image with registered LiDAR depth (256×192, to
  about 5 m), per-frame intrinsics, and CoreMotion on the same clock.
- **slam_web:** `toSlamWebCamera` turns an iPhone RGB-D frame into the inputs
  of slam_web's native Modelica RGB-D SLAM program (640×480 RGB8 and Z16,
  intrinsics, noise and extrinsics).
- **Simulator with an iPhone camera (`sim/`):** `iphone-camera.patch` adds an
  "iPhone LiDAR · 640 × 480" camera to slam_web's drone simulator, so its
  RGB-D SLAM runs with iPhone optics (about 62° × 49°, depth to 5 m).
  slam_web itself is unchanged: `node sim/run-sim.mjs` clones slam_web at a
  pinned commit into a temporary folder, applies the patch, builds and serves
  it (`--no-serve` to only build). Verified on Windows: the script built
  slam_web with the patch, and its live GPU test of native RGB-D SLAM with
  the iPhone camera passed (239 features tracked, 125 map points in three
  steps).

## Develop

```sh
npm install
npm test            # EKF accuracy, Rumoca agreement, camera and alignment helpers
npm run dev         # https needs a tunnel or deployment for phone sensors
npm run build       # static site in dist/
npm run codegen     # regenerate core/generated/*.c,h from the model
npm run build:wasm  # rebuild phone_ekf.wasm (needs clang with wasm32; set CLANG)
```

The generated C and the WebAssembly module are committed, so ordinary builds
need neither Rumoca's templates nor clang.

## Licence

Apache-2.0. See `NOTICE` for third-party material.
