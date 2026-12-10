// Compiled by CI; not yet run on a phone. See apps/ios/README.md.
import ARKit
import CoreImage
import CoreMotion
import WebKit

/// Streams CoreMotion and ARKit to the web app. Messages follow
/// core/src/native-bridge.ts. All times are seconds of system uptime, the
/// clock both CoreMotion and ARKit stamp with.
final class SensorBridge: NSObject, WKScriptMessageHandler, ARSessionDelegate {
    weak var webView: WKWebView?

    private let motion = CMMotionManager()
    private let motionQueue: OperationQueue = {
        let queue = OperationQueue()
        queue.name = "slam-phone.motion"
        queue.maxConcurrentOperationCount = 1
        return queue
    }()
    private let altimeter = CMAltimeter()
    private var latestForce: [Double]?
    private var pending: [[String: Any]] = []
    private var lastFlush = 0.0

    private let session = ARSession()
    private let ciContext = CIContext(options: [.useSoftwareRenderer: false])
    private var cameraInterval = 1.0 / 10
    private var lastFrameTime = 0.0
    private var frameSize = CGSize(width: 640, height: 480)
    private var sendingFrame = false

    // MARK: Web → native

    func userContentController(_ controller: WKUserContentController, didReceive message: WKScriptMessage) {
        guard let body = message.body as? [String: Any], let type = body["type"] as? String else { return }
        switch type {
        case "start-imu": startImu(hz: body["hz"] as? Double ?? 100)
        case "stop-imu": motion.stopAccelerometerUpdates(); motion.stopGyroUpdates()
        case "start-aiding": startAiding()
        case "stop-aiding": motion.stopDeviceMotionUpdates(); altimeter.stopRelativeAltitudeUpdates()
        case "start-camera":
            cameraInterval = 1.0 / max(1, body["fps"] as? Double ?? 10)
            frameSize = CGSize(width: body["width"] as? Double ?? 640, height: body["height"] as? Double ?? 480)
            startCamera(depth: body["depth"] as? Bool ?? true)
        case "stop-camera": session.pause()
        default: break
        }
    }

    // MARK: CoreMotion

    /// Raw accelerometer and gyroscope (not CMDeviceMotion, which is already
    /// fused and bias-corrected: the EKF estimates the bias itself). Each gyro
    /// sample is paired with the latest accelerometer sample.
    private func startImu(hz: Double) {
        guard motion.isAccelerometerAvailable, motion.isGyroAvailable else {
            status("This device has no accelerometer or gyroscope"); return
        }
        let interval = 1.0 / min(max(hz, 10), 200)
        motion.accelerometerUpdateInterval = interval
        motion.gyroUpdateInterval = interval
        motion.startAccelerometerUpdates(to: motionQueue) { [weak self] data, _ in
            guard let a = data?.acceleration else { return }
            // CoreMotion reports acceleration in g with gravity pointing down
            // (face up reads z = -1); specific force is the negative, in m/s².
            self?.latestForce = [-a.x * 9.80665, -a.y * 9.80665, -a.z * 9.80665]
        }
        motion.startGyroUpdates(to: motionQueue) { [weak self] data, _ in
            guard let self, let data, let force = self.latestForce else { return }
            let r = data.rotationRate
            self.pending.append(["type": "imu", "t": data.timestamp, "accel": force, "gyro": [r.x, r.y, r.z]])
            // Batch to about 60 messages a second; each carries every sample.
            if data.timestamp - self.lastFlush >= 1.0 / 60 {
                self.lastFlush = data.timestamp
                self.send(self.pending)
                self.pending.removeAll(keepingCapacity: true)
            }
        }
        status("CoreMotion running at \(Int(1 / interval)) Hz")
    }

    // MARK: Compass and barometer

    /// Calibrated magnetic field (µT, device frame) from CMDeviceMotion, which
    /// removes the phone's own hard-iron offset, at 20 Hz; and CMAltimeter's
    /// barometric height relative to the start, about 1 Hz.
    private func startAiding() {
        if motion.isDeviceMotionAvailable,
           CMMotionManager.availableAttitudeReferenceFrames().contains(.xArbitraryCorrectedZVertical) {
            motion.deviceMotionUpdateInterval = 1.0 / 20
            motion.startDeviceMotionUpdates(using: .xArbitraryCorrectedZVertical, to: motionQueue) { [weak self] data, _ in
                guard let data else { return }
                let m = data.magneticField
                self?.send([["type": "mag", "t": data.timestamp, "field": [m.field.x, m.field.y, m.field.z],
                             "accuracy": Int(m.accuracy.rawValue)]])
            }
        } else {
            status("No magnetometer on this device")
        }
        if CMAltimeter.isRelativeAltitudeAvailable() {
            altimeter.startRelativeAltitudeUpdates(to: motionQueue) { [weak self] data, _ in
                guard let data else { return }
                self?.send([["type": "baro", "t": data.timestamp, "height": data.relativeAltitude.doubleValue,
                             "pressure": data.pressure.doubleValue]])
            }
        } else {
            status("No barometer on this device")
        }
    }

    // MARK: ARKit

    private func startCamera(depth: Bool) {
        let configuration = ARWorldTrackingConfiguration()
        if depth, ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            configuration.frameSemantics.insert(.sceneDepth)
        } else if depth {
            status("No LiDAR on this iPhone: sending camera images without depth")
        }
        session.delegate = self
        session.run(configuration)
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard frame.timestamp - lastFrameTime >= cameraInterval, !sendingFrame else { return }
        lastFrameTime = frame.timestamp
        sendingFrame = true
        defer { sendingFrame = false }

        // Camera image: YCbCr 1920×1440 in the sensor's landscape orientation,
        // scaled to the requested size and packed as RGB8.
        let image = CIImage(cvPixelBuffer: frame.capturedImage)
        let sx = frameSize.width / image.extent.width, sy = frameSize.height / image.extent.height
        let scaled = image.transformed(by: CGAffineTransform(scaleX: sx, y: sy))
        let width = Int(frameSize.width), height = Int(frameSize.height)
        var rgba = [UInt8](repeating: 0, count: width * height * 4)
        ciContext.render(scaled, toBitmap: &rgba, rowBytes: width * 4,
                         bounds: CGRect(x: 0, y: 0, width: width, height: height),
                         format: .RGBA8, colorSpace: CGColorSpaceCreateDeviceRGB())
        var rgb = [UInt8](repeating: 0, count: width * height * 3)
        for i in 0..<(width * height) {
            rgb[3 * i] = rgba[4 * i]; rgb[3 * i + 1] = rgba[4 * i + 1]; rgb[3 * i + 2] = rgba[4 * i + 2]
        }

        // ARKit intrinsics are for the full captured image; scale them.
        let k = frame.camera.intrinsics, full = frame.camera.imageResolution
        let kx = Double(frameSize.width / full.width), ky = Double(frameSize.height / full.height)
        var message: [String: Any] = [
            "type": "rgbd", "t": frame.timestamp,
            "rgb": ["width": width, "height": height, "base64": Data(rgb).base64EncodedString()],
            "intrinsics": ["fx": Double(k[0][0]) * kx, "fy": Double(k[1][1]) * ky,
                           "cx": (Double(k[2][0]) + 0.5) * kx - 0.5, "cy": (Double(k[2][1]) + 0.5) * ky - 0.5,
                           "width": width, "height": height],
            "arkitPose": (0..<4).flatMap { c in (0..<4).map { r in Double(frame.camera.transform[c][r]) } },
        ]
        if let depth = frame.sceneDepth {
            message["depth"] = depthMessage(depth)
        }
        send([message])
    }

    /// LiDAR depth: 256×192 float32 metres, plus ARKit's 0–2 confidence.
    private func depthMessage(_ depth: ARDepthData) -> [String: Any] {
        let map = depth.depthMap
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        let width = CVPixelBufferGetWidth(map), height = CVPixelBufferGetHeight(map)
        let rowBytes = CVPixelBufferGetBytesPerRow(map)
        var packed = Data(capacity: width * height * 4)
        if let base = CVPixelBufferGetBaseAddress(map) {
            for row in 0..<height {
                packed.append(base.advanced(by: row * rowBytes).assumingMemoryBound(to: UInt8.self), count: width * 4)
            }
        }
        var result: [String: Any] = ["width": width, "height": height, "base64": packed.base64EncodedString()]
        if let confidence = depth.confidenceMap {
            CVPixelBufferLockBaseAddress(confidence, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(confidence, .readOnly) }
            let confidenceRow = CVPixelBufferGetBytesPerRow(confidence)
            var levels = Data(capacity: width * height)
            if let base = CVPixelBufferGetBaseAddress(confidence) {
                for row in 0..<height {
                    levels.append(base.advanced(by: row * confidenceRow).assumingMemoryBound(to: UInt8.self), count: width)
                }
            }
            result["confidenceBase64"] = levels.base64EncodedString()
        }
        return result
    }

    // MARK: Native → web

    private func status(_ text: String) { send([["type": "status", "message": text]]) }

    private func send(_ messages: [[String: Any]]) {
        guard let data = try? JSONSerialization.data(withJSONObject: messages),
              let json = String(data: data, encoding: .utf8) else { return }
        // Pass the JSON as a JavaScript string literal.
        guard let literalData = try? JSONSerialization.data(withJSONObject: [json]),
              let literal = String(data: literalData, encoding: .utf8) else { return }
        DispatchQueue.main.async { [weak self] in
            self?.webView?.evaluateJavaScript("window.slamPhoneNative?.receive(\(literal)[0])")
        }
    }
}
