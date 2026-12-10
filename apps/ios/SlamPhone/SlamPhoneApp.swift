// SLAM Phone iOS host. NOT YET BUILT OR RUN: written without a Mac, so it
// has never been compiled. See apps/ios/README.md for how to build it.
//
// The app hosts the same web app (apps/web) in a WKWebView and feeds it the
// sensors Safari cannot reach: CoreMotion at 100 Hz or more, and ARKit's
// camera image with registered LiDAR depth. The message protocol is
// core/src/native-bridge.ts.
import SwiftUI

@main
struct SlamPhoneApp: App {
    var body: some Scene {
        WindowGroup {
            WebHostView()
                .ignoresSafeArea()
        }
    }
}
