// SLAM Phone iOS host. Compiled by CI (.github/workflows/ios.yml); not yet
// run on a phone. See apps/ios/README.md.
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
