// NOT YET BUILT OR RUN. See apps/ios/README.md.
import SwiftUI
import WebKit

/// Loads the bundled web build (the `web` folder reference: a copy of `dist`)
/// and connects it to the native sensors.
struct WebHostView: UIViewRepresentable {
    func makeCoordinator() -> SensorBridge { SensorBridge() }

    func makeUIView(context: Context) -> WKWebView {
        let configuration = WKWebViewConfiguration()
        configuration.userContentController.add(context.coordinator, name: "slamPhone")
        configuration.allowsInlineMediaPlayback = true
        let webView = WKWebView(frame: .zero, configuration: configuration)
        context.coordinator.webView = webView
        if let index = Bundle.main.url(forResource: "index", withExtension: "html", subdirectory: "web") {
            webView.loadFileURL(index, allowingReadAccessTo: index.deletingLastPathComponent())
        } else if let site = URL(string: "https://imurthy214.github.io/slam_phone/") {
            webView.load(URLRequest(url: site))
        }
        return webView
    }

    func updateUIView(_ uiView: WKWebView, context: Context) {}
}
