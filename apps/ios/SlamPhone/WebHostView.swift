import SwiftUI
import UniformTypeIdentifiers
import WebKit

/// Hosts the web build (the bundled `web` folder, a copy of `dist`) and
/// connects it to the native sensors. Files are served through a custom
/// `slamphone://` scheme: WKWebView will not fetch() or import ES modules
/// from file:// URLs.
struct WebHostView: UIViewRepresentable {
    func makeCoordinator() -> SensorBridge { SensorBridge() }

    func makeUIView(context: Context) -> WKWebView {
        let configuration = WKWebViewConfiguration()
        configuration.userContentController.add(context.coordinator, name: "slamPhone")
        configuration.allowsInlineMediaPlayback = true
        let bundled = Bundle.main.url(forResource: "web", withExtension: nil)
        if let bundled {
            configuration.setURLSchemeHandler(BundleSchemeHandler(root: bundled), forURLScheme: BundleSchemeHandler.scheme)
        }
        let webView = WKWebView(frame: .zero, configuration: configuration)
        context.coordinator.webView = webView
        if bundled != nil, let start = URL(string: "\(BundleSchemeHandler.scheme)://app/index.html") {
            webView.load(URLRequest(url: start))
        } else if let site = URL(string: "https://imurthy214.github.io/slam_phone/") {
            webView.load(URLRequest(url: site))
        }
        return webView
    }

    func updateUIView(_ uiView: WKWebView, context: Context) {}
}

/// Serves files from a folder in the app bundle.
final class BundleSchemeHandler: NSObject, WKURLSchemeHandler {
    static let scheme = "slamphone"
    private let root: URL

    init(root: URL) { self.root = root.standardizedFileURL }

    func webView(_ webView: WKWebView, start task: WKURLSchemeTask) {
        guard let url = task.request.url else { return }
        var path = url.path
        if path.isEmpty || path == "/" { path = "/index.html" }
        let file = root.appendingPathComponent(String(path.dropFirst())).standardizedFileURL
        // Stay inside the bundled folder.
        guard file.path.hasPrefix(root.path), let data = try? Data(contentsOf: file) else {
            task.didFailWithError(URLError(.fileDoesNotExist))
            return
        }
        let mime = UTType(filenameExtension: file.pathExtension)?.preferredMIMEType ?? "application/octet-stream"
        let response = HTTPURLResponse(url: url, statusCode: 200, httpVersion: "HTTP/1.1",
                                       headerFields: ["Content-Type": mime, "Content-Length": String(data.count)])!
        task.didReceive(response)
        task.didReceive(data)
        task.didFinish()
    }

    func webView(_ webView: WKWebView, stop task: WKURLSchemeTask) {}
}
