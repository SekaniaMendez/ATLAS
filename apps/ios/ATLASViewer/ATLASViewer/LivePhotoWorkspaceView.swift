import SwiftUI
import WebKit

struct LivePhotoWorkspaceView: View {
    let host: String
    let openSettings: () -> Void
    @State private var attempt = 0

    private var viewerURL: URL? {
        guard let address = AtlasServerAddress.parse(host) else { return nil }
        let authority = address.host.contains(":") ? "[\(address.host)]" : address.host
        return URL(string: "http://\(authority):47778/")
    }

    var body: some View {
        if let url = viewerURL {
            PhotoSectorPage(url: url, retry: { attempt += 1 })
                .id("\(url.absoluteString)#\(attempt)")
        } else {
            ContentUnavailableView {
                Label("Malla fotográfica", systemImage: "cube")
            } description: {
                Text("Conecta ATLAS a la Mac que está publicando los sectores.")
            } actions: {
                Button("Ajustes de conexión", action: openSettings)
            }
        }
    }
}

private struct PhotoSectorPage: View {
    let url: URL
    let retry: () -> Void
    @State private var failed = false

    var body: some View {
        ZStack {
            PhotoSectorWebView(url: url, failed: $failed)
            if failed {
                ContentUnavailableView {
                    Label("Visor sin respuesta", systemImage: "wifi.exclamationmark")
                } description: {
                    Text("Comprueba la red local e inicia la captura en la Mac con --sectores-foto.")
                } actions: {
                    Button("Reintentar", action: retry)
                }
                .background(Color.black)
            }
        }
    }
}

private struct PhotoSectorWebView: UIViewRepresentable {
    let url: URL
    @Binding var failed: Bool

    func makeCoordinator() -> Coordinator { Coordinator(destination: url, failed: $failed) }

    func makeUIView(context: Context) -> WKWebView {
        let view = WKWebView()
        view.navigationDelegate = context.coordinator
        view.isOpaque = false
        view.scrollView.isScrollEnabled = false
        view.load(URLRequest(url: url, cachePolicy: .reloadIgnoringLocalCacheData))
        return view
    }

    func updateUIView(_ view: WKWebView, context: Context) { }

    static func dismantleUIView(_ view: WKWebView, coordinator: Coordinator) {
        view.navigationDelegate = nil
        view.stopLoading()
    }

    final class Coordinator: NSObject, WKNavigationDelegate {
        let destination: URL
        @Binding var failed: Bool

        init(destination: URL, failed: Binding<Bool>) {
            self.destination = destination
            self._failed = failed
        }

        func webView(_ view: WKWebView, decidePolicyFor action: WKNavigationAction,
                     decisionHandler: @escaping (WKNavigationActionPolicy) -> Void) {
            let url = action.request.url
            let local = url?.scheme == destination.scheme && url?.host == destination.host && url?.port == destination.port
            decisionHandler(local ? .allow : .cancel)
        }

        func webView(_ view: WKWebView, didFailProvisionalNavigation navigation: WKNavigation!, withError error: Error) {
            if (error as NSError).code != NSURLErrorCancelled { failed = true }
        }

        func webView(_ view: WKWebView, didFail navigation: WKNavigation!, withError error: Error) {
            if (error as NSError).code != NSURLErrorCancelled { failed = true }
        }

        func webViewWebContentProcessDidTerminate(_ view: WKWebView) { failed = true }
    }
}
