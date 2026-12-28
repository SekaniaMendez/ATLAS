import SwiftUI

struct WatchGuideView: View {
    @ObservedObject var receiver: WatchGuideReceiver

    var body: some View {
        NavigationStack {
            ScrollView {
                TimelineView(.periodic(from: .now, by: 1)) { timeline in
                    VStack(alignment: .leading, spacing: 8) {
                        guide(at: timeline.date)
                    }
                    .frame(maxWidth: .infinity, alignment: .leading)
                    .padding(.horizontal, 4)
                    .padding(.bottom)
                }
            }
            .navigationTitle("ATLAS")
        }
    }

    @ViewBuilder
    private func guide(at date: Date) -> some View {
        if !receiver.isReachable {
            heading("iPhone sin conexión", icon: "iphone.slash", color: .orange)
            Text("Abre ATLAS Viewer en el iPhone enlazado.")
        } else if let snapshot = receiver.snapshot {
            let tracking = snapshot.currentTracking(at: date)
            let reference = snapshot.currentReference(at: date)
            if tracking == .lost {
                trackingStatus(.lost)
                if let reference, reference.phase == .paused {
                    referenceGuide(reference)
                }
            } else if let reference {
                referenceGuide(reference)
            } else {
                trackingStatus(tracking)
            }
        } else {
            heading("Esperando datos", icon: "antenna.radiowaves.left.and.right", color: .cyan)
            Text("Conecta ATLAS Viewer a la Mac.")
        }
    }

    @ViewBuilder
    private func trackingStatus(_ state: WatchTrackingState) -> some View {
        switch state {
        case .initializing:
            heading("Inicializando", icon: "scope", color: .cyan)
        case .tracking:
            heading("Seguimiento activo", icon: "scope", color: .cyan)
            Text("Esperando la guía de referencias.")
        case .unavailable:
            heading("Sin datos recientes", icon: "clock", color: .secondary)
            Text("Comprueba la conexión con ATLAS en el iPhone.")
        case .lost:
            heading("Seguimiento perdido", icon: "exclamationmark.triangle.fill", color: .orange)
        }
    }

    @ViewBuilder
    private func referenceGuide(_ reference: WatchReferenceGuide) -> some View {
        let confirmed = reference.phase == .confirmed || reference.phase == .revisit
        let paused = reference.phase == .paused || reference.phase == .suspended
        let color: Color = confirmed ? .mint : paused ? .orange : .pink
        let icon = confirmed ? "checkmark.circle.fill" : paused ? "pause.circle" : "scope"
        heading(reference.title, icon: icon, color: color)
        if !reference.instruction.isEmpty {
            Text(reference.instruction)
                .font(.body.weight(.medium))
                .fixedSize(horizontal: false, vertical: true)
        }
        if reference.phase == .holding || reference.phase == .paused && reference.progress > 0 {
            ProgressView(value: reference.progress)
                .progressViewStyle(.linear)
                .tint(color)
                .accessibilityLabel("Estabilidad de la referencia")
        }
    }

    private func heading(_ title: String, icon: String, color: Color) -> some View {
        Label {
            Text(title)
                .font(.headline)
                .fixedSize(horizontal: false, vertical: true)
        } icon: {
            Image(systemName: icon)
                .foregroundStyle(color)
                .accessibilityHidden(true)
        }
        .accessibilityAddTraits(.isHeader)
    }
}
