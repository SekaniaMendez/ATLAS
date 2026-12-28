import CoreBluetooth
import SwiftUI
#if ATLAS_INSTA360_SDK
import INSCameraServiceSDK
#endif

// Both CoreBluetooth and the published UI state run on the main queue.
final class OneX2Remote: NSObject, ObservableObject, CBCentralManagerDelegate {
    struct Camera: Identifiable {
        let id: UUID
        let name: String
    }

    enum Phase { case idle, searching, connecting, checking, ready, recording, busy, confirming }

    #if ATLAS_INSTA360_SDK
    static let canControl = true
    private var manager: INSBluetoothManager?
    private var device: INSBluetoothDevice?
    private var commands: INSCameraBasicCommands?
    private var connectTask: Any?
    private var operation = UUID()
    #else
    static let canControl = false
    #endif

    @Published private(set) var phase = Phase.idle
    @Published private(set) var message = ""
    @Published private(set) var cameras: [Camera] = []
    private var central: CBCentralManager?
    private var timeout: DispatchWorkItem?
    var isRecording: Bool { phase == .recording }
    var hasSession: Bool { phase != .idle && phase != .searching }

    func search() {
        guard phase == .idle else { return }
        cameras = []
        phase = .searching
        message = "Buscando cámaras cercanas…"
        if let central {
            centralManagerDidUpdateState(central)
        } else {
            central = CBCentralManager(delegate: self, queue: .main)
        }
        if phase == .searching {
            afterTimeout(18) { [weak self] in self?.endSearch() }
        }
    }

    func endSearch() {
        guard phase == .searching else { return }
        if central?.isScanning == true { central?.stopScan() }
        timeout?.cancel()
        phase = .idle
        message = cameras.isEmpty ? "No se encontró la ONE X2. Enciéndela y vuelve a buscar." : ""
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        guard phase != .idle else { return }
        switch central.state {
        case .poweredOn:
            if phase == .searching { central.scanForPeripherals(withServices: nil) }
        case .unknown, .resetting:
            if hasSession { reset("Se interrumpió Bluetooth. Verifica la grabación en la cámara.") }
        case .unauthorized: reset("Permite que ATLAS Viewer use Bluetooth en Ajustes.")
        case .poweredOff: reset("Activa Bluetooth y vuelve a buscar.")
        default: reset("Bluetooth no está disponible en este dispositivo.")
        }
    }

    func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard phase == .searching else { return }
        let names = [advertisementData[CBAdvertisementDataLocalNameKey] as? String, peripheral.name]
        guard let name = names.compactMap({ $0 }).first(where: {
            $0.uppercased().filter { $0.isLetter || $0.isNumber }.contains("ONEX2")
        }), !cameras.contains(where: { $0.id == peripheral.identifier }) else { return }
        cameras.append(Camera(id: peripheral.identifier, name: name))
    }

    func leaveForeground() {
        if hasSession { reset("Vuelve a conectar para consultar el estado de la cámara.") }
        else { endSearch() }
    }

    func reset(_ reason: String) {
        endSearch()
        timeout?.cancel()
        #if ATLAS_INSTA360_SDK
        operation = UUID()
        manager?.delegate = nil
        if let connectTask { manager?.cancelConnect(connectTask) }
        if let device { manager?.disconnectDevice(device) }
        if manager != nil { INSCameraManager.usb().shutdown() }
        connectTask = nil
        device = nil
        commands = nil
        manager = nil
        #endif
        cameras = []
        phase = .idle
        message = reason
    }

    private func afterTimeout(_ seconds: Double, perform: @escaping () -> Void) {
        timeout?.cancel()
        let item = DispatchWorkItem(block: perform)
        timeout = item
        DispatchQueue.main.asyncAfter(deadline: .now() + seconds, execute: item)
    }

    func connect(_ camera: Camera) {
        #if ATLAS_INSTA360_SDK
        guard !hasSession else { return }
        endSearch()
        phase = .connecting
        message = "Conectando con \(camera.name)…"
        INSCameraManager.usb().setup()
        let manager = INSBluetoothManager()
        manager.delegate = self
        self.manager = manager
        afterTimeout(25) { [weak self] in self?.reset("La ONE X2 no respondió a la conexión.") }
        awaitManager(camera.id, token: operation)
        #endif
    }

    #if ATLAS_INSTA360_SDK
    private func awaitManager(_ id: UUID, token: UUID) {
        guard operation == token, let manager else { return }
        switch manager.state {
        case .bluetoothDisable, .bluetoothUnauthorized:
            reset("Revisa el permiso Bluetooth de ATLAS y vuelve a buscar.")
        case .ready:
            connectTask = manager.connect(with: id) { [weak self] error, device in
                DispatchQueue.main.async {
                    guard let self, self.operation == token else { return }
                    self.connectTask = nil
                    self.device = device
                    guard error == nil, let device, UUID(uuidString: device.identifierUUIDStringSafe) == id,
                          let commands = self.manager?.getCommandBy(device) as? INSCameraBasicCommands else {
                        self.reset(error?.localizedDescription ?? "La cámara no aceptó la conexión.")
                        return
                    }
                    self.commands = commands
                    self.phase = .checking
                    self.message = "Consultando la grabación…"
                    self.readStatus(token: token, expected: nil)
                }
            }
        default:
            DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) { [weak self] in
                self?.awaitManager(id, token: token)
            }
        }
    }

    private func readStatus(token: UUID, expected: Phase?) {
        guard token == operation, let commands else { return }
        if expected == nil { armResponseTimeout() }
        commands.getCurrentCaptureStatus { [weak self] error, status in
            DispatchQueue.main.async {
                guard let self, self.operation == token else { return }
                guard error == nil, let status else {
                    self.reset(error?.localizedDescription ?? "Verifica la grabación en la cámara y reconecta.")
                    return
                }
                let observed: Phase
                switch status.state.rawValue {
                case 0: observed = .ready       // NotCapture
                case 1: observed = .recording   // NormalCapture
                default: observed = .busy       // Other capture modes cannot be controlled here.
                }
                let pending = expected != nil && observed != expected
                if !pending {
                    self.timeout?.cancel()
                    self.phase = observed
                    switch observed {
                    case .ready: self.message = "Cámara conectada · Sin grabación"
                    case .recording: self.message = "Grabando video en la microSD"
                    default: self.message = "La cámara está en otro modo de captura."
                    }
                }
                DispatchQueue.main.asyncAfter(deadline: .now() + 1) { [weak self] in
                    self?.readStatus(token: token, expected: pending ? expected : nil)
                }
            }
        }
    }

    private func armResponseTimeout() {
        afterTimeout(12) { [weak self] in
            self?.reset("Sin confirmación de la ONE X2. Verifica la grabación en la cámara antes de continuar.")
        }
    }
    #endif

    func setRecording(_ start: Bool) {
        #if ATLAS_INSTA360_SDK
        guard let commands, phase == (start ? .ready : .recording) else { return }
        let token = UUID()
        operation = token   // Ignore any status read issued before this command.
        phase = .confirming
        message = start ? "Confirmando inicio de grabación…" : "Confirmando fin de grabación…"
        armResponseTimeout()
        let completed: (Error?) -> Void = { [weak self] error in
            DispatchQueue.main.async {
                guard let self, self.operation == token else { return }
                if let error { self.reset(error.localizedDescription); return }
                self.readStatus(token: token, expected: start ? .recording : .ready)
            }
        }
        if start { commands.startCapture(with: nil, completion: completed) }
        else { commands.stopCapture(with: nil) { error, _ in completed(error) } }
        #endif
    }
}

#if ATLAS_INSTA360_SDK
extension OneX2Remote: INSBluetoothManagerDelegate {
    func device(_ device: INSBluetoothDevice, didDisconnectWithError error: Error?) {
        DispatchQueue.main.async { [weak self] in
            guard let self, self.device === device else { return }
            self.reset(error?.localizedDescription ?? "Conexión perdida. Verifica la grabación en la ONE X2.")
        }
    }
}
#endif

struct OneX2Panel: View {
    @ObservedObject var remote: OneX2Remote
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    if !remote.message.isEmpty { Text(remote.message) }
                    if !remote.hasSession {
                        Button(remote.phase == .searching ? "Detener búsqueda" : "Buscar ONE X2") {
                            if remote.phase == .searching { remote.endSearch() } else { remote.search() }
                        }
                        ForEach(remote.cameras) { camera in
                            if OneX2Remote.canControl {
                                Button("Conectar a \(camera.name)") { remote.connect(camera) }
                            } else {
                                Label(camera.name, systemImage: "video")
                            }
                        }
                    } else {
                        if remote.phase == .ready {
                            Button("Iniciar grabación") { remote.setRecording(true) }
                        } else if remote.isRecording {
                            Button("Detener grabación", role: .destructive) { remote.setRecording(false) }
                        }
                        Button("Desconectar Bluetooth") {
                            remote.reset("Control desconectado. Verifica la grabación en la ONE X2.")
                        }
                    }
                } footer: {
                    Text(OneX2Remote.canControl
                         ? "Selecciona video 360° estándar en la ONE X2. El video se guarda en su microSD y el mapa sigue conectado por Wi-Fi."
                         : "Esta versión detecta la ONE X2. Para este levantamiento, inicia y detén el video con el botón de la cámara. El control desde ATLAS requiere compilar con el SDK de Insta360.")
                }
            }
            .navigationTitle("Insta360 ONE X2")
            .toolbar { Button("Volver al mapa") { dismiss() } }
        }
    }
}
