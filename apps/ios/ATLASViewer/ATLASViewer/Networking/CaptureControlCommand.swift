import Foundation

/// Private app-container control, written by a paired Mac. Wall time here is
/// only command expiry; it never participates in camera/LiDAR synchronization.
struct CaptureControlCommand: Equatable {
    enum Action: String { case start, stop }
    let commandID: UUID
    let sessionID: UUID
    let action: Action
    let address: AtlasServerAddress?
    let rgbPreviewProfileID: String?
    let streamOnly: Bool
    let issuedUnixSeconds: Double
    let expiresUnixSeconds: Double

    enum Invalid: Error { case malformed, expired }

    static func decode(_ data: Data, now: Double) throws -> CaptureControlCommand {
        guard data.count <= 8192,
              let object = try JSONSerialization.jsonObject(with: data) as? [String: Any],
              Set(object.keys).isSubset(of: ["schema_version", "command_id", "session_id", "action",
                                            "host", "stream_only", "rgb_preview_profile_id", "issued_unix_s", "expires_unix_s"]) else {
            throw Invalid.malformed
        }
        struct Payload: Decodable {
            let schema_version: Int
            let command_id: String
            let session_id: String
            let action: String
            let host: String?
            let stream_only: Bool?
            let rgb_preview_profile_id: String?
            let issued_unix_s: Double
            let expires_unix_s: Double
        }
        let value = try JSONDecoder().decode(Payload.self, from: data)
        func canonicalUUID(_ text: String) -> UUID? {
            guard text.count == 36, let uuid = UUID(uuidString: text),
                  uuid.uuidString.lowercased() == text.lowercased() else { return nil }
            return uuid
        }
        guard value.schema_version == 1, let command = canonicalUUID(value.command_id),
              let session = canonicalUUID(value.session_id), let action = Action(rawValue: value.action),
              value.issued_unix_s.isFinite, value.expires_unix_s.isFinite, now.isFinite,
              value.expires_unix_s > value.issued_unix_s,
              value.expires_unix_s - value.issued_unix_s <= 120 else { throw Invalid.malformed }
        guard value.issued_unix_s <= now + 5, value.expires_unix_s > now else { throw Invalid.expired }
        var address: AtlasServerAddress?
        if let host = value.host {
            guard action == .start, host == host.trimmingCharacters(in: .whitespacesAndNewlines),
                  !host.contains("://"), !host.contains("/"), let parsed = AtlasServerAddress.parse(host)
            else { throw Invalid.malformed }
            address = parsed
        }
        if object.keys.contains("rgb_preview_profile_id") {
            guard action == .start, let id = value.rgb_preview_profile_id,
                  (1...128).contains(id.utf8.count), id.utf8.allSatisfy({ byte in
                      (65...90).contains(byte) || (97...122).contains(byte) || (48...57).contains(byte)
                          || byte == 46 || byte == 95 || byte == 45
                  }) else { throw Invalid.malformed }
        }
        if object.keys.contains("stream_only") {
            guard action == .start, value.stream_only != nil, value.rgb_preview_profile_id != nil else {
                throw Invalid.malformed
            }
        }
        return CaptureControlCommand(commandID: command, sessionID: session, action: action, address: address,
                                     rgbPreviewProfileID: value.rgb_preview_profile_id, streamOnly: value.stream_only ?? false,
                                     issuedUnixSeconds: value.issued_unix_s, expiresUnixSeconds: value.expires_unix_s)
    }
}
