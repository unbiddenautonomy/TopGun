import Foundation
import TopGunKit

/// The optional microSD toggle (6.4). It only commands and mirrors; the file stays on the card as .TGV (5.7).
@MainActor final class SDCardRemote: ObservableObject {
    @Published private(set) var available = false                   // capability SD_SLOT
    @Published private(set) var cardMounted = false                 // capability SD_CARD_MOUNTED
    @Published private(set) var state: SDState = .noSlot            // mirrored from STATUS.sdState
    @Published private(set) var lastError: CommandResult?
    @Published private(set) var freeMB: Int?                        // from EVENT SD_STATE arg2
    private let link: DroneLink

    init(link: DroneLink) { self.link = link }

    func sessionChanged(_ s: SessionInfo?) {
        available = s?.capabilities.contains(.sdSlot) ?? false
        cardMounted = s?.capabilities.contains(.sdCardMounted) ?? false
        if s == nil { state = .noSlot; freeMB = nil }
    }

    func apply(_ status: StatusMessage) {
        state = status.sdState
        if status.sdState == .noCard { cardMounted = false }
        if status.sdState == .idle || status.sdState == .recording { cardMounted = true }
    }

    func apply(_ event: EventMessage) {
        guard event.code == .sdState else { return }
        if let s = SDState(rawValue: UInt8(truncatingIfNeeded: event.arg0)) { state = s }
        if event.argCount >= 3 { freeMB = Int(event.arg2) }
    }

    /// Sends SD_RECORD(1 or 0). The result goes to lastError.
    func setRecording(_ on: Bool) async {
        do {
            let ack = try await link.send(.sdRecord, arg0: on ? 1 : 0)
            lastError = ack.result == .ok ? nil : ack.result
            if let s = SDState(rawValue: UInt8(truncatingIfNeeded: ack.value)) { state = s }
        } catch {
            lastError = .errBusy
        }
    }
}
