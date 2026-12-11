import Foundation

/// Picture size from a baseline JPEG header.
public struct JPEGInfo: Equatable, Sendable {
    public let width: Int; public let height: Int

    public init(width: Int, height: Int) { self.width = width; self.height = height }

    /// Reads the SOF0 marker. nil when it is missing or malformed: no SOI, a segment that runs past the end,
    /// a start-of-scan before any SOF0, or a zero dimension. Progressive and other SOF types are not accepted.
    public static func parse(_ jpeg: Data) -> JPEGInfo? {
        let b = [UInt8](jpeg)
        guard b.count >= 4, b[0] == 0xFF, b[1] == 0xD8 else { return nil }
        var i = 2
        while i < b.count {
            guard b[i] == 0xFF else { return nil }
            var m = i + 1
            while m < b.count && b[m] == 0xFF { m += 1 }          // fill bytes
            guard m < b.count else { return nil }
            let marker = b[m]
            i = m + 1
            switch marker {
            case 0xD8, 0x01, 0xD0...0xD7:
                continue                                         // markers without a length field
            case 0xD9, 0xDA:
                return nil                                       // end of image or scan data before SOF0
            default:
                break
            }
            guard i + 1 < b.count else { return nil }
            let length = Int(b[i]) << 8 | Int(b[i + 1])
            guard length >= 2, i + length <= b.count else { return nil }
            if marker == 0xC0 {
                guard length >= 8 else { return nil }
                let height = Int(b[i + 3]) << 8 | Int(b[i + 4])
                let width = Int(b[i + 5]) << 8 | Int(b[i + 6])
                guard width > 0, height > 0 else { return nil }
                return JPEGInfo(width: width, height: height)
            }
            i += length
        }
        return nil
    }
}
