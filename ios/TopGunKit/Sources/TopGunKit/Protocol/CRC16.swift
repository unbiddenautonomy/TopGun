import Foundation

/// CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection, no final XOR (3.1.2).
public enum CRC16 {
    static let table: [UInt16] = (0..<256).map { i -> UInt16 in
        var c = UInt16(i) << 8
        for _ in 0..<8 { c = (c & 0x8000) != 0 ? (c << 1) ^ 0x1021 : c << 1 }
        return c
    }

    public static func ccittFalse<S: Sequence>(_ bytes: S, initial: UInt16 = 0xFFFF) -> UInt16 where S.Element == UInt8 {
        var crc = initial
        for b in bytes {
            crc = (crc << 8) ^ table[Int(UInt8(truncatingIfNeeded: crc >> 8) ^ b)]
        }
        return crc
    }
}
