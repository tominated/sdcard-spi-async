//! CRC7 (command) and CRC16-CCITT (data block) calculations for the SD SPI protocol.

/// Computes the 7-bit CRC (bits 6..=0) using the SD polynomial `x^7 + x^3 + 1` (`0x09`).
#[must_use]
pub fn crc7(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc ^= 0x89;
            }
            crc <<= 1;
        }
    }
    crc >> 1
}

/// Computes the trailing command frame byte containing CRC7 in bits 7..=1 and the end bit `1`.
#[must_use]
pub fn command_crc7(cmd_bytes: &[u8; 5]) -> u8 {
    (crc7(cmd_bytes) << 1) | 0x01
}

/// Precomputed CRC16-CCITT lookup table (polynomial `0x1021`, MSB-first).
const CRC16_TABLE: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut bit = 0;
        while bit < 8 {
            if crc & 0x8000 != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

/// Computes the 16-bit CRC-CCITT (polynomial `0x1021`, initial value `0x0000`, MSB-first)
/// used for SD data blocks.
#[must_use]
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &byte in data {
        let idx = ((crc >> 8) as u8 ^ byte) as usize;
        crc = (crc << 8) ^ CRC16_TABLE[idx];
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_crc7_spec_vectors() {
        // SD Physical Layer Spec command CRC7 examples (including stop bit)
        assert_eq!(command_crc7(&[0x40, 0x00, 0x00, 0x00, 0x00]), 0x95); // CMD0
        assert_eq!(command_crc7(&[0x48, 0x00, 0x00, 0x01, 0xAA]), 0x87); // CMD8
        assert_eq!(command_crc7(&[0x51, 0x00, 0x00, 0x00, 0x00]), 0x55); // CMD17
        assert_eq!(command_crc7(&[0x41, 0x00, 0x00, 0x00, 0x00]), 0xF9); // CMD1
    }

    #[test]
    fn crc16_spec_vectors() {
        // SD Physical Layer Spec: 512 bytes of 0xFF -> 0x7FA1
        let ff_block = [0xFFu8; 512];
        assert_eq!(crc16(&ff_block), 0x7FA1);

        // Standard CRC16-XMODEM check vector: "123456789" -> 0x31C3
        assert_eq!(crc16(b"123456789"), 0x31C3);

        // Empty slice -> 0x0000
        assert_eq!(crc16(&[]), 0x0000);
    }
}
