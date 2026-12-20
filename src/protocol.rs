//! SDHC/SDXC SPI protocol constants, commands, `R1`, CRC7, and CSDv2 parsing.

use bitflags::bitflags;

/// Standard SD block (sector) size in bytes.
pub const BLOCK_SIZE: usize = 512;

pub(crate) const DUMMY_BYTE: u8 = 0xFF;
pub(crate) const DATA_START_TOKEN: u8 = 0xFE;

pub(crate) const CMD8_ARG: u32 = 0x0000_01AA; // 2.7–3.6 V + 0xAA check pattern
pub(crate) const ACMD41_HCS: u32 = 0x4000_0000;
pub(crate) const NCR_MAX_BYTES: usize = 16;
pub(crate) const OCR_POWER_UP_STATUS: u32 = 1 << 31;
pub(crate) const OCR_CCS: u32 = 1 << 30;

pub(crate) const DATA_RESP_MASK: u8 = 0x1F;
pub(crate) const DATA_RESP_ACCEPTED: u8 = 0x05;
pub(crate) const DATA_RESP_CRC_ERROR: u8 = 0x0B;
pub(crate) const DATA_RESP_WRITE_ERROR: u8 = 0x0D;

/// SD commands used in SPI mode.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum Command {
    GoIdleState = 0,
    SendIfCond = 8,
    SendCsd = 9,
    ReadSingleBlock = 17,
    WriteBlock = 24,
    SdSendOpCond = 41,
    AppCmd = 55,
    ReadOcr = 58,
}

impl Command {
    pub(crate) const fn start_byte(self) -> u8 {
        0x40 | (self as u8)
    }
}

/// Computes the trailing SD command byte: CRC7 (`x^7 + x^3 + 1`) in bits `7..=1` and end bit `1`.
pub(crate) fn command_crc7(cmd_bytes: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in cmd_bytes {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc ^= 0x89;
            }
            crc <<= 1;
        }
    }
    ((crc >> 1) << 1) | 0x01
}

/// Parses a 16-byte CSD v2.0 (SDHC/SDXC) register into its 512-byte block count.
///
/// SD Physical Layer Spec Section 5.3.3: `CSD_STRUCTURE == 1`, `C_SIZE` = bits `[69:48]`,
/// capacity = `(C_SIZE + 1) * 512 KiB`.
pub(crate) fn parse_csd_v2_blocks(raw: &[u8; 16]) -> Option<u64> {
    if (raw[0] >> 6) != 1 {
        return None;
    }
    let c_size = (u32::from(raw[7] & 0x3F) << 16) | (u32::from(raw[8]) << 8) | u32::from(raw[9]);
    Some((u64::from(c_size) + 1) * 1024)
}

bitflags! {
    /// SPI mode `R1` response byte.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
    pub struct R1: u8 {
        /// Card is in idle state (initializing).
        const IN_IDLE_STATE        = 1 << 0;
        /// Erase sequence was cleared before executing.
        const ERASE_RESET          = 1 << 1;
        /// Illegal command code.
        const ILLEGAL_COMMAND      = 1 << 2;
        /// Command CRC check failed.
        const CRC_ERROR            = 1 << 3;
        /// Error in erase command sequence.
        const ERASE_SEQUENCE_ERROR = 1 << 4;
        /// Misaligned address.
        const ADDRESS_ERROR        = 1 << 5;
        /// Command argument out of range.
        const PARAMETER_ERROR      = 1 << 6;
    }
}

impl R1 {
    /// Returns `true` if any error bit (any bit other than `IN_IDLE_STATE`) is set.
    #[must_use]
    pub const fn has_errors(self) -> bool {
        (self.bits() & !Self::IN_IDLE_STATE.bits()) != 0
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for R1 {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "R1({=u8:#04x})", self.bits());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_crc7_spec_vectors() {
        assert_eq!(command_crc7(&[0x40, 0x00, 0x00, 0x00, 0x00]), 0x95); // CMD0
        assert_eq!(command_crc7(&[0x48, 0x00, 0x00, 0x01, 0xAA]), 0x87); // CMD8
        assert_eq!(command_crc7(&[0x51, 0x00, 0x00, 0x00, 0x00]), 0x55); // CMD17
        assert_eq!(command_crc7(&[0x41, 0x00, 0x00, 0x00, 0x00]), 0xF9); // CMD1
    }

    #[test]
    fn parse_csd_v2_valid_and_rejected() {
        // 32 GiB SDHC: C_SIZE = 65535 -> 65536 * 512 KiB
        let mut raw = [0u8; 16];
        raw[0] = 0x40;
        raw[8] = 0xFF;
        raw[9] = 0xFF;
        assert_eq!(parse_csd_v2_blocks(&raw), Some(65_536 * 1024));

        // Reject CSDv1 (0), CSDv3 (2), and reserved (3).
        for bad in [0x00, 0x80, 0xC0] {
            let mut r = [0u8; 16];
            r[0] = bad;
            assert_eq!(parse_csd_v2_blocks(&r), None);
        }
    }
}
