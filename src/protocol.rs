//! SD card SPI protocol constants, commands, responses, and tokens.

use bitflags::bitflags;

/// Standard SD block (sector) size in bytes.
pub const BLOCK_SIZE: usize = 512;

/// Idle / dummy byte transmitted on MOSI when clocking data out of the card.
pub(crate) const DUMMY_BYTE: u8 = 0xFF;

/// Start block token for `CMD9`, `CMD10`, `CMD17`, `CMD18`, and `CMD24`.
pub(crate) const DATA_START_TOKEN: u8 = 0xFE;

/// Start block token for each block in `CMD25` (multiple block write).
pub(crate) const MULTI_WRITE_START_TOKEN: u8 = 0xFC;

/// Stop transmission token terminating a `CMD25` (multiple block write).
pub(crate) const MULTI_WRITE_STOP_TOKEN: u8 = 0xFD;

/// `CMD8` voltage supplied field: 2.7–3.6 V.
pub(crate) const CMD8_VHS_2V7_3V6: u32 = 0x0000_0100;

/// Expected low nibble echoed in `CMD8` `R7[2]` for 2.7–3.6 V.
pub(crate) const CMD8_VHS_ECHO: u8 = (CMD8_VHS_2V7_3V6 >> 8) as u8;

/// `CMD8` recommended check pattern.
pub(crate) const CMD8_CHECK_PATTERN: u32 = 0x0000_00AA;

/// Expected check pattern byte echoed in `CMD8` `R7[3]`.
pub(crate) const CMD8_CHECK_PATTERN_BYTE: u8 = CMD8_CHECK_PATTERN as u8;

/// `ACMD41` Host Capacity Support (HCS) bit indicating SDHC/SDXC support.
pub(crate) const ACMD41_HCS: u32 = 0x4000_0000;

/// Maximum number of response delay bytes (`N_CR`) polled after sending a command or write payload.
pub(crate) const NCR_MAX_BYTES: usize = 16;

/// Maximum block count supported by `ACMD23` (23-bit field).
pub(crate) const ACMD23_MAX_BLOCKS: usize = 0x007F_FFFF;

/// `OCR` power-up status bit (busy): `1` when power-up is complete.
pub(crate) const OCR_POWER_UP_STATUS: u32 = 1 << 31;

/// `OCR` Card Capacity Status (CCS): `1` = SDHC/SDXC (block-addressed), `0` = SDSC.
pub(crate) const OCR_CCS: u32 = 1 << 30;

/// Bit mask selecting the significant bits of a write data response token.
pub(crate) const DATA_RESP_MASK: u8 = 0x1F;
/// Data accepted (`xxx0_0101`).
pub(crate) const DATA_RESP_ACCEPTED: u8 = 0x05;
/// Data rejected due to CRC error (`xxx0_1011`).
pub(crate) const DATA_RESP_CRC_ERROR: u8 = 0x0B;
/// Data rejected due to write error (`xxx0_1101`).
pub(crate) const DATA_RESP_WRITE_ERROR: u8 = 0x0D;

/// SD commands used in SPI mode.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) enum Command {
    /// `CMD0`: Reset all cards to idle state.
    GoIdleState = 0,
    /// `CMD8`: Send SD Memory Card interface condition (voltage + check pattern).
    SendIfCond = 8,
    /// `CMD9`: Read Card-Specific Data (CSD) register.
    SendCsd = 9,
    /// `CMD10`: Read Card Identification (CID) register.
    SendCid = 10,
    /// `CMD12`: Force the card to stop transmission during a multi-block transfer.
    StopTransmission = 12,
    /// `CMD13`: Read the card's 16-bit status register (R2 response).
    SendStatus = 13,
    /// `CMD16`: Set block length (in bytes) for SDSC cards.
    SetBlocklen = 16,
    /// `CMD17`: Read a single block.
    ReadSingleBlock = 17,
    /// `CMD18`: Read multiple blocks until `CMD12`.
    ReadMultipleBlock = 18,
    /// `ACMD23`: Set number of write blocks to be pre-erased before `CMD25`.
    SetWrBlkEraseCount = 23,
    /// `CMD24`: Write a single block.
    WriteBlock = 24,
    /// `CMD25`: Write multiple blocks until `MULTI_WRITE_STOP_TOKEN` (or `CMD12` on error).
    WriteMultipleBlock = 25,
    /// `ACMD41`: Send host capacity support and start card initialization.
    SdSendOpCond = 41,
    /// `CMD55`: Indicate that the next command is an application-specific command (`ACMD`).
    AppCmd = 55,
    /// `CMD58`: Read the OCR register (R3 response).
    ReadOcr = 58,
    /// `CMD59`: Turn CRC checking on (`1`) or off (`0`).
    CrcOnOff = 59,
}

impl Command {
    /// Returns the first transmitted wire byte (`0x40 | index`).
    #[must_use]
    pub(crate) const fn start_byte(self) -> u8 {
        0x40 | (self as u8)
    }
}

#[cfg(feature = "defmt")]
macro_rules! impl_defmt_bitflags {
    ($ty:ident, $header:literal, [ $( ($flag:ident, $first_lbl:literal, $rest_lbl:literal) ),+ $(,)? ]) => {
        impl defmt::Format for $ty {
            fn format(&self, fmt: defmt::Formatter) {
                let bits = self.bits();
                defmt::write!(fmt, $header, bits);
                let mut first = true;
                $(
                    if self.contains(Self::$flag) {
                        if first {
                            defmt::write!(fmt, $first_lbl);
                            first = false;
                        } else {
                            defmt::write!(fmt, $rest_lbl);
                        }
                    }
                )+
                let _ = first;
                defmt::write!(fmt, ")");
            }
        }
    };
}

bitflags! {
    /// SPI mode `R1` response byte.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
    pub struct R1: u8 {
        /// The card is in the idle state and running the initialization process.
        const IN_IDLE_STATE        = 1 << 0;
        /// An erase sequence was cleared before executing.
        const ERASE_RESET          = 1 << 1;
        /// An illegal command code was detected.
        const ILLEGAL_COMMAND      = 1 << 2;
        /// The CRC check of the last command failed.
        const CRC_ERROR            = 1 << 3;
        /// An error occurred in the sequence of erase commands.
        const ERASE_SEQUENCE_ERROR = 1 << 4;
        /// A misaligned address was used in the command.
        const ADDRESS_ERROR        = 1 << 5;
        /// The command's argument was outside the allowed range.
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
impl_defmt_bitflags!(
    R1,
    "R1({=u8:#04x}",
    [
        (IN_IDLE_STATE, ": IDLE", " | IDLE"),
        (ERASE_RESET, ": ERASE_RESET", " | ERASE_RESET"),
        (ILLEGAL_COMMAND, ": ILLEGAL", " | ILLEGAL"),
        (CRC_ERROR, ": CRC", " | CRC"),
        (ERASE_SEQUENCE_ERROR, ": ERASE_SEQ", " | ERASE_SEQ"),
        (ADDRESS_ERROR, ": ADDR", " | ADDR"),
        (PARAMETER_ERROR, ": PARAM", " | PARAM"),
    ]
);

bitflags! {
    /// Second status byte of the `R2` response returned by `CMD13` (`SEND_STATUS`).
    ///
    /// Matches SD Physical Layer Spec Table 7-6.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
    pub struct R2Status: u8 {
        /// The card is locked by the host.
        const CARD_IS_LOCKED  = 1 << 0;
        /// Write-protect erase skip or lock/unlock command failed.
        const WP_ERASE_SKIP   = 1 << 1;
        /// Generic or unknown card error.
        const ERROR           = 1 << 2;
        /// Internal card controller error.
        const CC_ERROR        = 1 << 3;
        /// Card internal ECC failed to correct the data.
        const CARD_ECC_FAILED = 1 << 4;
        /// Attempted to write to a write-protected block.
        const WP_VIOLATION    = 1 << 5;
        /// Invalid selection of erase groups/blocks.
        const ERASE_PARAM     = 1 << 6;
        /// Argument was out of range or CSD overwrite attempted.
        const OUT_OF_RANGE    = 1 << 7;
    }
}

#[cfg(feature = "defmt")]
impl_defmt_bitflags!(
    R2Status,
    "R2Status({=u8:#04x}",
    [
        (CARD_IS_LOCKED, ": LOCKED", " | LOCKED"),
        (WP_ERASE_SKIP, ": WP_ERASE_SKIP", " | WP_ERASE_SKIP"),
        (ERROR, ": ERR", " | ERR"),
        (CC_ERROR, ": CC_ERR", " | CC_ERR"),
        (CARD_ECC_FAILED, ": ECC", " | ECC"),
        (WP_VIOLATION, ": WP_VIOLATION", " | WP_VIOLATION"),
        (ERASE_PARAM, ": ERASE_PARAM", " | ERASE_PARAM"),
        (OUT_OF_RANGE, ": OOR", " | OOR"),
    ]
);

bitflags! {
    /// Data error token received instead of `DATA_START_TOKEN` during a read.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
    pub struct DataErrorToken: u8 {
        /// Unspecified error.
        const ERROR           = 1 << 0;
        /// Internal card controller error.
        const CC_ERROR        = 1 << 1;
        /// Card ECC failed.
        const CARD_ECC_FAILED = 1 << 2;
        /// Argument was out of range.
        const OUT_OF_RANGE    = 1 << 3;
    }
}

#[cfg(feature = "defmt")]
impl_defmt_bitflags!(
    DataErrorToken,
    "DataErrorToken({=u8:#04x}",
    [
        (ERROR, ": ERR", " | ERR"),
        (CC_ERROR, ": CC_ERR", " | CC_ERR"),
        (CARD_ECC_FAILED, ": ECC", " | ECC"),
        (OUT_OF_RANGE, ": OOR", " | OOR"),
    ]
);
