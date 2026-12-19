//! SD card SPI protocol constants, commands, responses, and tokens.

use bitflags::bitflags;

/// Standard SD block (sector) size in bytes.
pub const BLOCK_SIZE: usize = 512;

/// Idle / dummy byte transmitted on MOSI when clocking data out of the card.
pub const DUMMY_BYTE: u8 = 0xFF;

/// Start block token for `CMD9`, `CMD10`, `CMD17`, `CMD18`, and `CMD24`.
pub const DATA_START_TOKEN: u8 = 0xFE;

/// Start block token for each block in `CMD25` (multiple block write).
pub const MULTI_WRITE_START_TOKEN: u8 = 0xFC;

/// Stop transmission token terminating a `CMD25` (multiple block write).
pub const MULTI_WRITE_STOP_TOKEN: u8 = 0xFD;

/// `CMD8` voltage supplied field: 2.7–3.6 V.
pub const CMD8_VHS_2V7_3V6: u32 = 0x0000_0100;

/// `CMD8` recommended check pattern.
pub const CMD8_CHECK_PATTERN: u32 = 0x0000_00AA;

/// `ACMD41` Host Capacity Support (HCS) bit indicating SDHC/SDXC support.
pub const ACMD41_HCS: u32 = 0x4000_0000;

/// Maximum number of response delay bytes (N_CR) polled after sending a command.
pub const NCR_MAX_BYTES: usize = 16;

/// SD commands used in SPI mode.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Command {
    /// `CMD0`: Reset all cards to idle state.
    GoIdleState = 0,
    /// `CMD8`: Send SD Memory Card interface condition (voltage + check pattern).
    SendIfCond = 8,
    /// `CMD9`: Read Card-Specific Data (CSD) register.
    SendCsd = 9,
    /// `CMD10`: Read Card Identification (CID) register.
    SendCid = 10,
    /// `CMD12`: Force the card to stop transmission during a multi-block read.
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
    /// `CMD25`: Write multiple blocks until `MULTI_WRITE_STOP_TOKEN`.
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
    pub const fn start_byte(self) -> u8 {
        0x40 | (self as u8)
    }
}

bitflags! {
    /// SPI mode `R1` response byte.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct R1: u8 {
        /// The card is in the idle state and running the initialization process.
        const IN_IDLE_STATE       = 1 << 0;
        /// An erase sequence was cleared before executing.
        const ERASE_RESET         = 1 << 1;
        /// An illegal command code was detected.
        const ILLEGAL_COMMAND     = 1 << 2;
        /// The CRC check of the last command failed.
        const CRC_ERROR           = 1 << 3;
        /// An error occurred in the sequence of erase commands.
        const ERASE_SEQUENCE_ERROR = 1 << 4;
        /// A misaligned address was used in the command.
        const ADDRESS_ERROR       = 1 << 5;
        /// The command's argument was outside the allowed range.
        const PARAMETER_ERROR     = 1 << 6;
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
        defmt::write!(fmt, "R1({:#04x})", self.bits());
    }
}

bitflags! {
    /// SD card Operation Conditions Register (`OCR`), returned in the `R3` response to `CMD58`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct Ocr: u32 {
        /// 2.7–2.8 V supported.
        const VDD_27_28           = 1 << 15;
        /// 2.8–2.9 V supported.
        const VDD_28_29           = 1 << 16;
        /// 2.9–3.0 V supported.
        const VDD_29_30           = 1 << 17;
        /// 3.0–3.1 V supported.
        const VDD_30_31           = 1 << 18;
        /// 3.1–3.2 V supported.
        const VDD_31_32           = 1 << 19;
        /// 3.2–3.3 V supported.
        const VDD_32_33           = 1 << 20;
        /// 3.3–3.4 V supported.
        const VDD_33_34           = 1 << 21;
        /// 3.4–3.5 V supported.
        const VDD_34_35           = 1 << 22;
        /// 3.5–3.6 V supported.
        const VDD_35_36           = 1 << 23;
        /// Card Capacity Status (CCS): `1` = SDHC/SDXC (block-addressed), `0` = SDSC (byte-addressed).
        const CARD_CAPACITY_STATUS = 1 << 30;
        /// Card power-up status bit (busy): `1` when power-up is complete.
        const POWER_UP_STATUS     = 1 << 31;
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Ocr {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "Ocr({:#010x})", self.bits());
    }
}

bitflags! {
    /// Data error token received instead of `DATA_START_TOKEN` during a read.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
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
impl defmt::Format for DataErrorToken {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "DataErrorToken({:#04x})", self.bits());
    }
}

/// Data response token returned by the card immediately after a write block and CRC16.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataResponseToken {
    /// Data accepted (`xxx0_0101`).
    Accepted,
    /// Data rejected due to a CRC error (`xxx0_1011`).
    CrcError,
    /// Data rejected due to a write error (`xxx0_1101`).
    WriteError,
    /// Unrecognized token byte.
    Unknown(u8),
}

impl DataResponseToken {
    /// Decodes a raw data response byte according to the SD SPI specification.
    #[must_use]
    pub const fn from_byte(byte: u8) -> Self {
        match byte & 0x1F {
            0x05 => Self::Accepted,
            0x0B => Self::CrcError,
            0x0D => Self::WriteError,
            _ => Self::Unknown(byte),
        }
    }
}
