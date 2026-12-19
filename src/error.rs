//! Error types for SPI SD card operations.

use crate::protocol::{DataErrorToken, R1, R2Status};

/// Error returned by [`SdCard`](crate::SdCard) operations.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<SpiE, CsE> {
    /// Underlying SPI bus error.
    #[error("SPI bus error: {0:?}")]
    Spi(SpiE),

    /// Chip-select output pin error.
    #[error("CS pin error: {0:?}")]
    Cs(CsE),

    /// Operation required an initialized card, but `init()` has not succeeded (or `deinit()` was called,
    /// or a previous in-flight transfer was cancelled).
    #[error("SD card is not initialized")]
    NotInitialized,

    /// Timed out waiting for card initialization, data token, or busy release.
    #[error("operation timed out")]
    Timeout,

    /// Card did not respond within the allowed `N_CR` byte window.
    #[error("no response from SD card")]
    NoResponse,

    /// Received an unexpected byte or token from the card.
    #[error("unexpected response byte: {0:#04x}")]
    UnexpectedResponse(u8),

    /// Card returned an `R1` response with error bits (or unexpected `IN_IDLE_STATE` after init) set.
    #[error("command error: {0:?}")]
    CommandError(R1),

    /// Card is not supported (e.g., MMC or invalid response to `ACMD41`).
    #[error("unsupported card type")]
    UnsupportedCard,

    /// `CMD8` echoed an unsupported voltage range.
    #[error("card voltage mismatch during CMD8")]
    VoltageMismatch,

    /// `CMD8` echoed an unexpected check pattern.
    #[error("CMD8 check pattern mismatch")]
    CheckPatternMismatch,

    /// Data block CRC16 check failed on read.
    #[error("CRC16 mismatch: expected {expected:#06x}, got {actual:#06x}")]
    CrcMismatch {
        /// CRC16 received from the card.
        expected: u16,
        /// CRC16 computed over the received block.
        actual: u16,
    },

    /// Card returned a data error token instead of a start block token during read.
    #[error("data error token: {0:?}")]
    DataError(DataErrorToken),

    /// Card rejected a written block due to a CRC error.
    #[error("write rejected due to CRC error")]
    WriteCrcError,

    /// Card rejected a written block due to a write error.
    #[error("write rejected by card")]
    WriteRejected,

    /// `CMD13` (`SEND_STATUS`) reported an error after a write operation.
    #[error("post-write status error: r1={r1:?}, status={status:?}")]
    WriteStatusError {
        /// `R1` byte of the `R2` status response.
        r1: R1,
        /// Second byte of the `R2` status response.
        status: R2Status,
    },

    /// CSD register had an unsupported version or invalid fields.
    #[error("invalid or unsupported CSD register")]
    InvalidCsd,

    /// Requested block range exceeds the card's reported capacity (or overflows `u32`).
    #[error("block address out of range")]
    AddressOutOfRange,
}
