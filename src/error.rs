//! Error types for SPI SDHC/SDXC card operations.

use crate::protocol::R1;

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

    /// Card is not initialized (call `init()` first).
    #[error("SD card is not initialized")]
    NotInitialized,

    /// Timed out waiting for card initialization, data token, or busy release.
    #[error("operation timed out")]
    Timeout,

    /// Card did not respond within the allowed byte window.
    #[error("no response from SD card")]
    NoResponse,

    /// Received an unexpected byte or token from the card.
    #[error("unexpected response byte: {0:#04x}")]
    UnexpectedResponse(u8),

    /// Card returned an `R1` response with error bits (or unexpected `IN_IDLE_STATE` after init).
    #[error("command error: {0:?}")]
    CommandError(R1),

    /// Only SDv2+ SDHC/SDXC block-addressed cards are supported.
    #[error("unsupported card type (SDHC/SDXC required)")]
    UnsupportedCard,

    /// `CMD8` echoed an unsupported voltage range.
    #[error("card voltage mismatch during CMD8")]
    VoltageMismatch,

    /// `CMD8` echoed an unexpected check pattern.
    #[error("CMD8 check pattern mismatch")]
    CheckPatternMismatch,

    /// Card rejected a written block due to a CRC error.
    #[error("write rejected due to CRC error")]
    WriteCrcError,

    /// Card rejected a written block due to a write error.
    #[error("write rejected by card")]
    WriteRejected,

    /// CSD register was not a valid CSD Version 2.0 (SDHC/SDXC) register.
    #[error("invalid or unsupported CSD register")]
    InvalidCsd,

    /// Requested block range exceeds the card's reported capacity (or overflows `u32`).
    #[error("block address out of range")]
    AddressOutOfRange,
}
