//! Runtime configuration for [`SdCard`](crate::SdCard).

/// Configuration options controlling timeouts, CRC checking, and write behavior.
///
/// This struct is `#[non_exhaustive]`; modify fields from [`Config::new()`] or
/// [`Config::default()`]:
///
/// ```
/// use sdcard_spi_async::Config;
///
/// let mut cfg = Config::new();
/// cfg.enable_crc = true;
/// ```
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Timeout for card initialization (`ACMD41` polling), in milliseconds.
    pub init_timeout_ms: u32,
    /// Timeout waiting for a data start token during reads, in milliseconds.
    pub read_timeout_ms: u32,
    /// Timeout waiting for the card to exit busy state (programming/flush), in milliseconds.
    pub write_timeout_ms: u32,
    /// Enables CRC16 checking on reads and writes via `CMD59(1)` during [`init()`](crate::SdCard::init).
    pub enable_crc: bool,
    /// Sends `ACMD23` (set write block erase count) before multi-block writes (`CMD25`).
    pub use_pre_erase: bool,
    /// Sends `CMD13` (`SEND_STATUS`) after writes to confirm the card committed the data cleanly.
    pub verify_write_status: bool,
}

impl Config {
    /// Returns the default configuration.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            init_timeout_ms: 1_000,
            read_timeout_ms: 200,
            write_timeout_ms: 500,
            enable_crc: false,
            use_pre_erase: true,
            verify_write_status: true,
        }
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::new()
    }
}
