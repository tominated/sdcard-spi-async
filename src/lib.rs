#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

//! Idiomatic `no_std`, no-alloc, async SPI SD card block driver.
//!
//! Built on [`embedded_hal_async::spi::SpiBus`], [`embedded_hal::digital::OutputPin`], and
//! [`embedded_hal_async::delay::DelayNs`], and implements
//! [`block_device_driver::BlockDevice<512>`] with [`aligned::A1`] alignment for direct use with
//! filesystems such as `exfat-slim` and `embedded-fatfs`.
//!
//! # RP2350 (`embassy-rp`) quick start
//!
//! ```ignore
//! use embassy_rp::gpio::{Level, Output};
//! use embassy_rp::spi::{Config as SpiConfig, Spi};
//! use embassy_time::Delay;
//! use exfat_slim::asynchronous::file_system::FileSystem;
//! use sdcard_spi_async::SdCard;
//!
//! // 1. Start SPI at <= 400 kHz for SD initialization.
//! let mut spi_cfg = SpiConfig::default();
//! spi_cfg.frequency = 400_000;
//! let spi = Spi::new(p.SPI0, p.PIN_18, p.PIN_19, p.PIN_16, p.DMA_CH0, p.DMA_CH1, spi_cfg);
//! let cs = Output::new(p.PIN_17, Level::High);
//!
//! let mut card = SdCard::new(spi, cs, Delay);
//! let info = card.init().await?;
//!
//! // 2. Raise clock speed after init (up to 25 MHz for standard SPI mode).
//! card.spi_mut().set_frequency(25_000_000);
//!
//! // 3. Mount directly (if unpartitioned) or through a thin MBR offset wrapper.
//! let mut fs: FileSystem<_, 512, 4> = FileSystem::new(card);
//! fs.write("/hello.txt", b"hello from RP2350").await?;
//!
//! // 4. Safe hard power-down: flush FS -> flush/deinit card -> drive pins low -> cut VCC.
//! let mut card = fs.unmount().await?;
//! card.deinit().await?;
//! let (spi, mut cs, _delay) = card.into_parts();
//! drop(spi);
//! cs.set_low();
//! // Now safe to disable the SD card load switch / MOSFET.
//! ```

mod card;
mod config;
mod crc;
mod error;
mod fmt;
mod protocol;
mod registers;

use aligned::Aligned;
use block_device_driver::BlockDevice;
use embedded_hal::digital::OutputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiBus;

pub use card::SdCard;
pub use config::Config;
pub use error::Error;
pub use protocol::{BLOCK_SIZE, DataErrorToken, Ocr, R1};
pub use registers::{CardInfo, CardType, Cid, Csd};

impl<SPI, CS, D> BlockDevice<BLOCK_SIZE> for SdCard<SPI, CS, D>
where
    SPI: SpiBus<u8>,
    CS: OutputPin,
    D: DelayNs,
{
    type Error = Error<SPI::Error, CS::Error>;
    type Align = aligned::A1;

    async fn read(
        &mut self,
        block_address: u32,
        data: &mut [Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        self.read_blocks_generic(block_address, data).await
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        self.write_blocks_generic(block_address, data).await
    }

    async fn size(&mut self) -> Result<u64, Self::Error> {
        self.size_bytes().ok_or(Error::NotInitialized)
    }
}
