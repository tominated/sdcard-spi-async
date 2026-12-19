#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

//! Idiomatic `no_std`, no-alloc, async SPI SD card block driver.
//!
//! Built on [`SpiBus<u8>`](embedded_hal_async::spi::SpiBus),
//! [`OutputPin`](embedded_hal::digital::OutputPin), and
//! [`DelayNs`](embedded_hal_async::delay::DelayNs), and implements
//! [`BlockDevice<512>`](block_device_driver::BlockDevice) with [`aligned::A1`] alignment for
//! direct use with filesystems such as `exfat-slim` and `embedded-fatfs`.
//!
//! # RP2350 (`embassy-rp`) quick start
//!
//! ```ignore
//! use embassy_rp::bind_interrupts;
//! use embassy_rp::gpio::{Level, Output};
//! use embassy_rp::peripherals::{DMA_CH0, DMA_CH1};
//! use embassy_rp::spi::{Config as SpiConfig, Spi};
//! use embassy_time::Delay;
//! use exfat_slim::asynchronous::file_system::FileSystem;
//! use sdcard_spi_async::SdCard;
//!
//! bind_interrupts!(struct Irqs {
//!     DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>,
//!                  embassy_rp::dma::InterruptHandler<DMA_CH1>;
//! });
//!
//! // Reborrow SCK/MOSI/MISO so they can be driven low after dropping `Spi` for hard power-off.
//! let mut sck = p.PIN_18;
//! let mut mosi = p.PIN_19;
//! let mut miso = p.PIN_16;
//!
//! // 1. Start SPI at <= 400 kHz for SD initialization.
//! let mut spi_cfg = SpiConfig::default();
//! spi_cfg.frequency = 400_000;
//! let spi = Spi::new(
//!     p.SPI0,
//!     sck.reborrow(),
//!     mosi.reborrow(),
//!     miso.reborrow(),
//!     p.DMA_CH0,
//!     p.DMA_CH1,
//!     Irqs,
//!     spi_cfg,
//! );
//! let cs = Output::new(p.PIN_17, Level::High);
//!
//! let mut card = SdCard::new(spi, cs, Delay);
//! let _info = card.init().await?;
//!
//! // 2. Raise clock speed after init (up to 25 MHz for standard SPI mode).
//! card.spi_mut().set_frequency(25_000_000);
//!
//! // 3. Mount directly (if unpartitioned) or through a thin MBR offset wrapper.
//! let mut fs: FileSystem<_, 512, 4> = FileSystem::new(card);
//! fs.write("/hello.txt", b"hello from RP2350").await?;
//!
//! // 4. Safe hard power-down: flush FS -> deinit card -> drop Spi -> drive all SPI pins LOW.
//! //    (On embassy-rp, dropping `Spi` leaves PL022 enabled and MOSI driven HIGH.)
//! let mut card = fs.unmount().await;
//! card.deinit().await?;
//! let (spi, mut cs, _delay) = card.into_parts();
//! drop(spi);
//! let _sck_low = Output::new(sck, Level::Low);
//! let _mosi_low = Output::new(mosi, Level::Low);
//! let _miso_low = Output::new(miso, Level::Low);
//! cs.set_low();
//! // Keep the low outputs alive while VCC is gated off (or enable RP2350 pad isolation).
//! ```

mod card;
mod config;
mod crc;
mod error;
mod fmt;
mod protocol;
mod registers;

pub use card::SdCard;
pub use config::Config;
pub use error::Error;
pub use protocol::{BLOCK_SIZE, DataErrorToken, R1};
pub use registers::{CardInfo, CardType, Cid, Csd};
