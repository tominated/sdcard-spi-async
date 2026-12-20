#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

//! Simple `no_std`, no-alloc, async SPI **SDHC/SDXC** card driver.
//!
//! Built on [`SpiBus<u8>`](embedded_hal_async::spi::SpiBus),
//! [`OutputPin`](embedded_hal::digital::OutputPin), and
//! [`DelayNs`](embedded_hal_async::delay::DelayNs), and implements
//! [`BlockDevice<512>`](block_device_driver::BlockDevice) with [`aligned::A1`] alignment for
//! use with filesystems like `exfat-slim`.
//!
//! # RP2350 (`embassy-rp`) quick start
//!
//! ```ignore
//! use embassy_rp::bind_interrupts;
//! use embassy_rp::gpio::{Input, Level, Output, Pull};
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
//! // Reborrow SCK/MOSI/MISO so they can be parked safely after dropping `Spi`.
//! let mut sck = p.PIN_18;
//! let mut mosi = p.PIN_19;
//! let mut miso = p.PIN_16;
//!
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
//! card.init().await.unwrap();
//! card.spi_mut().set_frequency(25_000_000);
//!
//! // Note: `exfat-slim` 0.7 requires Rust 1.89+.
//! let mut fs: FileSystem<_, 512, 4> = FileSystem::new(card);
//! fs.write("/hello.txt", b"hello from RP2350").await.unwrap();
//!
//! // Hard power-down: unmount -> deinit -> drop Spi -> park pins low/pulldown and keep alive.
//! let mut card = fs.unmount().await;
//! card.deinit().await.unwrap();
//! let (spi, mut cs, _delay) = card.into_parts();
//! drop(spi);
//! cs.set_low();
//! let _sck_low = Output::new(sck, Level::Low);
//! let _mosi_low = Output::new(mosi, Level::Low);
//! let _miso_pd = Input::new(miso, Pull::Down);
//! ```

mod card;
mod error;
mod fmt;
mod protocol;

pub use card::SdCard;
pub use error::Error;
pub use protocol::{BLOCK_SIZE, R1};
