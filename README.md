# sdcard-spi-async

A slim, readable `#![no_std]`, no-alloc, `#![forbid(unsafe_code)]` async SPI **SDHC/SDXC** block driver for embedded Rust, targeting `embassy-rp` (RP2350) and `embedded-hal-async` 1.0.

Implements `block_device_driver::BlockDevice<512>` (`0.2.0`) with `aligned::A1` alignment for use with `exfat-slim` (`0.7.0`) and other async embedded filesystems.

> **MSRV:** Rust `1.88+` (`exfat-slim` `0.7.0` requires Rust `1.89+`).

## Design

Intentionally small and easy to read end-to-end:
- **SDHC/SDXC only:** Block-addressed SDv2+ cards (rejects SDv1, SDSC, and MMC with `Error::UnsupportedCard`).
- **Single-block `CMD17`/`CMD24`:** `BlockDevice::read`/`write` simply loop over single-block commands — no `CMD18`/`CMD25`/`CMD12` multi-block state machine.
- **Proper SPI framing:** CS-high power-on clocks (80 clocks), `N_wr >= 1` dummy byte before write tokens, valid CRC7 on commands, `transfer_in_place` with `0xFF` on reads, `flush()` before/after CS transitions, and 8 trailing clocks after CS high.
- **No-alloc, fixed timeouts:** `1 s` init, `200 ms` read, `500 ms` write, with async yielding via `DelayNs`.
- **Power-down ready:** `flush()`, `deinit()`, `mark_uninitialized()`, and `into_parts()`.
- **Optional `defmt` feature** (off by default).

## Usage on RP2350 (`embassy-rp`) with `exfat-slim`

Desktop-formatted SD cards usually have an MBR at sector `0`, while `exfat-slim` expects the exFAT boot sector at sector `0`. Wrap `SdCard` in a thin offset adapter using `mbr-nostd`:

```rust
use aligned::{A1, Aligned};
use block_device_driver::BlockDevice;
use embassy_rp::bind_interrupts;
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIN_16, PIN_17, PIN_18, PIN_19, SPI0};
use embassy_rp::spi::{Config as SpiConfig, Spi};
use embassy_rp::Peri;
use embassy_time::Delay;
use exfat_slim::asynchronous::file_system::FileSystem;
use mbr_nostd::{MasterBootRecord, PartitionTable};
use sdcard_spi_async::{BLOCK_SIZE, SdCard};

bind_interrupts!(struct Irqs {
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>,
                 embassy_rp::dma::InterruptHandler<DMA_CH1>;
});

#[derive(Debug)]
struct PartitionDevice<D> {
    inner: D,
    start_lba: u32,
    num_sectors: u32,
}

impl<D: BlockDevice<BLOCK_SIZE>> BlockDevice<BLOCK_SIZE> for PartitionDevice<D> {
    type Error = D::Error;
    type Align = D::Align;

    async fn read(
        &mut self,
        block_address: u32,
        data: &mut [Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        let end = u64::from(block_address).checked_add(data.len() as u64).unwrap();
        assert!(end <= u64::from(self.num_sectors));
        let lba = self.start_lba.checked_add(block_address).unwrap();
        self.inner.read(lba, data).await
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        let end = u64::from(block_address).checked_add(data.len() as u64).unwrap();
        assert!(end <= u64::from(self.num_sectors));
        let lba = self.start_lba.checked_add(block_address).unwrap();
        self.inner.write(lba, data).await
    }

    async fn size(&mut self) -> Result<u64, Self::Error> {
        Ok(u64::from(self.num_sectors) * BLOCK_SIZE as u64)
    }
}

async fn run(
    spi0: Peri<'_, SPI0>,
    mut sck: Peri<'_, PIN_18>,
    mut mosi: Peri<'_, PIN_19>,
    mut miso: Peri<'_, PIN_16>,
    cs_pin: Peri<'_, PIN_17>,
    dma_tx: Peri<'_, DMA_CH0>,
    dma_rx: Peri<'_, DMA_CH1>,
) {
    // 1. Initialize SPI at <= 400 kHz, reborrowing pins for safe power-down later.
    let mut spi_cfg = SpiConfig::default();
    spi_cfg.frequency = 400_000;
    let spi = Spi::new(
        spi0,
        sck.reborrow(),
        mosi.reborrow(),
        miso.reborrow(),
        dma_tx,
        dma_rx,
        Irqs,
        spi_cfg,
    );
    let cs = Output::new(cs_pin, Level::High);

    let mut card = SdCard::new(spi, cs, Delay);
    card.init().await.unwrap();

    // 2. Speed up SPI (up to 25 MHz).
    card.spi_mut().set_frequency(25_000_000);

    // 3. Find first non-empty MBR partition.
    let mut sector0 = [Aligned::<A1, _>([0u8; BLOCK_SIZE])];
    card.read(0, &mut sector0).await.unwrap();
    let mbr = MasterBootRecord::from_bytes(&*sector0[0]).unwrap();
    let entry = mbr
        .partition_table_entries()
        .iter()
        .find(|e| e.sector_count > 0)
        .expect("no MBR partition found");

    let part = PartitionDevice {
        inner: card,
        start_lba: entry.logical_block_address,
        num_sectors: entry.sector_count,
    };

    // 4. Mount exfat-slim (no alloc required).
    let mut fs: FileSystem<_, BLOCK_SIZE, 4> = FileSystem::new(part);
    fs.write("/log.txt", b"hello rp2350").await.unwrap();

    // 5. Safe hard power-down:
    //    On embassy-rp, dropping `Spi` leaves PL022 enabled with MOSI HIGH, and dropping
    //    `Output`/`Input`/`Flex` clears `pad_ctrl` (`ISO`/`PDE`). Keep these pins alive while off.
    let part = fs.unmount().await;
    let mut card = part.inner;
    card.deinit().await.unwrap();
    let (spi, mut cs, _delay) = card.into_parts();
    drop(spi);
    cs.set_low();
    let _sck_low = Output::new(sck, Level::Low);
    let _mosi_low = Output::new(mosi, Level::Low);
    let _miso_pd = Input::new(miso, Pull::Down);
    // Cut SD card VCC now (and keep `cs`, `_sck_low`, `_mosi_low`, `_miso_pd` alive while off).
}
```

## License

Licensed under either of Apache License, Version 2.0 or MIT license at your option.
