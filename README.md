# sdcard-spi-async

An idiomatic `#![no_std]`, no-alloc, `#![forbid(unsafe_code)]` async SPI SD card block driver for embedded Rust, targeting `embassy-rp` (RP2350) and any `embedded-hal-async` 1.0 platform.

Implements `block_device_driver::BlockDevice<512>` (`0.2.0`) with `aligned::A1` alignment for direct use with `exfat-slim` (`0.7.0`), `embedded-fatfs`, and other async embedded filesystems.

> **MSRV:** This crate targets Rust `1.88+`. Note that `exfat-slim` `0.7.0` requires Rust `1.89+`.

## Features

- **100% SD-spec SPI framing:** Owns `SpiBus<u8>` + `OutputPin` (CS) + `DelayNs` for clean CS-high power-on clocks, `N_wr >= 1` dummy byte before write tokens, `N_br` after stop token, write response token polling, CS held low across command → dynamic poll → DMA payload → CRC, and trailing clocks after CS high.
- **Card support:** SDv1, SDv2+ SDSC (byte-addressed with `CMD16`), and SDHC/SDXC (block-addressed). Parses CSD (v1/v2/v3) and CID registers.
- **Single & multi-block transfers:** `CMD17`/`CMD24` for single blocks; `CMD18` (+ `CMD12`, tolerating end-of-card prefetch flags) and `CMD25` (with optional `ACMD23` pre-erase, `0xFD` stop token, and busy-aware `CMD12` abort on block-boundary write rejections) for multi-block transfers.
- **Integrity options:** Always transmits valid CRC7 on commands; optional CRC16 verification (`CMD59`) and post-write `CMD13` status check (`R2Status`).
- **Async-friendly & cancellation safe:** Time-based timeouts with tiered async yielding via `DelayNs`. Dropping an in-flight future (even during flush/teardown) or encountering a desynchronizing bus/framing error raises CS (if still owned) and marks the card uninitialized so subsequent calls fail safely with `Error::NotInitialized` until `init()` is called again.
- **Safe hard power-down:** Runtime lifecycle state with `flush()`, `deinit()`, `mark_uninitialized()`, and `into_parts()`.
- **Optional logging:** `defmt` and `log` Cargo features (off by default).

## Usage on RP2350 (`embassy-rp`) with `exfat-slim`

Most off-the-shelf SD cards formatted on a desktop OS have an MBR partition table at sector `0`, while `exfat-slim` expects sector `0` to be the exFAT boot sector. Because this crate stays focused on raw whole-card block I/O, you can wrap it in a thin offset adapter using `mbr-nostd`:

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

impl<D: BlockDevice<BLOCK_SIZE>> PartitionDevice<D> {
    fn translate(&self, block_address: u32, len: usize) -> u32 {
        let end = u64::from(block_address)
            .checked_add(len as u64)
            .expect("block range overflow");
        assert!(end <= u64::from(self.num_sectors));
        self.start_lba
            .checked_add(block_address)
            .expect("partition LBA overflow")
    }
}

impl<D: BlockDevice<BLOCK_SIZE>> BlockDevice<BLOCK_SIZE> for PartitionDevice<D> {
    type Error = D::Error;
    type Align = D::Align;

    async fn read(
        &mut self,
        block_address: u32,
        data: &mut [Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        let lba = self.translate(block_address, data.len());
        self.inner.read(lba, data).await
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        let lba = self.translate(block_address, data.len());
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
    // 1. Start SPI at <= 400 kHz, reborrowing pins so they can be parked after `drop(spi)`.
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
    let _info = card.init().await.unwrap();

    // 2. Increase SPI frequency up to 25 MHz.
    card.spi_mut().set_frequency(25_000_000);

    // 3. Read MBR sector 0 to locate the first non-empty partition.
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

    // 5. Safe hard power-down sequence:
    //    `unmount()` flushes the filesystem cache and returns the device directly.
    let part = fs.unmount().await;
    let mut card = part.inner;
    card.deinit().await.unwrap();
    let (spi, mut cs, _delay) = card.into_parts();
    drop(spi);
    cs.set_low();

    // Important on embassy-rp:
    // - `Spi` does not store its GPIO pins and has no `Drop` impl, so `drop(spi)` leaves PL022
    //   enabled with MOSI still driven HIGH (3.3 V), back-powering the card through its ESD diodes.
    // - Dropping `Output`/`Input`/`Flex` resets `pad_ctrl` (clearing `ISO`/`PDE`), so you MUST
    //   keep these pin handles alive while VCC is gated off.
    let _sck_low = Output::new(sck, Level::Low);
    let _mosi_low = Output::new(mosi, Level::Low);
    let _miso_pd = Input::new(miso, Pull::Down);

    // Cut SD card VCC now (and keep `cs`, `_sck_low`, `_mosi_low`, `_miso_pd` alive while off).
    // Ensure any external pull-ups are on the switched SD rail.
}
```

## License

Licensed under either of Apache License, Version 2.0 or MIT license at your option.
