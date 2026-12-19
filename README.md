# sdcard-spi-async

An idiomatic `#![no_std]`, no-alloc, `#![forbid(unsafe_code)]` async SPI SD card block driver for embedded Rust, targeting `embassy-rp` (RP2350) and any `embedded-hal-async` 1.0 platform.

Implements `block_device_driver::BlockDevice<512>` (`0.2.0`) with `aligned::A1` alignment for direct use with `exfat-slim` (`0.7.0`), `embedded-fatfs`, and other async embedded filesystems.

## Features

- **100% SD-spec SPI framing:** Owns `SpiBus<u8>` + `OutputPin` (CS) + `DelayNs` for clean CS-high power-on clocks, CS held low across command → dynamic poll → DMA payload → CRC, and trailing clocks after CS high.
- **Card support:** SDv1, SDv2+ SDSC (byte-addressed with `CMD16`), and SDHC/SDXC (block-addressed). Parses CSD (v1/v2/v3) and CID registers.
- **Single & multi-block transfers:** `CMD17`/`CMD24` for single blocks; `CMD18` (+ `CMD12`) and `CMD25` (with optional `ACMD23` pre-erase and `0xFD` stop token) for multi-block transfers.
- **Integrity options:** Always transmits valid CRC7 on commands; optional CRC16 verification (`CMD59`) and post-write `CMD13` status check.
- **Async-friendly timeouts:** Time-based timeouts with tiered async yielding via `DelayNs`.
- **Safe hard power-down:** Runtime lifecycle state with `flush()`, `deinit()`, `mark_uninitialized()`, and `into_parts()`.
- **Optional logging:** `defmt` and `log` Cargo features (off by default).

## Usage on RP2350 (`embassy-rp`) with `exfat-slim`

Most off-the-shelf SD cards formatted on a desktop OS have an MBR partition table at sector `0`, while `exfat-slim` expects sector `0` to be the exFAT boot sector. Because this crate stays focused on raw whole-card block I/O, you can wrap it in a tiny offset adapter using `mbr-nostd`:

```rust
use aligned::{A1, Aligned};
use block_device_driver::BlockDevice;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::spi::{Config as SpiConfig, Spi};
use embassy_time::Delay;
use exfat_slim::asynchronous::file_system::FileSystem;
use mbr_nostd::{MasterBootRecord, PartitionTable};
use sdcard_spi_async::{BLOCK_SIZE, SdCard};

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
        self.inner.read(self.start_lba + block_address, data).await
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        self.inner.write(self.start_lba + block_address, data).await
    }

    async fn size(&mut self) -> Result<u64, Self::Error> {
        Ok(u64::from(self.num_sectors) * BLOCK_SIZE as u64)
    }
}

async fn run(mut card: SdCard<impl embedded_hal_async::spi::SpiBus<u8>, Output<'_>, Delay>) {
    // 1. Initialize at <= 400 kHz.
    let info = card.init().await.unwrap();

    // 2. Increase SPI frequency up to 25 MHz (on embassy-rp):
    //    card.spi_mut().set_frequency(25_000_000);

    // 3. Read MBR sector 0 to locate the first partition.
    let mut sector0 = [Aligned::<A1, _>([0u8; BLOCK_SIZE])];
    card.read(0, &mut sector0).await.unwrap();
    let mbr = MasterBootRecord::from_bytes(&*sector0[0]).unwrap();
    let entry = mbr.partition_table_entries().first().unwrap();

    let part = PartitionDevice {
        inner: card,
        start_lba: entry.logical_block_address,
        num_sectors: entry.sector_count,
    };

    // 4. Mount exfat-slim (no alloc required).
    let mut fs: FileSystem<_, BLOCK_SIZE, 4> = FileSystem::new(part);
    fs.write("/log.txt", b"hello rp2350").await.unwrap();

    // 5. Safe hard power-down sequence:
    //    flush filesystem cache -> flush card busy state -> deinit -> drive pins low -> cut VCC.
    let part = fs.unmount().await.unwrap();
    let mut card = part.inner;
    card.deinit().await.unwrap();
    let (spi, mut cs, _delay) = card.into_parts();
    drop(spi); // ensure SCK/MOSI are not driven high while VCC is off
    cs.set_low();
    // Safe to switch off SD card VCC now.
}
```

## License

Licensed under either of Apache License, Version 2.0 or MIT license at your option.
