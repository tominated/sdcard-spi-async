//! Simple async SPI SDHC/SDXC card driver using single-block `CMD17`/`CMD24`.

use core::fmt;

use aligned::Aligned;
use block_device_driver::BlockDevice;
use embedded_hal::digital::OutputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiBus;

use crate::error::Error;
use crate::fmt::{debug, info, trace, warn};
use crate::protocol::{
    ACMD41_HCS, BLOCK_SIZE, CMD8_ARG, Command, DATA_RESP_ACCEPTED, DATA_RESP_CRC_ERROR,
    DATA_RESP_MASK, DATA_RESP_WRITE_ERROR, DATA_START_TOKEN, DUMMY_BYTE, NCR_MAX_BYTES, OCR_CCS,
    OCR_POWER_UP_STATUS, R1, command_crc7, parse_csd_v2_blocks,
};

const INIT_TIMEOUT_MS: u32 = 1_000;
const READ_TIMEOUT_MS: u32 = 200;
const WRITE_TIMEOUT_MS: u32 = 500;
const CMD0_MAX_RETRIES: u8 = 10;
const CMD0_RETRY_DELAY_MS: u32 = 10;
const ACMD41_POLL_DELAY_MS: u32 = 10;
const FAST_POLLS: usize = 16;

/// Asynchronous SPI SDHC/SDXC card driver.
///
/// Owns an [`SpiBus<u8>`](embedded_hal_async::spi::SpiBus), a chip-select
/// [`OutputPin`](embedded_hal::digital::OutputPin), and a
/// [`DelayNs`](embedded_hal_async::delay::DelayNs) timer.
///
/// Initialize at 100–400 kHz with [`init()`](Self::init), then optionally raise the SPI clock
/// (up to 25 MHz) via [`spi_mut()`](Self::spi_mut).
pub struct SdCard<SPI, CS, D> {
    spi: SPI,
    cs: CS,
    delay: D,
    num_blocks: Option<u64>,
}

impl<SPI, CS, D> fmt::Debug for SdCard<SPI, CS, D> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SdCard")
            .field("num_blocks", &self.num_blocks)
            .finish_non_exhaustive()
    }
}

#[cfg(feature = "defmt")]
impl<SPI, CS, D> defmt::Format for SdCard<SPI, CS, D> {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "SdCard {{ num_blocks: {:?} }}", self.num_blocks);
    }
}

impl<SPI, CS, D> SdCard<SPI, CS, D> {
    /// Creates a new uninitialized SDHC/SDXC card driver.
    #[must_use]
    pub const fn new(spi: SPI, cs: CS, delay: D) -> Self {
        Self {
            spi,
            cs,
            delay,
            num_blocks: None,
        }
    }

    /// Returns `true` if the card has been initialized.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.num_blocks.is_some()
    }

    /// Returns the card's capacity in 512-byte blocks if initialized.
    #[must_use]
    pub const fn num_blocks(&self) -> Option<u64> {
        self.num_blocks
    }

    /// Returns the card's capacity in bytes if initialized.
    #[must_use]
    pub const fn size_bytes(&self) -> Option<u64> {
        match self.num_blocks {
            Some(blocks) => Some(blocks * (BLOCK_SIZE as u64)),
            None => None,
        }
    }

    /// Returns a mutable reference to the underlying SPI bus (e.g., for `set_frequency`).
    pub fn spi_mut(&mut self) -> &mut SPI {
        &mut self.spi
    }

    /// Marks the driver as uninitialized without issuing any bus traffic.
    pub fn mark_uninitialized(&mut self) {
        self.num_blocks = None;
    }

    /// Consumes the driver and returns `(spi, cs, delay)`.
    ///
    /// On `embassy-rp`, call [`deinit()`](Self::deinit) first, drop `spi`, drive the reborrowed
    /// SCK/MOSI/CS pins low, set MISO to pull-down input, and keep those pin handles alive while
    /// VCC is off to avoid back-powering the card.
    #[must_use]
    pub fn into_parts(self) -> (SPI, CS, D) {
        (self.spi, self.cs, self.delay)
    }
}

impl<SPI, CS, D> SdCard<SPI, CS, D>
where
    SPI: SpiBus<u8>,
    CS: OutputPin,
    D: DelayNs,
{
    /// Initializes (or re-initializes) an SDHC/SDXC card in SPI mode.
    ///
    /// The SPI bus must be configured at 100–400 kHz before calling this method.
    pub async fn init(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.num_blocks = None;

        // 1. Power-on: flush, raise CS, send 80 dummy clocks (≥74 required) with MOSI high.
        self.spi.flush().await.map_err(Error::Spi)?;
        self.cs.set_high().map_err(Error::Cs)?;
        self.spi
            .write(&[DUMMY_BYTE; 10])
            .await
            .map_err(Error::Spi)?;
        self.spi.flush().await.map_err(Error::Spi)?;

        // 2. CMD0: reset card to idle state (retry on NoResponse or non-idle R1).
        self.reset_to_idle().await?;

        // 3. CMD8: verify SDv2+ voltage window (2.7–3.6 V) and check pattern (0xAA).
        self.with_cs(async |this| {
            let r1 = this.send_command(Command::SendIfCond, CMD8_ARG, true).await?;
            if r1 == (R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND) {
                return Err(Error::UnsupportedCard);
            }
            if r1 != R1::IN_IDLE_STATE {
                return Err(Error::CommandError(r1));
            }
            let mut r7 = [0u8; 4];
            this.read_bytes(&mut r7).await?;
            if (r7[2] & 0x0F) != 0x01 {
                return Err(Error::VoltageMismatch);
            }
            if r7[3] != 0xAA {
                return Err(Error::CheckPatternMismatch);
            }
            Ok(())
        })
        .await?;

        // 4. ACMD41: poll with HCS bit until card exits idle state.
        let mut elapsed_ms = 0u32;
        loop {
            let r1 = self
                .with_cs(async |this| this.send_command(Command::AppCmd, 0, true).await)
                .await?;
            check_init_r1(r1)?;

            let r1 = self
                .with_cs(async |this| {
                    this.send_command(Command::SdSendOpCond, ACMD41_HCS, true)
                        .await
                })
                .await?;
            if r1.is_empty() {
                break;
            }
            check_init_r1(r1)?;

            if elapsed_ms >= INIT_TIMEOUT_MS {
                warn!("ACMD41 timed out after {} ms", INIT_TIMEOUT_MS);
                return Err(Error::Timeout);
            }
            self.delay.delay_ms(ACMD41_POLL_DELAY_MS).await;
            elapsed_ms += ACMD41_POLL_DELAY_MS;
        }

        // 5. CMD58: verify power-up complete and CCS=1 (block-addressed SDHC/SDXC).
        let ocr = self
            .with_cs(async |this| {
                let r1 = this.send_command(Command::ReadOcr, 0, true).await?;
                if !r1.is_empty() {
                    return Err(Error::CommandError(r1));
                }
                let mut ocr_bytes = [0u8; 4];
                this.read_bytes(&mut ocr_bytes).await?;
                Ok(u32::from_be_bytes(ocr_bytes))
            })
            .await?;
        if (ocr & OCR_POWER_UP_STATUS) == 0 {
            return Err(Error::Timeout);
        }
        if (ocr & OCR_CCS) == 0 {
            return Err(Error::UnsupportedCard);
        }

        // 6. CMD9: read 16-byte CSDv2 register to get card capacity.
        let csd_raw = self
            .with_cs(async |this| {
                let r1 = this.send_command(Command::SendCsd, 0, true).await?;
                if !r1.is_empty() {
                    return Err(Error::CommandError(r1));
                }
                let mut buf = [0u8; 16];
                this.read_data_packet(&mut buf).await?;
                Ok(buf)
            })
            .await?;
        let blocks = parse_csd_v2_blocks(&csd_raw).ok_or(Error::InvalidCsd)?;

        info!("SDHC/SDXC initialized: {} blocks", blocks);
        self.num_blocks = Some(blocks);
        Ok(())
    }

    /// Waits for any in-progress flash write to finish and releases CS with trailing clocks.
    pub async fn flush(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.require_blocks()?;
        self.with_cs(async |this| this.wait_not_busy(WRITE_TIMEOUT_MS).await)
            .await
    }

    /// Flushes any pending write (if initialized) and marks the card uninitialized.
    pub async fn deinit(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        if self.num_blocks.is_none() {
            return Ok(());
        }
        let flush_res = self.flush().await;
        self.num_blocks = None;
        flush_res
    }

    /// Reads a single 512-byte block (`CMD17`).
    pub async fn read_block(
        &mut self,
        lba: u32,
        dst: &mut [u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let num_blocks = self.require_blocks()?;
        check_range(num_blocks, lba, 1)?;

        self.with_cs(async |this| {
            let r1 = this
                .send_command(Command::ReadSingleBlock, lba, true)
                .await?;
            if !r1.is_empty() {
                return Err(Error::CommandError(r1));
            }
            this.read_data_packet(dst).await
        })
        .await
    }

    /// Writes a single 512-byte block (`CMD24`).
    pub async fn write_block(
        &mut self,
        lba: u32,
        src: &[u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let num_blocks = self.require_blocks()?;
        check_range(num_blocks, lba, 1)?;

        self.with_cs(async |this| {
            let r1 = this.send_command(Command::WriteBlock, lba, true).await?;
            if !r1.is_empty() {
                return Err(Error::CommandError(r1));
            }

            // Prepend one 0xFF byte (N_wr >= 1), then start token, 512-byte data, and dummy CRC16.
            this.spi
                .write(&[DUMMY_BYTE, DATA_START_TOKEN])
                .await
                .map_err(Error::Spi)?;
            this.spi.write(src).await.map_err(Error::Spi)?;
            this.spi
                .write(&[DUMMY_BYTE, DUMMY_BYTE])
                .await
                .map_err(Error::Spi)?;

            let resp = this.poll_non_ff().await?;
            match resp & DATA_RESP_MASK {
                DATA_RESP_ACCEPTED => this.wait_not_busy(WRITE_TIMEOUT_MS).await,
                DATA_RESP_CRC_ERROR => Err(Error::WriteCrcError),
                DATA_RESP_WRITE_ERROR => Err(Error::WriteRejected),
                _ => Err(Error::UnexpectedResponse(resp)),
            }
        })
        .await
    }

    // -------------------------------------------------------------------------
    // Low-level SPI helpers
    // -------------------------------------------------------------------------

    async fn reset_to_idle(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        let mut last_err = Error::NoResponse;
        for attempt in 0..CMD0_MAX_RETRIES {
            let res = self
                .with_cs(async |this| this.send_command(Command::GoIdleState, 0, false).await)
                .await;
            match res {
                Ok(r1) if r1 == R1::IN_IDLE_STATE => return Ok(()),
                Ok(r1) => last_err = Error::UnexpectedResponse(r1.bits()),
                Err(Error::NoResponse) => last_err = Error::NoResponse,
                Err(err) => return Err(err),
            }
            if attempt + 1 < CMD0_MAX_RETRIES {
                self.delay.delay_ms(CMD0_RETRY_DELAY_MS).await;
            }
        }
        Err(last_err)
    }

    /// Runs `f` with CS asserted low, then always flushes, raises CS, and clocks 8 trailing bits.
    async fn with_cs<T>(
        &mut self,
        f: impl AsyncFnOnce(&mut Self) -> Result<T, Error<SPI::Error, CS::Error>>,
    ) -> Result<T, Error<SPI::Error, CS::Error>> {
        self.cs.set_low().map_err(Error::Cs)?;
        let res = f(self).await;
        let flush_before = self.spi.flush().await.map_err(Error::Spi);
        let cs_high = self.cs.set_high().map_err(Error::Cs);
        let trail = if cs_high.is_ok() {
            self.spi.write(&[DUMMY_BYTE]).await.map_err(Error::Spi)
        } else {
            Ok(())
        };
        let flush_after = if cs_high.is_ok() {
            self.spi.flush().await.map_err(Error::Spi)
        } else {
            Ok(())
        };

        let out = res?;
        flush_before?;
        cs_high?;
        trail?;
        flush_after?;
        Ok(out)
    }

    async fn send_command(
        &mut self,
        cmd: Command,
        arg: u32,
        wait_ready: bool,
    ) -> Result<R1, Error<SPI::Error, CS::Error>> {
        if wait_ready {
            self.wait_not_busy(WRITE_TIMEOUT_MS).await?;
        }

        let [a0, a1, a2, a3] = arg.to_be_bytes();
        let mut frame = [cmd.start_byte(), a0, a1, a2, a3, 0];
        frame[5] = command_crc7(&frame[..5]);

        trace!("TX {:?} arg={:#010x}", cmd, arg);
        self.spi.write(&frame).await.map_err(Error::Spi)?;

        for _ in 0..NCR_MAX_BYTES {
            let byte = self.read_byte().await?;
            if byte & 0x80 == 0 {
                let r1 = R1::from_bits_retain(byte);
                trace!("RX {:?} -> {:?}", cmd, r1);
                return Ok(r1);
            }
        }
        debug!("No response for {:?}", cmd);
        Err(Error::NoResponse)
    }

    async fn read_data_packet(&mut self, dst: &mut [u8]) -> Result<(), Error<SPI::Error, CS::Error>> {
        let token = self
            .wait_for_byte(READ_TIMEOUT_MS, |b| b != DUMMY_BYTE)
            .await?;
        if token != DATA_START_TOKEN {
            warn!("Unexpected read token: {:#04x}", token);
            return Err(Error::UnexpectedResponse(token));
        }
        self.read_bytes(dst).await?;
        let mut crc = [0u8; 2];
        self.read_bytes(&mut crc).await
    }

    async fn poll_non_ff(&mut self) -> Result<u8, Error<SPI::Error, CS::Error>> {
        for _ in 0..NCR_MAX_BYTES {
            let byte = self.read_byte().await?;
            if byte != DUMMY_BYTE {
                return Ok(byte);
            }
        }
        Err(Error::NoResponse)
    }

    async fn wait_not_busy(&mut self, timeout_ms: u32) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.wait_for_byte(timeout_ms, |b| b == DUMMY_BYTE).await?;
        Ok(())
    }

    async fn wait_for_byte(
        &mut self,
        timeout_ms: u32,
        pred: impl Fn(u8) -> bool,
    ) -> Result<u8, Error<SPI::Error, CS::Error>> {
        for _ in 0..FAST_POLLS {
            let byte = self.read_byte().await?;
            if pred(byte) {
                return Ok(byte);
            }
        }
        for _ in 0..timeout_ms {
            self.delay.delay_ms(1).await;
            let byte = self.read_byte().await?;
            if pred(byte) {
                return Ok(byte);
            }
        }
        Err(Error::Timeout)
    }

    /// Reads one byte while holding MOSI high (`0xFF`).
    async fn read_byte(&mut self) -> Result<u8, Error<SPI::Error, CS::Error>> {
        let mut buf = [DUMMY_BYTE];
        self.spi
            .transfer_in_place(&mut buf)
            .await
            .map_err(Error::Spi)?;
        Ok(buf[0])
    }

    /// Reads into `dst` while holding MOSI high (`0xFF`).
    async fn read_bytes(&mut self, dst: &mut [u8]) -> Result<(), Error<SPI::Error, CS::Error>> {
        dst.fill(DUMMY_BYTE);
        self.spi.transfer_in_place(dst).await.map_err(Error::Spi)
    }

    fn require_blocks(&self) -> Result<u64, Error<SPI::Error, CS::Error>> {
        self.num_blocks.ok_or(Error::NotInitialized)
    }
}

fn check_init_r1<SpiE, CsE>(r1: R1) -> Result<(), Error<SpiE, CsE>> {
    if r1.contains(R1::ILLEGAL_COMMAND) {
        Err(Error::UnsupportedCard)
    } else if r1.has_errors() {
        Err(Error::CommandError(r1))
    } else {
        Ok(())
    }
}

fn check_range<SpiE, CsE>(
    num_blocks: u64,
    block_address: u32,
    count: usize,
) -> Result<(), Error<SpiE, CsE>> {
    let end = u64::from(block_address)
        .checked_add(count as u64)
        .ok_or(Error::AddressOutOfRange)?;
    if end > num_blocks || end > u64::from(u32::MAX) + 1 {
        return Err(Error::AddressOutOfRange);
    }
    Ok(())
}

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
        let num_blocks = self.require_blocks()?;
        check_range(num_blocks, block_address, data.len())?;
        for (i, block) in data.iter_mut().enumerate() {
            self.read_block(block_address + i as u32, block).await?;
        }
        Ok(())
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        let num_blocks = self.require_blocks()?;
        check_range(num_blocks, block_address, data.len())?;
        for (i, block) in data.iter().enumerate() {
            self.write_block(block_address + i as u32, block).await?;
        }
        Ok(())
    }

    async fn size(&mut self) -> Result<u64, Self::Error> {
        self.size_bytes().ok_or(Error::NotInitialized)
    }
}
