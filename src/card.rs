//! Async SPI SD card driver implementation.

use core::fmt;

use aligned::{Aligned, Alignment};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiBus;

use crate::config::Config;
use crate::crc::{command_crc7, crc16};
use crate::error::Error;
use crate::fmt::{debug, info, trace, warn};
use crate::protocol::{
    ACMD41_HCS, BLOCK_SIZE, CMD8_CHECK_PATTERN, CMD8_VHS_2V7_3V6, Command, DATA_START_TOKEN,
    DUMMY_BYTE, DataErrorToken, DataResponseToken, MULTI_WRITE_START_TOKEN, MULTI_WRITE_STOP_TOKEN,
    NCR_MAX_BYTES, Ocr, R1,
};
use crate::registers::{CardInfo, CardType, Cid, Csd};

const FAST_BUSY_POLLS: usize = 16;
const FAST_READ_POLLS: usize = 64;
const SHORT_POLL_US: u32 = 100;
const SHORT_PHASE_LIMIT_US: u32 = 2_000;
const LONG_POLL_US: u32 = 1_000;
const CMD0_RETRY_DELAY_MS: u32 = 10;
const ACMD41_POLL_DELAY_MS: u32 = 10;

/// Internal zero-copy adapter for immutable 512-byte blocks.
pub(crate) trait BlockRef {
    fn as_block(&self) -> &[u8; BLOCK_SIZE];
}

/// Internal zero-copy adapter for mutable 512-byte blocks.
pub(crate) trait BlockMut {
    fn as_block_mut(&mut self) -> &mut [u8; BLOCK_SIZE];
}

impl BlockRef for [u8; BLOCK_SIZE] {
    #[inline]
    fn as_block(&self) -> &[u8; BLOCK_SIZE] {
        self
    }
}

impl BlockMut for [u8; BLOCK_SIZE] {
    #[inline]
    fn as_block_mut(&mut self) -> &mut [u8; BLOCK_SIZE] {
        self
    }
}

impl<A: Alignment> BlockRef for Aligned<A, [u8; BLOCK_SIZE]> {
    #[inline]
    fn as_block(&self) -> &[u8; BLOCK_SIZE] {
        self
    }
}

impl<A: Alignment> BlockMut for Aligned<A, [u8; BLOCK_SIZE]> {
    #[inline]
    fn as_block_mut(&mut self) -> &mut [u8; BLOCK_SIZE] {
        self
    }
}

/// Asynchronous SPI SD card driver.
///
/// Owns an [`embedded_hal_async::spi::SpiBus<u8>`], a chip-select [`embedded_hal::digital::OutputPin`],
/// and an [`embedded_hal_async::delay::DelayNs`] timer.
///
/// # Clock-speed switching
///
/// The SD specification requires a clock frequency of 100–400 kHz during initialization
/// (`CMD0`–`ACMD41`). After [`init()`](Self::init) returns, raise the SPI peripheral frequency
/// (up to 25 MHz) using [`spi_mut()`](Self::spi_mut). Drop back to ≤400 kHz before calling
/// [`init()`](Self::init) again after a power cycle.
pub struct SdCard<SPI, CS, D> {
    spi: SPI,
    cs: CS,
    delay: D,
    config: Config,
    card: Option<CardInfo>,
}

impl<SPI, CS, D> fmt::Debug for SdCard<SPI, CS, D> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SdCard")
            .field("config", &self.config)
            .field("card", &self.card)
            .finish_non_exhaustive()
    }
}

impl<SPI, CS, D> SdCard<SPI, CS, D> {
    /// Creates a new uninitialized SD card driver with default [`Config`].
    #[must_use]
    pub const fn new(spi: SPI, cs: CS, delay: D) -> Self {
        Self::new_with_config(spi, cs, delay, Config::new())
    }

    /// Creates a new uninitialized SD card driver with the given [`Config`].
    #[must_use]
    pub const fn new_with_config(spi: SPI, cs: CS, delay: D, config: Config) -> Self {
        Self {
            spi,
            cs,
            delay,
            config,
            card: None,
        }
    }

    /// Returns the current driver configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// Returns a mutable reference to the driver configuration.
    pub fn config_mut(&mut self) -> &mut Config {
        &mut self.config
    }

    /// Returns `true` if the card has been successfully initialized.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.card.is_some()
    }

    /// Returns cached card metadata if initialized.
    #[must_use]
    pub const fn card_info(&self) -> Option<&CardInfo> {
        self.card.as_ref()
    }

    /// Returns the card's capacity in 512-byte blocks if initialized.
    #[must_use]
    pub const fn num_blocks(&self) -> Option<u64> {
        match &self.card {
            Some(info) => Some(info.num_blocks()),
            None => None,
        }
    }

    /// Returns the card's capacity in bytes if initialized.
    #[must_use]
    pub const fn size_bytes(&self) -> Option<u64> {
        match &self.card {
            Some(info) => Some(info.size_bytes()),
            None => None,
        }
    }

    /// Returns a shared reference to the underlying SPI bus.
    #[must_use]
    pub const fn spi(&self) -> &SPI {
        &self.spi
    }

    /// Returns a mutable reference to the underlying SPI bus.
    ///
    /// Useful for changing clock speed after [`init()`](Self::init)
    /// (e.g., `card.spi_mut().set_frequency(25_000_000)` on `embassy-rp`).
    pub fn spi_mut(&mut self) -> &mut SPI {
        &mut self.spi
    }

    /// Returns a shared reference to the chip-select output pin.
    #[must_use]
    pub const fn cs(&self) -> &CS {
        &self.cs
    }

    /// Returns a mutable reference to the chip-select output pin.
    pub fn cs_mut(&mut self) -> &mut CS {
        &mut self.cs
    }

    /// Returns a shared reference to the delay timer.
    #[must_use]
    pub const fn delay(&self) -> &D {
        &self.delay
    }

    /// Returns a mutable reference to the delay timer.
    pub fn delay_mut(&mut self) -> &mut D {
        &mut self.delay
    }

    /// Marks the driver as uninitialized without issuing any bus traffic.
    ///
    /// Useful if card power was already removed or a card-detect pin indicated removal.
    pub fn mark_uninitialized(&mut self) {
        self.card = None;
    }

    /// Consumes the driver and returns the underlying `(spi, cs, delay)` peripherals.
    ///
    /// For safe hard power-off, call [`deinit()`](Self::deinit) first, reclaim the pins with
    /// `into_parts()`, and drive SPI/CS pins low before cutting VCC to prevent back-powering.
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
    /// Initializes (or re-initializes) the SD card in SPI mode.
    ///
    /// The SPI bus must be configured at 100–400 kHz before calling this method.
    pub async fn init(&mut self) -> Result<CardInfo, Error<SPI::Error, CS::Error>> {
        self.card = None;

        // 1. Power-on sequence: ≥74 clock cycles with CS HIGH and MOSI HIGH.
        self.cs.set_high().map_err(Error::Cs)?;
        self.spi.flush().await.map_err(Error::Spi)?;
        let clocks = [DUMMY_BYTE; 10]; // 80 clock cycles
        self.spi.write(&clocks).await.map_err(Error::Spi)?;
        self.spi.flush().await.map_err(Error::Spi)?;

        // 2. Send CMD0 (GO_IDLE_STATE) until the card enters idle state.
        let retries = self.config.cmd0_retries.max(1);
        let mut idle = false;
        for attempt in 0..retries {
            self.select().await?;
            let r1 = self.send_command_inner(Command::GoIdleState, 0, false).await;
            let deselect_res = self.deselect().await;
            let r1 = r1?;
            deselect_res?;

            if r1 == R1::IN_IDLE_STATE {
                idle = true;
                break;
            }
            trace!("CMD0 attempt {} got {:?}", attempt + 1, r1);
            if attempt + 1 < retries {
                self.delay.delay_ms(CMD0_RETRY_DELAY_MS).await;
            }
        }
        if !idle {
            return Err(Error::NoResponse);
        }

        // 3. Send CMD8 (SEND_IF_COND) to distinguish SDv2+ from SDv1.
        let is_v2 = self.probe_if_cond().await?;
        debug!("SD card probe: is_v2={}", is_v2);

        // 4. Poll ACMD41 until the card exits idle state.
        self.wait_acmd41(is_v2).await?;

        // 5. Determine addressing mode via CMD58 (SDv2+).
        let card_type = if is_v2 {
            let ocr = self.read_ocr().await?;
            if !ocr.contains(Ocr::POWER_UP_STATUS) {
                return Err(Error::UnsupportedCard);
            }
            if ocr.contains(Ocr::CARD_CAPACITY_STATUS) {
                CardType::SdV2HighCapacity
            } else {
                CardType::SdV2StandardCapacity
            }
        } else {
            CardType::SdV1
        };

        // 6. Byte-addressed cards must have block length explicitly set to 512 bytes.
        if !card_type.is_block_addressed() {
            self.send_simple_command(Command::SetBlocklen, BLOCK_SIZE as u32)
                .await?;
        }

        // 7. Configure CRC checking via CMD59.
        let crc_arg = u32::from(self.config.enable_crc);
        self.send_simple_command(Command::CrcOnOff, crc_arg).await?;

        // 8. Read CSD and CID registers.
        let csd_raw = self.read_register(Command::SendCsd).await?;
        let csd = Csd::parse(csd_raw).ok_or(Error::InvalidCsd)?;
        let cid_raw = self.read_register(Command::SendCid).await?;
        let cid = Cid::from_raw(cid_raw);

        let info = CardInfo {
            card_type,
            csd,
            cid,
        };
        info!(
            "SD card initialized: {:?}, {} blocks ({} bytes)",
            info.card_type,
            info.num_blocks(),
            info.size_bytes()
        );
        self.card = Some(info);
        Ok(info)
    }

    /// Waits for any in-progress internal flash operation to finish and releases CS with
    /// trailing idle clocks.
    pub async fn flush(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.require_card()?;
        self.select().await?;
        let wait_res = self.wait_not_busy(self.config.write_timeout_ms).await;
        let deselect_res = self.deselect().await;
        wait_res?;
        deselect_res
    }

    /// Flushes any pending card write (if initialized) and resets driver state to uninitialized.
    ///
    /// Always clears the initialized state even if flushing returns an error.
    /// If already uninitialized, this is a no-op returning `Ok(())`.
    pub async fn deinit(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        if self.card.is_none() {
            return Ok(());
        }
        let flush_res = self.flush().await;
        self.card = None;
        flush_res
    }

    /// Reads one or more contiguous 512-byte blocks starting at `block_address`.
    ///
    /// Uses `CMD17` for a single block and `CMD18` (+ `CMD12`) for multiple blocks.
    /// An empty `blocks` slice is a no-op returning `Ok(())`.
    pub async fn read_blocks(
        &mut self,
        block_address: u32,
        blocks: &mut [[u8; BLOCK_SIZE]],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.read_blocks_generic(block_address, blocks).await
    }

    /// Writes one or more contiguous 512-byte blocks starting at `block_address`.
    ///
    /// Uses `CMD24` for a single block and `CMD25` (with optional `ACMD23` pre-erase and
    /// stop token) for multiple blocks.
    /// An empty `blocks` slice is a no-op returning `Ok(())`.
    pub async fn write_blocks(
        &mut self,
        block_address: u32,
        blocks: &[[u8; BLOCK_SIZE]],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.write_blocks_generic(block_address, blocks).await
    }

    pub(crate) async fn read_blocks_generic<B: BlockMut>(
        &mut self,
        block_address: u32,
        blocks: &mut [B],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let info = self.require_card()?;
        if blocks.is_empty() {
            return Ok(());
        }
        let cmd_addr = Self::check_and_translate_address(info, block_address, blocks.len())?;

        self.select().await?;
        let res = if blocks.len() == 1 {
            self.read_single_block(cmd_addr, blocks[0].as_block_mut())
                .await
        } else {
            self.read_multiple_blocks(cmd_addr, blocks).await
        };
        let deselect_res = self.deselect().await;
        res?;
        deselect_res
    }

    pub(crate) async fn write_blocks_generic<B: BlockRef>(
        &mut self,
        block_address: u32,
        blocks: &[B],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let info = self.require_card()?;
        if blocks.is_empty() {
            return Ok(());
        }
        let cmd_addr = Self::check_and_translate_address(info, block_address, blocks.len())?;

        self.select().await?;
        let res = if blocks.len() == 1 {
            self.write_single_block(cmd_addr, blocks[0].as_block()).await
        } else {
            self.write_multiple_blocks(cmd_addr, blocks).await
        };

        let status_res = if res.is_ok() && self.config.verify_write_status {
            self.check_write_status().await
        } else {
            Ok(())
        };

        let deselect_res = self.deselect().await;
        res?;
        status_res?;
        deselect_res
    }

    // -------------------------------------------------------------------------
    // Init helpers
    // -------------------------------------------------------------------------

    async fn probe_if_cond(&mut self) -> Result<bool, Error<SPI::Error, CS::Error>> {
        let arg = CMD8_VHS_2V7_3V6 | CMD8_CHECK_PATTERN;
        self.select().await?;
        let res = async {
            let r1 = self.send_command_inner(Command::SendIfCond, arg, true).await?;
            if r1 == R1::IN_IDLE_STATE {
                let mut r7 = [0u8; 4];
                self.read_bytes(&mut r7).await?;
                if (r7[2] & 0x0F) != 0x01 {
                    return Err(Error::VoltageMismatch);
                }
                if r7[3] != (CMD8_CHECK_PATTERN as u8) {
                    return Err(Error::CheckPatternMismatch);
                }
                Ok(true)
            } else if r1 == (R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND) {
                Ok(false)
            } else if r1.has_errors() {
                Err(Error::CommandError(r1))
            } else {
                Err(Error::UnexpectedResponse(r1.bits()))
            }
        }
        .await;
        let deselect_res = self.deselect().await;
        let is_v2 = res?;
        deselect_res?;
        Ok(is_v2)
    }

    async fn wait_acmd41(&mut self, is_v2: bool) -> Result<(), Error<SPI::Error, CS::Error>> {
        let acmd41_arg = if is_v2 { ACMD41_HCS } else { 0 };
        let timeout_ms = self.config.init_timeout_ms;
        let mut elapsed_ms = 0u32;

        loop {
            let r1 = self
                .send_acmd(Command::SdSendOpCond, acmd41_arg)
                .await?;

            if r1.is_empty() {
                return Ok(());
            }
            if r1.contains(R1::ILLEGAL_COMMAND) {
                return Err(Error::UnsupportedCard);
            }
            if r1.has_errors() {
                return Err(Error::CommandError(r1));
            }
            if elapsed_ms >= timeout_ms {
                return Err(Error::Timeout);
            }
            let step = ACMD41_POLL_DELAY_MS.min(timeout_ms - elapsed_ms);
            self.delay.delay_ms(step).await;
            elapsed_ms = elapsed_ms.saturating_add(step);
        }
    }

    async fn read_ocr(&mut self) -> Result<Ocr, Error<SPI::Error, CS::Error>> {
        self.select().await?;
        let res = async {
            let r1 = self.send_command_inner(Command::ReadOcr, 0, true).await?;
            if r1.has_errors() {
                return Err(Error::CommandError(r1));
            }
            let mut ocr_bytes = [0u8; 4];
            self.read_bytes(&mut ocr_bytes).await?;
            Ok(Ocr::from_bits_retain(u32::from_be_bytes(ocr_bytes)))
        }
        .await;
        let deselect_res = self.deselect().await;
        let ocr = res?;
        deselect_res?;
        Ok(ocr)
    }

    async fn read_register(
        &mut self,
        cmd: Command,
    ) -> Result<[u8; 16], Error<SPI::Error, CS::Error>> {
        self.select().await?;
        let res = async {
            let r1 = self.send_command_inner(cmd, 0, true).await?;
            if r1.has_errors() {
                return Err(Error::CommandError(r1));
            }
            self.wait_data_start_token(self.config.read_timeout_ms)
                .await?;
            let mut buf = [0u8; 16];
            self.read_bytes(&mut buf).await?;
            let mut crc_bytes = [0u8; 2];
            self.read_bytes(&mut crc_bytes).await?;
            if self.config.enable_crc {
                let expected = u16::from_be_bytes(crc_bytes);
                let actual = crc16(&buf);
                if actual != expected {
                    return Err(Error::CrcMismatch { expected, actual });
                }
            }
            Ok(buf)
        }
        .await;
        let deselect_res = self.deselect().await;
        let reg = res?;
        deselect_res?;
        Ok(reg)
    }

    // -------------------------------------------------------------------------
    // Read / write helpers (called with CS already asserted)
    // -------------------------------------------------------------------------

    async fn read_single_block(
        &mut self,
        cmd_addr: u32,
        dst: &mut [u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let r1 = self
            .send_command_inner(Command::ReadSingleBlock, cmd_addr, true)
            .await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }
        self.wait_data_start_token(self.config.read_timeout_ms)
            .await?;
        self.read_block_payload(dst).await
    }

    async fn read_multiple_blocks<B: BlockMut>(
        &mut self,
        cmd_addr: u32,
        blocks: &mut [B],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let r1 = self
            .send_command_inner(Command::ReadMultipleBlock, cmd_addr, true)
            .await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }

        let mut stream_res = Ok(());
        for block in blocks.iter_mut() {
            if let Err(e) = self
                .wait_data_start_token(self.config.read_timeout_ms)
                .await
            {
                stream_res = Err(e);
                break;
            }
            if let Err(e) = self.read_block_payload(block.as_block_mut()).await {
                stream_res = Err(e);
                break;
            }
        }

        // Always attempt CMD12 so the card does not remain stuck streaming data.
        let stop_res = self.send_stop_transmission().await;
        stream_res?;
        stop_res
    }

    async fn send_stop_transmission(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        let r1 = self
            .send_command_inner(Command::StopTransmission, 0, false)
            .await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }
        self.wait_not_busy(self.config.read_timeout_ms).await
    }

    async fn read_block_payload(
        &mut self,
        dst: &mut [u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.read_bytes(dst).await?;
        let mut crc_bytes = [0u8; 2];
        self.read_bytes(&mut crc_bytes).await?;
        if self.config.enable_crc {
            let expected = u16::from_be_bytes(crc_bytes);
            let actual = crc16(dst);
            if actual != expected {
                return Err(Error::CrcMismatch { expected, actual });
            }
        }
        Ok(())
    }

    async fn write_single_block(
        &mut self,
        cmd_addr: u32,
        src: &[u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let r1 = self
            .send_command_inner(Command::WriteBlock, cmd_addr, true)
            .await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }

        self.write_block_payload(DATA_START_TOKEN, src).await?;
        self.wait_not_busy(self.config.write_timeout_ms).await
    }

    async fn write_multiple_blocks<B: BlockRef>(
        &mut self,
        cmd_addr: u32,
        blocks: &[B],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        if self.config.use_pre_erase {
            let count = u32::try_from(blocks.len()).map_err(|_| Error::AddressOutOfRange)?;
            let r1 = self.send_acmd_selected(Command::SetWrBlkEraseCount, count).await?;
            if r1.has_errors() {
                if r1 == R1::ILLEGAL_COMMAND {
                    debug!("ACMD23 not supported by card, continuing without pre-erase");
                } else {
                    return Err(Error::CommandError(r1));
                }
            }
        }

        let r1 = self
            .send_command_inner(Command::WriteMultipleBlock, cmd_addr, true)
            .await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }

        for block in blocks {
            self.wait_not_busy(self.config.write_timeout_ms).await?;
            self.write_block_payload(MULTI_WRITE_START_TOKEN, block.as_block())
                .await?;
        }

        self.wait_not_busy(self.config.write_timeout_ms).await?;
        self.spi
            .write(&[MULTI_WRITE_STOP_TOKEN, DUMMY_BYTE])
            .await
            .map_err(Error::Spi)?;
        self.wait_not_busy(self.config.write_timeout_ms).await
    }

    async fn write_block_payload(
        &mut self,
        token: u8,
        src: &[u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.spi.write(&[token]).await.map_err(Error::Spi)?;
        self.spi.write(src).await.map_err(Error::Spi)?;
        let crc_bytes = if self.config.enable_crc {
            crc16(src).to_be_bytes()
        } else {
            [DUMMY_BYTE, DUMMY_BYTE]
        };
        self.spi.write(&crc_bytes).await.map_err(Error::Spi)?;

        let resp = self.read_byte().await?;
        match DataResponseToken::from_byte(resp) {
            DataResponseToken::Accepted => Ok(()),
            DataResponseToken::CrcError => Err(Error::WriteCrcError),
            DataResponseToken::WriteError => Err(Error::WriteRejected),
            DataResponseToken::Unknown(b) => Err(Error::UnexpectedResponse(b)),
        }
    }

    async fn check_write_status(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        let r1 = self
            .send_command_inner(Command::SendStatus, 0, true)
            .await?;
        let status = self.read_byte().await?;
        if r1.has_errors() || status != 0 {
            return Err(Error::WriteStatusError { r1, status });
        }
        Ok(())
    }

    // -------------------------------------------------------------------------
    // Low-level SPI & command framing helpers
    // -------------------------------------------------------------------------

    async fn send_simple_command(
        &mut self,
        cmd: Command,
        arg: u32,
    ) -> Result<R1, Error<SPI::Error, CS::Error>> {
        self.select().await?;
        let res = self.send_command_inner(cmd, arg, true).await;
        let deselect_res = self.deselect().await;
        let r1 = res?;
        deselect_res?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }
        Ok(r1)
    }

    async fn send_acmd(
        &mut self,
        cmd: Command,
        arg: u32,
    ) -> Result<R1, Error<SPI::Error, CS::Error>> {
        self.select().await?;
        let res = self.send_acmd_selected(cmd, arg).await;
        let deselect_res = self.deselect().await;
        let r1 = res?;
        deselect_res?;
        Ok(r1)
    }

    async fn send_acmd_selected(
        &mut self,
        cmd: Command,
        arg: u32,
    ) -> Result<R1, Error<SPI::Error, CS::Error>> {
        let r1 = self.send_command_inner(Command::AppCmd, 0, true).await?;
        if r1.has_errors() {
            return Err(Error::CommandError(r1));
        }
        self.send_command_inner(cmd, arg, true).await
    }

    async fn send_command_inner(
        &mut self,
        cmd: Command,
        arg: u32,
        wait_ready: bool,
    ) -> Result<R1, Error<SPI::Error, CS::Error>> {
        if wait_ready {
            self.wait_not_busy(self.config.write_timeout_ms).await?;
        }

        let arg_bytes = arg.to_be_bytes();
        let body = [
            cmd.start_byte(),
            arg_bytes[0],
            arg_bytes[1],
            arg_bytes[2],
            arg_bytes[3],
        ];
        let frame = [
            body[0],
            body[1],
            body[2],
            body[3],
            body[4],
            command_crc7(&body),
        ];

        trace!("TX {:?} arg={:#010x}", cmd, arg);
        self.spi.write(&frame).await.map_err(Error::Spi)?;

        // CMD12 requires discarding one stuff byte before polling R1.
        if cmd == Command::StopTransmission {
            let _ = self.read_byte().await?;
        }

        for _ in 0..NCR_MAX_BYTES {
            let byte = self.read_byte().await?;
            if byte & 0x80 == 0 {
                let r1 = R1::from_bits_retain(byte);
                trace!("RX {:?} -> {:?}", cmd, r1);
                return Ok(r1);
            }
        }
        Err(Error::NoResponse)
    }

    async fn wait_not_busy(&mut self, timeout_ms: u32) -> Result<(), Error<SPI::Error, CS::Error>> {
        for _ in 0..FAST_BUSY_POLLS {
            if self.read_byte().await? == DUMMY_BYTE {
                return Ok(());
            }
        }

        let timeout_us = u64::from(timeout_ms) * 1_000;
        let mut elapsed_us = 0u64;
        while elapsed_us < timeout_us {
            let step_us = if elapsed_us < u64::from(SHORT_PHASE_LIMIT_US) {
                SHORT_POLL_US
            } else {
                LONG_POLL_US
            };
            let step_us = step_us.min((timeout_us - elapsed_us) as u32);
            self.delay.delay_us(step_us).await;
            elapsed_us += u64::from(step_us);

            if self.read_byte().await? == DUMMY_BYTE {
                return Ok(());
            }
        }
        Err(Error::Timeout)
    }

    async fn wait_data_start_token(
        &mut self,
        timeout_ms: u32,
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        for _ in 0..FAST_READ_POLLS {
            if let Some(res) = self.poll_data_start_byte().await? {
                return res;
            }
        }

        let timeout_us = u64::from(timeout_ms) * 1_000;
        let mut elapsed_us = 0u64;
        while elapsed_us < timeout_us {
            let step_us = if elapsed_us < u64::from(SHORT_PHASE_LIMIT_US) {
                SHORT_POLL_US
            } else {
                LONG_POLL_US
            };
            let step_us = step_us.min((timeout_us - elapsed_us) as u32);
            self.delay.delay_us(step_us).await;
            elapsed_us += u64::from(step_us);

            if let Some(res) = self.poll_data_start_byte().await? {
                return res;
            }
        }
        Err(Error::Timeout)
    }

    async fn poll_data_start_byte(
        &mut self,
    ) -> Result<Option<Result<(), Error<SPI::Error, CS::Error>>>, Error<SPI::Error, CS::Error>> {
        let byte = self.read_byte().await?;
        if byte == DUMMY_BYTE {
            Ok(None)
        } else if byte == DATA_START_TOKEN {
            Ok(Some(Ok(())))
        } else if byte & 0xF0 == 0x00 {
            Ok(Some(Err(Error::DataError(
                DataErrorToken::from_bits_truncate(byte),
            ))))
        } else {
            Ok(Some(Err(Error::UnexpectedResponse(byte))))
        }
    }

    /// Asserts CS low.
    async fn select(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.cs.set_low().map_err(Error::Cs)?;
        Ok(())
    }

    /// Flushes the SPI bus, de-asserts CS high, and clocks out 8 trailing idle bits so the
    /// card releases MISO.
    async fn deselect(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        let flush_before = self.spi.flush().await.map_err(Error::Spi);
        let cs_high = self.cs.set_high().map_err(Error::Cs);
        let trail_write = self.spi.write(&[DUMMY_BYTE]).await.map_err(Error::Spi);
        let flush_after = self.spi.flush().await.map_err(Error::Spi);

        flush_before.inspect_err(|_| warn!("SPI flush error before deselect"))?;
        cs_high?;
        trail_write?;
        flush_after
    }

    /// Reads a single byte while driving MOSI high (`0xFF`).
    #[inline]
    async fn read_byte(&mut self) -> Result<u8, Error<SPI::Error, CS::Error>> {
        let mut buf = [DUMMY_BYTE];
        self.spi.transfer_in_place(&mut buf).await.map_err(Error::Spi)?;
        Ok(buf[0])
    }

    /// Reads into `dst` while driving MOSI high (`0xFF`).
    #[inline]
    async fn read_bytes(&mut self, dst: &mut [u8]) -> Result<(), Error<SPI::Error, CS::Error>> {
        dst.fill(DUMMY_BYTE);
        self.spi.transfer_in_place(dst).await.map_err(Error::Spi)
    }

    fn require_card(&self) -> Result<CardInfo, Error<SPI::Error, CS::Error>> {
        self.card.ok_or(Error::NotInitialized)
    }

    fn check_and_translate_address(
        info: CardInfo,
        block_address: u32,
        count: usize,
    ) -> Result<u32, Error<SPI::Error, CS::Error>> {
        let start = u64::from(block_address);
        let end = start
            .checked_add(count as u64)
            .ok_or(Error::AddressOutOfRange)?;
        if end > info.num_blocks() {
            return Err(Error::AddressOutOfRange);
        }

        if info.card_type.is_block_addressed() {
            Ok(block_address)
        } else {
            let last_byte = (end - 1)
                .checked_mul(BLOCK_SIZE as u64)
                .ok_or(Error::AddressOutOfRange)?;
            if u32::try_from(last_byte).is_err() {
                return Err(Error::AddressOutOfRange);
            }
            u32::try_from(start * (BLOCK_SIZE as u64)).map_err(|_| Error::AddressOutOfRange)
        }
    }
}
