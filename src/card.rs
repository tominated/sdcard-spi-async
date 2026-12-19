//! Async SPI SD card driver implementation.

use core::fmt;
use core::marker::PhantomData;

use aligned::Aligned;
use block_device_driver::BlockDevice;
use embedded_hal::digital::OutputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiBus;

use crate::config::Config;
use crate::crc::{command_crc7, crc16};
use crate::error::Error;
use crate::fmt::{debug, info, trace, warn};
use crate::protocol::{
    ACMD23_MAX_BLOCKS, ACMD41_HCS, BLOCK_SIZE, CMD8_CHECK_PATTERN, CMD8_CHECK_PATTERN_BYTE,
    CMD8_VHS_2V7_3V6, CMD8_VHS_ECHO, Command, DATA_RESP_ACCEPTED, DATA_RESP_CRC_ERROR,
    DATA_RESP_MASK, DATA_RESP_WRITE_ERROR, DATA_START_TOKEN, DUMMY_BYTE, DataErrorToken,
    MULTI_WRITE_START_TOKEN, MULTI_WRITE_STOP_TOKEN, NCR_MAX_BYTES, OCR_CCS, OCR_POWER_UP_STATUS,
    R1, R2Status,
};
use crate::registers::{CardInfo, CardType, Cid, Csd};

const CMD0_MAX_RETRIES: u8 = 10;
const CMD0_RETRY_DELAY_MS: u32 = 10;
const ACMD41_POLL_DELAY_MS: u32 = 10;

// Tiered polling avoids timer overhead for fast responses while yielding cleanly to the async
// executor during slow internal flash operations:
// 1. Poll immediately for `FAST_*_POLLS` bytes.
// 2. Sleep `SHORT_POLL_US` (100 µs) between polls up to `SHORT_PHASE_LIMIT_US` (2 ms).
// 3. Sleep `LONG_POLL_US` (1 ms) between polls until the timeout expires.
const FAST_BUSY_POLLS: usize = 16;
const FAST_READ_POLLS: usize = 64;
const SHORT_POLL_US: u32 = 100;
const SHORT_PHASE_LIMIT_US: u32 = 2_000;
const LONG_POLL_US: u32 = 1_000;

/// Drop guard that ensures CS is driven high (if still owned) and cached card state is
/// invalidated if an in-flight transaction future is cancelled or completes with an uncertain
/// bus/card state.
struct TransactionGuard<'a, CS: OutputPin> {
    cs: Option<&'a mut CS>,
    card: &'a mut Option<CardInfo>,
    armed: bool,
}

impl<CS: OutputPin> Drop for TransactionGuard<'_, CS> {
    fn drop(&mut self) {
        if self.armed {
            if let Some(cs) = self.cs.take() {
                let _ = cs.set_high();
            }
            *self.card = None;
        }
    }
}

/// Active CS-selected SPI session scoped to a single chip-select assertion.
struct Session<'a, SPI, D, CsE> {
    spi: &'a mut SPI,
    delay: &'a mut D,
    config: Config,
    invalidate_card: bool,
    _cs_err: PhantomData<fn() -> CsE>,
}

impl<SPI, D, CsE> Session<'_, SPI, D, CsE>
where
    SPI: SpiBus<u8>,
    D: DelayNs,
{
    fn check_r1_ok(&mut self, cmd: Command, r1: R1) -> Result<(), Error<SPI::Error, CsE>> {
        if r1.is_empty() {
            Ok(())
        } else {
            if r1.contains(R1::IN_IDLE_STATE) {
                warn!("SD card unexpectedly returned IN_IDLE_STATE on {:?}", cmd);
                self.invalidate_card = true;
            } else {
                debug!("SD command {:?} failed with {:?}", cmd, r1);
            }
            Err(Error::CommandError(r1))
        }
    }

    async fn send_frame_and_poll_r1(
        &mut self,
        cmd: Command,
        arg: u32,
        discard_stuff_byte: bool,
    ) -> Result<R1, Error<SPI::Error, CsE>> {
        let [a0, a1, a2, a3] = arg.to_be_bytes();
        let mut frame = [cmd.start_byte(), a0, a1, a2, a3, 0];
        frame[5] = command_crc7(&frame[..5]);

        trace!("TX {:?} arg={:#010x}", cmd, arg);
        self.spi.write(&frame).await.map_err(Error::Spi)?;

        // CMD18 requires discarding one stuff byte before polling R1.
        // On CMD25 aborts, some cards emit R1 immediately with no stuff byte.
        if discard_stuff_byte {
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
        debug!("No response (N_CR) for {:?}", cmd);
        Err(Error::NoResponse)
    }

    async fn send_command(
        &mut self,
        cmd: Command,
        arg: u32,
        wait_ready: bool,
    ) -> Result<R1, Error<SPI::Error, CsE>> {
        if wait_ready {
            self.wait_not_busy(self.config.write_timeout_ms)
                .await
                .inspect_err(|_| warn!("Timed out waiting ready before {:?}", cmd))?;
        }
        self.send_frame_and_poll_r1(cmd, arg, false).await
    }

    async fn send_stop_transmission(
        &mut self,
        discard_stuff_byte: bool,
        busy_timeout_ms: u32,
        allow_end_of_card_err: bool,
    ) -> Result<(), Error<SPI::Error, CsE>> {
        let res = async {
            let r1 = self
                .send_frame_and_poll_r1(Command::StopTransmission, 0, discard_stuff_byte)
                .await?;
            let allowed = if allow_end_of_card_err {
                R1::ADDRESS_ERROR | R1::PARAMETER_ERROR
            } else {
                R1::empty()
            };
            if !(r1 - allowed).is_empty() {
                warn!("CMD12 failed with {:?}", r1);
                return Err(Error::CommandError(r1));
            }
            self.wait_not_busy(busy_timeout_ms)
                .await
                .inspect_err(|_| warn!("Timed out waiting for card ready after CMD12"))
        }
        .await;

        if res.is_err() {
            self.invalidate_card = true;
        }
        res
    }

    async fn wait_for_byte(
        &mut self,
        fast_polls: usize,
        timeout_ms: u32,
        pred: impl Fn(u8) -> bool,
    ) -> Result<u8, Error<SPI::Error, CsE>> {
        for _ in 0..fast_polls {
            let byte = self.read_byte().await?;
            if pred(byte) {
                return Ok(byte);
            }
        }

        let timeout_us = u64::from(timeout_ms) * 1_000;
        let mut elapsed_us = 0u64;
        while elapsed_us < timeout_us {
            let base_step = if elapsed_us < u64::from(SHORT_PHASE_LIMIT_US) {
                SHORT_POLL_US
            } else {
                LONG_POLL_US
            };
            let step_us = (timeout_us - elapsed_us).min(u64::from(base_step)) as u32;
            self.delay.delay_us(step_us).await;
            elapsed_us += u64::from(step_us);

            let byte = self.read_byte().await?;
            if pred(byte) {
                return Ok(byte);
            }
        }
        debug!("SD busy/token poll timed out after {} ms", timeout_ms);
        Err(Error::Timeout)
    }

    async fn wait_not_busy(&mut self, timeout_ms: u32) -> Result<(), Error<SPI::Error, CsE>> {
        self.wait_for_byte(FAST_BUSY_POLLS, timeout_ms, |b| b == DUMMY_BYTE)
            .await?;
        Ok(())
    }

    async fn wait_data_start_token(
        &mut self,
        timeout_ms: u32,
    ) -> Result<(), Error<SPI::Error, CsE>> {
        let byte = self
            .wait_for_byte(FAST_READ_POLLS, timeout_ms, |b| b != DUMMY_BYTE)
            .await?;
        match byte {
            DATA_START_TOKEN => Ok(()),
            // Valid SD data error tokens are 0x01..=0x0F; 0x00 typically indicates a shorted MISO line.
            b if b != 0 && b & 0xF0 == 0 => {
                let token = DataErrorToken::from_bits_truncate(b);
                warn!("SD read data error token: {:?}", token);
                Err(Error::DataError(token))
            }
            b => {
                warn!("SD unexpected data start token: {:#04x}", b);
                Err(Error::UnexpectedResponse(b))
            }
        }
    }

    async fn read_data_packet(&mut self, dst: &mut [u8]) -> Result<(), Error<SPI::Error, CsE>> {
        self.wait_data_start_token(self.config.read_timeout_ms)
            .await?;
        self.read_bytes(dst).await?;
        let mut crc_bytes = [0u8; 2];
        self.read_bytes(&mut crc_bytes).await?;
        if self.config.enable_crc {
            let expected = u16::from_be_bytes(crc_bytes);
            let actual = crc16(dst);
            if actual != expected {
                warn!(
                    "SD read CRC16 mismatch: expected {:#06x}, got {:#06x}",
                    expected, actual
                );
                return Err(Error::CrcMismatch { expected, actual });
            }
        }
        Ok(())
    }

    async fn write_block_payload(
        &mut self,
        token: u8,
        src: &[u8; BLOCK_SIZE],
    ) -> Result<(), Error<SPI::Error, CsE>> {
        // Prepend one DUMMY_BYTE to guarantee N_wr >= 1 clock byte between R1/busy and start token.
        self.spi
            .write(&[DUMMY_BYTE, token])
            .await
            .map_err(Error::Spi)?;
        self.spi.write(src).await.map_err(Error::Spi)?;
        let crc_bytes = if self.config.enable_crc {
            crc16(src).to_be_bytes()
        } else {
            [DUMMY_BYTE, DUMMY_BYTE]
        };
        self.spi.write(&crc_bytes).await.map_err(Error::Spi)?;

        // Poll briefly in case the card emits leading 0xFF bytes before the data response token.
        let mut resp = None;
        for _ in 0..NCR_MAX_BYTES {
            let byte = self.read_byte().await?;
            if byte != DUMMY_BYTE {
                resp = Some(byte);
                break;
            }
        }
        let resp = resp.ok_or_else(|| {
            warn!("No write data response token received");
            Error::NoResponse
        })?;

        match resp & DATA_RESP_MASK {
            DATA_RESP_ACCEPTED => Ok(()),
            DATA_RESP_CRC_ERROR => {
                warn!("SD write rejected: CRC error (token {:#04x})", resp);
                Err(Error::WriteCrcError)
            }
            DATA_RESP_WRITE_ERROR => {
                warn!("SD write rejected: write error (token {:#04x})", resp);
                Err(Error::WriteRejected)
            }
            _ => {
                warn!("SD unexpected write response token: {:#04x}", resp);
                Err(Error::UnexpectedResponse(resp))
            }
        }
    }

    /// Reads a single byte while driving MOSI high (`0xFF`).
    #[inline]
    async fn read_byte(&mut self) -> Result<u8, Error<SPI::Error, CsE>> {
        let mut buf = [DUMMY_BYTE];
        self.spi
            .transfer_in_place(&mut buf)
            .await
            .map_err(Error::Spi)?;
        Ok(buf[0])
    }

    /// Reads into `dst` while driving MOSI high (`0xFF`).
    #[inline]
    async fn read_bytes(&mut self, dst: &mut [u8]) -> Result<(), Error<SPI::Error, CsE>> {
        dst.fill(DUMMY_BYTE);
        self.spi.transfer_in_place(dst).await.map_err(Error::Spi)
    }
}

fn check_acmd_r1<SpiE, CsE>(cmd: Command, r1: R1) -> Result<(), Error<SpiE, CsE>> {
    if r1.contains(R1::ILLEGAL_COMMAND) {
        debug!("Card rejected {:?} with ILLEGAL_COMMAND (unsupported)", cmd);
        Err(Error::UnsupportedCard)
    } else if r1.has_errors() {
        warn!("SD {:?} failed during init with {:?}", cmd, r1);
        Err(Error::CommandError(r1))
    } else {
        Ok(())
    }
}

/// Asynchronous SPI SD card driver.
///
/// Owns an [`SpiBus<u8>`](embedded_hal_async::spi::SpiBus), a chip-select
/// [`OutputPin`](embedded_hal::digital::OutputPin), and a
/// [`DelayNs`](embedded_hal_async::delay::DelayNs) timer.
///
/// # Clock-speed switching
///
/// The SD specification requires a clock frequency of 100–400 kHz during initialization
/// (`CMD0`–`ACMD41`). After [`init()`](Self::init) returns, raise the SPI peripheral frequency
/// (up to 25 MHz) using [`spi_mut()`](Self::spi_mut). Drop back to ≤400 kHz before calling
/// [`init()`](Self::init) again after a power cycle.
///
/// # Cancellation safety
///
/// If a future returned by a bus method is dropped before completing — including during the
/// post-transfer flush, CS de-assertion, or trailing idle clock bytes — a drop guard immediately
/// de-asserts CS high (if still owned) and marks the card uninitialized so subsequent calls return
/// [`Error::NotInitialized`] instead of sending traffic into a desynchronized card. Call
/// [`init()`](Self::init) to recover.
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

#[cfg(feature = "defmt")]
impl<SPI, CS, D> defmt::Format for SdCard<SPI, CS, D> {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(
            fmt,
            "SdCard {{ config: {:?}, card: {:?} }}",
            self.config,
            self.card
        );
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

    /// Returns the driver configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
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

    /// Returns a mutable reference to the underlying SPI bus.
    ///
    /// Useful for changing clock speed after [`init()`](Self::init)
    /// (e.g., `card.spi_mut().set_frequency(25_000_000)` on `embassy-rp`).
    pub fn spi_mut(&mut self) -> &mut SPI {
        &mut self.spi
    }

    /// Marks the driver as uninitialized without issuing any bus traffic.
    ///
    /// Useful if card power was already removed or a card-detect pin indicated removal.
    pub fn mark_uninitialized(&mut self) {
        self.card = None;
    }

    /// Consumes the driver and returns the underlying `(spi, cs, delay)` peripherals.
    ///
    /// For safe hard power-off on `embassy-rp` (where dropping `Spi` does **not** release or
    /// reset its GPIO pins, and dropping `Output`/`Input`/`Flex` resets `pad_ctrl` including
    /// `ISO`/`PDE`), call [`deinit()`](Self::deinit) first, call `into_parts()`, drop `spi`, drive
    /// the reborrowed SCK/MOSI/CS pins low, configure MISO as pull-down input before VCC is cut,
    /// and keep those pin handles alive while power is off.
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

        // 1. Power-on sequence: flush before raising CS, then send ≥74 clocks with CS and MOSI high.
        self.spi.flush().await.map_err(Error::Spi)?;
        self.cs.set_high().map_err(Error::Cs)?;
        let clocks = [DUMMY_BYTE; 10]; // 80 clock cycles
        self.spi.write(&clocks).await.map_err(Error::Spi)?;
        self.spi.flush().await.map_err(Error::Spi)?;

        // 2. Reset card to idle state via CMD0 (with retries on NoResponse or non-idle R1).
        self.reset_to_idle().await?;

        // 3. Send CMD8 (SEND_IF_COND) to distinguish SDv2+ from SDv1.
        let is_v2 = self.probe_if_cond().await?;
        debug!("SD card probe: is_v2={}", is_v2);

        // 4. Poll ACMD41 until the card exits idle state.
        self.wait_acmd41(is_v2).await?;

        // 5. Determine addressing mode via CMD58 (SDv2+).
        let card_type = if is_v2 {
            let ocr = self.read_ocr().await?;
            if (ocr & OCR_POWER_UP_STATUS) == 0 {
                warn!("SD card OCR power-up status bit still clear after ACMD41");
                return Err(Error::Timeout);
            }
            if (ocr & OCR_CCS) != 0 {
                CardType::SdV2HighCapacity
            } else {
                CardType::SdV2StandardCapacity
            }
        } else {
            CardType::SdV1
        };

        // 6. Byte-addressed cards must have block length explicitly set to 512 bytes.
        if !card_type.is_block_addressed() {
            self.send_checked_command(Command::SetBlocklen, BLOCK_SIZE as u32)
                .await?;
        }

        // 7. Enable CRC checking via CMD59(1) when requested (CRC is already off after CMD0).
        if self.config.enable_crc {
            self.send_checked_command(Command::CrcOnOff, 1).await?;
        }

        // 8. Read CSD and CID registers.
        let csd_raw = self.read_register(Command::SendCsd).await?;
        let csd = Csd::parse(csd_raw).ok_or_else(|| {
            warn!("Failed to parse CSD register");
            Error::InvalidCsd
        })?;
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
        self.with_cs(async |s| s.wait_not_busy(s.config.write_timeout_ms).await)
            .await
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
        self.read_blocks_inner(block_address, blocks.iter_mut())
            .await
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
        self.write_blocks_inner(block_address, blocks.iter()).await
    }

    async fn read_blocks_inner<'a>(
        &mut self,
        block_address: u32,
        mut blocks: impl ExactSizeIterator<Item = &'a mut [u8; BLOCK_SIZE]>,
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let info = self.require_card()?;
        let count = blocks.len();
        if count == 0 {
            return Ok(());
        }
        let cmd_addr = Self::check_and_translate_address(info, block_address, count)?;
        let reaches_end = u64::from(block_address) + count as u64 == info.num_blocks();

        self.with_cs(async |s| {
            if count == 1 {
                let r1 = s
                    .send_command(Command::ReadSingleBlock, cmd_addr, true)
                    .await?;
                s.check_r1_ok(Command::ReadSingleBlock, r1)?;
                let dst = blocks.next().expect("count == 1");
                s.read_data_packet(dst).await
            } else {
                let r1 = s
                    .send_command(Command::ReadMultipleBlock, cmd_addr, true)
                    .await?;
                s.check_r1_ok(Command::ReadMultipleBlock, r1)?;

                let mut stream_res = Ok(());
                for dst in blocks {
                    if let Err(e) = s.read_data_packet(dst).await {
                        stream_res = Err(e);
                        break;
                    }
                }

                // Always attempt CMD12 so the card does not remain stuck streaming data.
                // Some cards prefetch past the final block and flag ADDRESS_ERROR/PARAMETER_ERROR.
                // `send_stop_transmission` invalidates the card on any error; `with_cs` also
                // invalidates on any desynchronizing `stream_res` error.
                let stop_res = s
                    .send_stop_transmission(
                        true,
                        s.config.read_timeout_ms,
                        stream_res.is_ok() && reaches_end,
                    )
                    .await;
                stream_res?;
                stop_res
            }
        })
        .await
    }

    async fn write_blocks_inner<'a>(
        &mut self,
        block_address: u32,
        mut blocks: impl ExactSizeIterator<Item = &'a [u8; BLOCK_SIZE]>,
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        let info = self.require_card()?;
        let count = blocks.len();
        if count == 0 {
            return Ok(());
        }
        let cmd_addr = Self::check_and_translate_address(info, block_address, count)?;

        if count == 1 {
            let src = blocks.next().expect("count == 1");
            self.with_cs(async |s| {
                let r1 = s.send_command(Command::WriteBlock, cmd_addr, true).await?;
                s.check_r1_ok(Command::WriteBlock, r1)?;
                s.write_block_payload(DATA_START_TOKEN, src).await?;
                s.wait_not_busy(s.config.write_timeout_ms).await
            })
            .await?;
        } else {
            if self.config.use_pre_erase && count <= ACMD23_MAX_BLOCKS {
                self.send_acmd23(count as u32).await?;
            }

            self.with_cs(async |s| {
                let r1 = s
                    .send_command(Command::WriteMultipleBlock, cmd_addr, true)
                    .await?;
                s.check_r1_ok(Command::WriteMultipleBlock, r1)?;

                let data_res = async {
                    for src in blocks {
                        s.wait_not_busy(s.config.write_timeout_ms).await?;
                        s.write_block_payload(MULTI_WRITE_START_TOKEN, src).await?;
                    }
                    s.wait_not_busy(s.config.write_timeout_ms).await
                }
                .await;

                if let Err(err) = data_res {
                    // Only send CMD12 after clean block-boundary rejections (WriteCrcError /
                    // WriteRejected). For Timeout/Spi/NoResponse/UnexpectedResponse, skip the
                    // second busy-wait and CMD12 so we don't double-wait or inject bytes into a
                    // mid-packet stream; `with_cs` invalidates card state automatically.
                    if matches!(err, Error::WriteCrcError | Error::WriteRejected) {
                        // Per SD spec Section 7.2.4, wait for busy release before issuing CMD12 so
                        // DO=0x00 cannot swallow the command or be mistaken for R1=0x00.
                        if s.wait_not_busy(s.config.write_timeout_ms).await.is_ok() {
                            let _ = s
                                .send_stop_transmission(false, s.config.write_timeout_ms, false)
                                .await;
                        } else {
                            warn!("Card stayed busy before CMD25 abort; invalidating state");
                            s.invalidate_card = true;
                        }
                    }
                    return Err(err);
                }

                // Normal termination: N_wr >= 1 before stop token, N_br >= 1 after stop token.
                // Do not send CMD12 if the post-0xFD busy wait times out; `with_cs` invalidates.
                s.spi
                    .write(&[DUMMY_BYTE, MULTI_WRITE_STOP_TOKEN, DUMMY_BYTE])
                    .await
                    .map_err(Error::Spi)?;
                s.wait_not_busy(s.config.write_timeout_ms).await
            })
            .await?;
        }

        if self.config.verify_write_status {
            self.check_write_status().await?;
        }
        Ok(())
    }

    // -------------------------------------------------------------------------
    // CS-scoped transaction wrapper (cancellation safe)
    // -------------------------------------------------------------------------

    async fn with_cs<T>(
        &mut self,
        f: impl AsyncFnOnce(
            &mut Session<'_, SPI, D, CS::Error>,
        ) -> Result<T, Error<SPI::Error, CS::Error>>,
    ) -> Result<T, Error<SPI::Error, CS::Error>> {
        self.cs.set_low().map_err(Error::Cs)?;

        let mut guard = TransactionGuard {
            cs: Some(&mut self.cs),
            card: &mut self.card,
            armed: true,
        };
        let mut session = Session {
            spi: &mut self.spi,
            delay: &mut self.delay,
            config: self.config,
            invalidate_card: false,
            _cs_err: PhantomData,
        };

        let res = f(&mut session).await;
        let invalidate = session.invalidate_card;
        let flush_before = session
            .spi
            .flush()
            .await
            .map_err(Error::Spi)
            .inspect_err(|_| warn!("SPI flush error before deselect"));

        // Keep `guard` armed through CS high, trailing clocks, and final flush so dropping
        // the future during teardown still invalidates `self.card`.
        let cs_high = guard
            .cs
            .take()
            .expect("guard owns cs")
            .set_high()
            .map_err(Error::Cs)
            .inspect_err(|_| warn!("CS set_high error during deselect"));

        let (trail_write, flush_after) = if cs_high.is_ok() {
            let tw = self
                .spi
                .write(&[DUMMY_BYTE])
                .await
                .map_err(Error::Spi)
                .inspect_err(|_| warn!("SPI trailing clock write error after deselect"));
            let fa = self
                .spi
                .flush()
                .await
                .map_err(Error::Spi)
                .inspect_err(|_| warn!("SPI flush error after deselect"));
            (tw, fa)
        } else {
            (Ok(()), Ok(()))
        };

        // Any bus/framing error or post-init IN_IDLE_STATE invalidates cached card state so the
        // next call returns NotInitialized until `init()` re-synchronizes the card.
        let res_desyncs = matches!(
            res,
            Err(Error::Spi(_)
                | Error::Cs(_)
                | Error::Timeout
                | Error::NoResponse
                | Error::UnexpectedResponse(_))
        ) || matches!(
            res,
            Err(Error::CommandError(r1) | Error::WriteStatusError { r1, .. })
                if r1.contains(R1::IN_IDLE_STATE)
        );
        let teardown_ok = !invalidate
            && !res_desyncs
            && flush_before.is_ok()
            && cs_high.is_ok()
            && trail_write.is_ok()
            && flush_after.is_ok();
        if teardown_ok {
            guard.armed = false;
        }
        drop(guard);

        let out = res?;
        flush_before?;
        cs_high?;
        trail_write?;
        flush_after?;
        Ok(out)
    }

    // -------------------------------------------------------------------------
    // Init & single-command helpers
    // -------------------------------------------------------------------------

    async fn reset_to_idle(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        let mut last_err = Error::NoResponse;
        for attempt in 0..CMD0_MAX_RETRIES {
            let res = self
                .with_cs(async |s| s.send_command(Command::GoIdleState, 0, false).await)
                .await;
            match res {
                Ok(r1) if r1 == R1::IN_IDLE_STATE => return Ok(()),
                Ok(r1) => {
                    trace!("CMD0 attempt {} got {:?}", attempt + 1, r1);
                    last_err = Error::UnexpectedResponse(r1.bits());
                }
                Err(Error::NoResponse) => {
                    trace!("CMD0 attempt {} got NoResponse", attempt + 1);
                    last_err = Error::NoResponse;
                }
                Err(err) => return Err(err),
            }
            if attempt + 1 < CMD0_MAX_RETRIES {
                self.delay.delay_ms(CMD0_RETRY_DELAY_MS).await;
            }
        }
        warn!("CMD0 failed after {} attempts", CMD0_MAX_RETRIES);
        Err(last_err)
    }

    async fn probe_if_cond(&mut self) -> Result<bool, Error<SPI::Error, CS::Error>> {
        let arg = CMD8_VHS_2V7_3V6 | CMD8_CHECK_PATTERN;
        self.with_cs(async |s| {
            let r1 = s.send_command(Command::SendIfCond, arg, true).await?;
            if r1 == R1::IN_IDLE_STATE {
                let mut r7 = [0u8; 4];
                s.read_bytes(&mut r7).await?;
                if (r7[2] & 0x0F) != CMD8_VHS_ECHO {
                    warn!("CMD8 voltage echo mismatch: {:#04x}", r7[2]);
                    return Err(Error::VoltageMismatch);
                }
                if r7[3] != CMD8_CHECK_PATTERN_BYTE {
                    warn!("CMD8 check pattern mismatch: {:#04x}", r7[3]);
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
        })
        .await
    }

    async fn wait_acmd41(&mut self, is_v2: bool) -> Result<(), Error<SPI::Error, CS::Error>> {
        let acmd41_arg = if is_v2 { ACMD41_HCS } else { 0 };
        let timeout_ms = self.config.init_timeout_ms;
        let mut elapsed_ms = 0u32;

        loop {
            let cmd55_r1 = self
                .with_cs(async |s| s.send_command(Command::AppCmd, 0, true).await)
                .await?;
            check_acmd_r1(Command::AppCmd, cmd55_r1)?;

            let r1 = self
                .with_cs(async |s| s.send_command(Command::SdSendOpCond, acmd41_arg, true).await)
                .await?;
            if r1.is_empty() {
                return Ok(());
            }
            check_acmd_r1(Command::SdSendOpCond, r1)?;

            if elapsed_ms >= timeout_ms {
                warn!("ACMD41 init timed out after {} ms", timeout_ms);
                return Err(Error::Timeout);
            }
            let step = ACMD41_POLL_DELAY_MS.min(timeout_ms - elapsed_ms);
            self.delay.delay_ms(step).await;
            elapsed_ms = elapsed_ms.saturating_add(step);
        }
    }

    async fn read_ocr(&mut self) -> Result<u32, Error<SPI::Error, CS::Error>> {
        self.with_cs(async |s| {
            let r1 = s.send_command(Command::ReadOcr, 0, true).await?;
            s.check_r1_ok(Command::ReadOcr, r1)?;
            let mut ocr_bytes = [0u8; 4];
            s.read_bytes(&mut ocr_bytes).await?;
            Ok(u32::from_be_bytes(ocr_bytes))
        })
        .await
    }

    async fn read_register(&mut self, cmd: Command) -> Result<[u8; 16], Error<SPI::Error, CS::Error>> {
        self.with_cs(async |s| {
            let r1 = s.send_command(cmd, 0, true).await?;
            s.check_r1_ok(cmd, r1)?;
            let mut buf = [0u8; 16];
            s.read_data_packet(&mut buf).await?;
            Ok(buf)
        })
        .await
    }

    async fn send_checked_command(
        &mut self,
        cmd: Command,
        arg: u32,
    ) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.with_cs(async |s| {
            let r1 = s.send_command(cmd, arg, true).await?;
            s.check_r1_ok(cmd, r1)
        })
        .await
    }

    async fn send_acmd23(&mut self, count: u32) -> Result<(), Error<SPI::Error, CS::Error>> {
        // Keep CMD55 and ACMD23 under one CS assertion so APP_CMD cannot stay latched on cancel.
        self.with_cs(async |s| {
            let r1 = s.send_command(Command::AppCmd, 0, true).await?;
            s.check_r1_ok(Command::AppCmd, r1)?;
            let r1 = s
                .send_command(Command::SetWrBlkEraseCount, count, true)
                .await?;
            if r1 == R1::ILLEGAL_COMMAND {
                debug!("ACMD23 not supported by card, continuing without pre-erase");
                return Ok(());
            }
            s.check_r1_ok(Command::SetWrBlkEraseCount, r1)
        })
        .await
    }

    async fn check_write_status(&mut self) -> Result<(), Error<SPI::Error, CS::Error>> {
        self.with_cs(async |s| {
            let r1 = s.send_command(Command::SendStatus, 0, true).await?;
            let status = R2Status::from_bits_retain(s.read_byte().await?);
            if r1.contains(R1::IN_IDLE_STATE) {
                warn!("SD card returned IN_IDLE_STATE on CMD13");
                s.invalidate_card = true;
            }
            if !r1.is_empty() || !status.is_empty() {
                warn!("CMD13 post-write status error: r1={:?}, status={:?}", r1, status);
                return Err(Error::WriteStatusError { r1, status });
            }
            Ok(())
        })
        .await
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
        if end > info.num_blocks() || end > u64::from(u32::MAX) + 1 {
            return Err(Error::AddressOutOfRange);
        }

        if info.card_type.is_block_addressed() {
            Ok(block_address)
        } else {
            // `end <= u32::MAX + 1` ensures `(end - 1) * BLOCK_SIZE` cannot overflow `u64`.
            let last_byte = (end - 1) * (BLOCK_SIZE as u64);
            if last_byte > u64::from(u32::MAX) {
                return Err(Error::AddressOutOfRange);
            }
            Ok((start * (BLOCK_SIZE as u64)) as u32)
        }
    }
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
        self.read_blocks_inner(block_address, data.iter_mut().map(|b| &mut **b))
            .await
    }

    async fn write(
        &mut self,
        block_address: u32,
        data: &[Aligned<Self::Align, [u8; BLOCK_SIZE]>],
    ) -> Result<(), Self::Error> {
        self.write_blocks_inner(block_address, data.iter().map(|b| &**b))
            .await
    }

    async fn size(&mut self) -> Result<u64, Self::Error> {
        self.size_bytes().ok_or(Error::NotInitialized)
    }
}
