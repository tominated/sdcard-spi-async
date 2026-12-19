use std::cell::RefCell;
use std::collections::VecDeque;
use std::future::Future;
use std::pin::pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use aligned::{A1, Aligned};
use block_device_driver::BlockDevice;
use embedded_hal::digital::{Error as DigitalError, ErrorKind as DigitalErrorKind, ErrorType as DigitalErrorType, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Error as SpiError, ErrorKind as SpiErrorKind, ErrorType as SpiErrorType, SpiBus};
use sdcard_spi_async::{BLOCK_SIZE, CardType, Config, DataErrorToken, Error, R1, R2Status, SdCard};

// -----------------------------------------------------------------------------
// Minimal std executor (no extra dev-dependencies needed)
// -----------------------------------------------------------------------------

fn block_on<F: Future>(fut: F) -> F::Output {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = pin!(fut);
    match fut.as_mut().poll(&mut cx) {
        Poll::Ready(out) => out,
        Poll::Pending => panic!("unexpected Poll::Pending from synchronous mock future"),
    }
}

// -----------------------------------------------------------------------------
// Fallible mock error types
// -----------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MockSpiError;

impl SpiError for MockSpiError {
    fn kind(&self) -> SpiErrorKind {
        SpiErrorKind::Other
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MockCsError;

impl DigitalError for MockCsError {
    fn kind(&self) -> DigitalErrorKind {
        DigitalErrorKind::Other
    }
}

// -----------------------------------------------------------------------------
// Local CRC helpers for mock verification
// -----------------------------------------------------------------------------

fn mock_crc7(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc ^= 0x89;
            }
            crc <<= 1;
        }
    }
    ((crc >> 1) << 1) | 0x01
}

fn mock_crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            if crc & 0x8000 != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

// -----------------------------------------------------------------------------
// Mock SD card configuration & state machine
// -----------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MockCardKind {
    SdV2HighCapacity,
    SdV2StandardCapacity,
    SdV1,
    MmcUnsupported,
}

#[derive(Debug, Clone)]
enum CardPhase {
    Idle,
    ReceivingCmd(Vec<u8>),
    SendingResponse {
        queue: VecDeque<u8>,
        next: Option<Box<CardPhase>>,
    },
    /// Waiting for data block during CMD24 / CMD25. Enforces `N_wr >= 1` (`0xFF` seen first).
    WaitingWriteToken {
        multi: bool,
        lba: u32,
        buf: Vec<u8>,
        seen_nwr_dummy: bool,
    },
    /// Receiving 512-byte payload + 2-byte CRC16.
    ReceivingWriteData {
        multi: bool,
        lba: u32,
        buf: Vec<u8>,
    },
    /// After a rejected block in CMD25, card requires CMD12 before returning to Idle.
    WaitingWriteAbort {
        cmd_buf: Vec<u8>,
    },
    /// Busy emitting 0x00 bytes until `elapsed_us >= until_us` and `bytes_remaining == 0`.
    BusyUntil {
        bytes_remaining: usize,
        until_us: u64,
        after: Option<Box<CardPhase>>,
    },
    /// Streaming blocks for CMD18 (waits for CMD12 to exit).
    MultiRead {
        next_lba: u32,
        queue: VecDeque<u8>,
        cmd_buf: Vec<u8>,
    },
}

#[derive(Debug, Clone)]
struct MockConfig {
    kind: MockCardKind,
    num_blocks: usize,
    cmd0_no_response_attempts: usize,
    acmd41_idle_polls: usize,
    ncr_delay_bytes: usize,
    cmd12_busy_bytes: usize,
    cmd12_stuff_byte_on_write_abort: bool,
    cmd12_end_of_card_r1: Option<u8>,
    cmd12_fail_with_no_response: bool,
    acmd23_illegal: bool,
    nbr_delay_after_stop_token: usize,
    write_resp_delay_bytes: usize,
    cmd8_voltage_byte: u8,
    cmd8_pattern_byte: u8,
    corrupt_read_crc: bool,
    corrupt_reg_crc: bool,
    read_error_token: Option<u8>,
    read_raw_token_override: Option<u8>,
    write_reject_token: Option<u8>,
    write_reject_on_block_index: Option<usize>,
    cmd13_status: u8,
    read_delay_bytes: usize,
    write_busy_bytes: usize,
    write_busy_duration_us: u64,
    read_hang_forever: bool,
    acmd41_hang_forever: bool,
    write_hang_forever: bool,
    inject_idle_on_next_cmd: bool,
    yield_on_next_delay: bool,
    yield_on_trail_write: bool,
    fail_spi_flush_on_call: Option<usize>,
    fail_spi_write_on_call: Option<usize>,
    fail_spi_transfer_on_call: Option<usize>,
    yield_on_flush_call: Option<usize>,
    fail_cs_high: bool,
    csd_raw: [u8; 16],
    cid_raw: [u8; 16],
}

impl MockConfig {
    fn new(kind: MockCardKind, num_blocks: usize) -> Self {
        let mut csd_raw = [0u8; 16];
        match kind {
            MockCardKind::SdV2HighCapacity => {
                // CSD v2: C_SIZE = (num_blocks / 1024) - 1
                let c_size = (num_blocks as u32 / 1024).saturating_sub(1);
                set_reg_bits(&mut csd_raw, 127, 126, 1);
                set_reg_bits(&mut csd_raw, 69, 48, c_size);
            }
            MockCardKind::SdV2StandardCapacity
            | MockCardKind::SdV1
            | MockCardKind::MmcUnsupported => {
                // CSD v1: READ_BL_LEN = 9 (512B), C_SIZE_MULT = 0 (mult = 4 => 2048B/unit)
                assert!(
                    num_blocks.is_multiple_of(4) && num_blocks >= 4,
                    "SDSC mock num_blocks must be a positive multiple of 4"
                );
                let c_size = (num_blocks as u32 / 4) - 1;
                set_reg_bits(&mut csd_raw, 127, 126, 0);
                set_reg_bits(&mut csd_raw, 83, 80, 9);
                set_reg_bits(&mut csd_raw, 73, 62, c_size);
                set_reg_bits(&mut csd_raw, 49, 47, 0);
            }
        }

        let mut cid_raw = [
            0x03, b'S', b'D', b'T', b'E', b'S', b'T', b'1', 0x10, 0xDE, 0xAD, 0xBE, 0xEF, 0x00,
            0x00, 0x01,
        ];
        set_reg_bits(&mut cid_raw, 19, 8, (26 << 4) | 12); // Dec 2026

        Self {
            kind,
            num_blocks,
            cmd0_no_response_attempts: 0,
            acmd41_idle_polls: 2,
            ncr_delay_bytes: 0,
            cmd12_busy_bytes: 0,
            cmd12_stuff_byte_on_write_abort: false,
            cmd12_end_of_card_r1: None,
            cmd12_fail_with_no_response: false,
            acmd23_illegal: false,
            nbr_delay_after_stop_token: 0,
            write_resp_delay_bytes: 0,
            cmd8_voltage_byte: 0x01,
            cmd8_pattern_byte: 0xAA,
            corrupt_read_crc: false,
            corrupt_reg_crc: false,
            read_error_token: None,
            read_raw_token_override: None,
            write_reject_token: None,
            write_reject_on_block_index: None,
            cmd13_status: 0,
            read_delay_bytes: 0,
            write_busy_bytes: 0,
            write_busy_duration_us: 0,
            read_hang_forever: false,
            acmd41_hang_forever: false,
            write_hang_forever: false,
            inject_idle_on_next_cmd: false,
            yield_on_next_delay: false,
            yield_on_trail_write: false,
            fail_spi_flush_on_call: None,
            fail_spi_write_on_call: None,
            fail_spi_transfer_on_call: None,
            yield_on_flush_call: None,
            fail_cs_high: false,
            csd_raw,
            cid_raw,
        }
    }
}

fn set_reg_bits(raw: &mut [u8; 16], msb: u8, lsb: u8, value: u32) {
    for bit in lsb..=msb {
        let shift = bit - lsb;
        let bit_val = ((value >> shift) & 1) as u8;
        let byte_idx = (127 - bit) as usize / 8;
        let bit_in_byte = bit % 8;
        raw[byte_idx] &= !(1 << bit_in_byte);
        raw[byte_idx] |= bit_val << bit_in_byte;
    }
}

struct MockState {
    cfg: MockConfig,
    storage: Vec<u8>,
    cs_high: bool,
    ever_selected: bool,
    clocks_while_cs_high: usize,
    trailing_clocks_since_cs_high: usize,
    seen_cmd0: bool,
    cmd0_attempts: usize,
    in_idle: bool,
    acmd_next: bool,
    acmd41_count: usize,
    crc_enabled: bool,
    block_len: u32,
    write_block_idx: usize,
    phase: CardPhase,
    elapsed_us: u64,
    commands_seen: Vec<(u8, u32)>,
    last_pre_erase_count: Option<u32>,
    flush_count: usize,
    write_count: usize,
    transfer_count: usize,
    pending_external_busy_until_us: Option<u64>,
    saw_cmd12_stuff_byte_check: bool,
    yielded_once: bool,
    yielded_trail_once: bool,
    yielded_flush_once: bool,
    saw_trail_write_after_cs_high_err: bool,
}

impl MockState {
    fn new(cfg: MockConfig) -> Self {
        let storage = vec![0u8; cfg.num_blocks * BLOCK_SIZE];
        Self {
            cfg,
            storage,
            cs_high: true,
            ever_selected: false,
            clocks_while_cs_high: 0,
            trailing_clocks_since_cs_high: 0,
            seen_cmd0: false,
            cmd0_attempts: 0,
            in_idle: true,
            acmd_next: false,
            acmd41_count: 0,
            crc_enabled: false,
            block_len: 512,
            write_block_idx: 0,
            phase: CardPhase::Idle,
            elapsed_us: 0,
            commands_seen: Vec::new(),
            last_pre_erase_count: None,
            flush_count: 0,
            write_count: 0,
            transfer_count: 0,
            pending_external_busy_until_us: None,
            saw_cmd12_stuff_byte_check: false,
            yielded_once: false,
            yielded_trail_once: false,
            yielded_flush_once: false,
            saw_trail_write_after_cs_high_err: false,
        }
    }

    fn set_cs(&mut self, high: bool) {
        if self.cs_high == high {
            return;
        }
        self.cs_high = high;
        if high {
            self.trailing_clocks_since_cs_high = 0;
        } else {
            if self.ever_selected {
                assert!(
                    self.trailing_clocks_since_cs_high >= 8,
                    "expected >=8 trailing clock bits after CS high before re-selecting (got {})",
                    self.trailing_clocks_since_cs_high
                );
            }
            self.ever_selected = true;
            if let Some(until_us) = self.pending_external_busy_until_us.take()
                && self.elapsed_us < until_us
            {
                self.phase = CardPhase::BusyUntil {
                    bytes_remaining: usize::MAX,
                    until_us,
                    after: None,
                };
            }
        }
    }

    fn transfer_byte(&mut self, mosi: u8) -> u8 {
        if self.cs_high {
            assert_eq!(mosi, 0xFF, "MOSI must be 0xFF while CS is high");
            self.clocks_while_cs_high += 8;
            self.trailing_clocks_since_cs_high += 8;
            return 0xFF;
        }

        let current = std::mem::replace(&mut self.phase, CardPhase::Idle);
        match current {
            CardPhase::Idle => {
                if mosi == 0xFF {
                    self.phase = CardPhase::Idle;
                    0xFF
                } else {
                    assert_eq!(mosi & 0xC0, 0x40, "command start byte must have 01xxxxxx");
                    self.phase = CardPhase::ReceivingCmd(vec![mosi]);
                    0xFF
                }
            }
            CardPhase::ReceivingCmd(mut bytes) => {
                bytes.push(mosi);
                if bytes.len() == 6 {
                    self.handle_command(&bytes);
                } else {
                    self.phase = CardPhase::ReceivingCmd(bytes);
                }
                0xFF
            }
            CardPhase::SendingResponse { mut queue, next } => {
                let out = queue.pop_front().unwrap_or(0xFF);
                if queue.is_empty() {
                    self.phase = next.map(|b| *b).unwrap_or(CardPhase::Idle);
                } else {
                    self.phase = CardPhase::SendingResponse { queue, next };
                }
                out
            }
            CardPhase::BusyUntil {
                mut bytes_remaining,
                until_us,
                after,
            } => {
                let time_done = self.elapsed_us >= until_us;
                if bytes_remaining > 0 && bytes_remaining != usize::MAX {
                    bytes_remaining -= 1;
                }
                let bytes_done = bytes_remaining == 0;
                if (time_done && bytes_done)
                    || (until_us > 0 && time_done && bytes_remaining == usize::MAX)
                {
                    self.phase = after.map(|b| *b).unwrap_or(CardPhase::Idle);
                    0xFF
                } else {
                    self.phase = CardPhase::BusyUntil {
                        bytes_remaining,
                        until_us,
                        after,
                    };
                    0x00
                }
            }
            CardPhase::WaitingWriteToken {
                multi,
                lba,
                buf,
                seen_nwr_dummy,
            } => {
                if mosi == 0xFF {
                    self.phase = CardPhase::WaitingWriteToken {
                        multi,
                        lba,
                        buf,
                        seen_nwr_dummy: true,
                    };
                    return 0xFF;
                }
                assert!(
                    seen_nwr_dummy,
                    "SD spec requires N_wr >= 1 dummy byte (0xFF) before write token {mosi:#04x}"
                );
                if !multi && mosi == 0xFE {
                    self.phase = CardPhase::ReceivingWriteData { multi, lba, buf };
                    return 0xFF;
                }
                if multi && mosi == 0xFC {
                    self.phase = CardPhase::ReceivingWriteData { multi, lba, buf };
                    return 0xFF;
                }
                if multi && mosi == 0xFD {
                    let after_busy = Box::new(self.make_write_busy_phase(None));
                    if self.cfg.nbr_delay_after_stop_token > 0 {
                        let mut q = VecDeque::new();
                        q.extend(std::iter::repeat_n(0xFF, self.cfg.nbr_delay_after_stop_token));
                        self.phase = CardPhase::SendingResponse {
                            queue: q,
                            next: Some(after_busy),
                        };
                    } else {
                        self.phase = *after_busy;
                    }
                    return 0xFF;
                }
                panic!("unexpected write token: {mosi:#04x}");
            }
            CardPhase::ReceivingWriteData {
                multi,
                lba,
                mut buf,
            } => {
                buf.push(mosi);
                if buf.len() == BLOCK_SIZE + 2 {
                    let data = &buf[..BLOCK_SIZE];
                    let crc_rx = u16::from_be_bytes([buf[BLOCK_SIZE], buf[BLOCK_SIZE + 1]]);
                    let idx = self.write_block_idx;
                    self.write_block_idx += 1;

                    let forced_reject = match self.cfg.write_reject_on_block_index {
                        Some(target) if target == idx => self.cfg.write_reject_token,
                        Some(_) => None,
                        None => self.cfg.write_reject_token,
                    };

                    let resp_token = if let Some(tok) = forced_reject {
                        tok
                    } else if self.crc_enabled && mock_crc16(data) != crc_rx {
                        0x0B // CRC error token
                    } else {
                        let start = lba as usize * BLOCK_SIZE;
                        self.storage[start..start + BLOCK_SIZE].copy_from_slice(data);
                        0x05 // Accepted
                    };

                    let next = if multi {
                        if resp_token == 0x05 {
                            Some(Box::new(CardPhase::WaitingWriteToken {
                                multi: true,
                                lba: lba + 1,
                                buf: Vec::with_capacity(BLOCK_SIZE + 2),
                                seen_nwr_dummy: false,
                            }))
                        } else {
                            // Real SD cards stay in CMD25 mode on write error until CMD12 arrives.
                            Some(Box::new(CardPhase::WaitingWriteAbort {
                                cmd_buf: Vec::new(),
                            }))
                        }
                    } else {
                        None
                    };
                    let after_resp = self.make_write_busy_phase(next);
                    let mut q = VecDeque::new();
                    q.extend(std::iter::repeat_n(0xFF, self.cfg.write_resp_delay_bytes));
                    q.push_back(resp_token);
                    self.phase = CardPhase::SendingResponse {
                        queue: q,
                        next: Some(Box::new(after_resp)),
                    };
                } else {
                    self.phase = CardPhase::ReceivingWriteData { multi, lba, buf };
                }
                0xFF
            }
            CardPhase::WaitingWriteAbort { mut cmd_buf } => {
                if !cmd_buf.is_empty() || mosi != 0xFF {
                    cmd_buf.push(mosi);
                    if cmd_buf.len() == 6 {
                        self.handle_cmd12(&cmd_buf, true, false);
                        return 0xFF;
                    }
                }
                self.phase = CardPhase::WaitingWriteAbort { cmd_buf };
                0xFF
            }
            CardPhase::MultiRead {
                mut next_lba,
                mut queue,
                mut cmd_buf,
            } => {
                if !cmd_buf.is_empty() || mosi != 0xFF {
                    cmd_buf.push(mosi);
                    if cmd_buf.len() == 6 {
                        let reached_end = (next_lba as usize) >= self.cfg.num_blocks;
                        self.handle_cmd12(&cmd_buf, false, reached_end);
                        return 0xFF;
                    }
                    self.phase = CardPhase::MultiRead {
                        next_lba,
                        queue,
                        cmd_buf,
                    };
                    return 0xFF;
                }

                if queue.is_empty() {
                    if self.cfg.read_hang_forever {
                        self.phase = CardPhase::MultiRead {
                            next_lba,
                            queue,
                            cmd_buf,
                        };
                        return 0xFF;
                    }
                    if let Some(raw) = self.cfg.read_raw_token_override {
                        queue.push_back(raw);
                    } else if let Some(err) = self.cfg.read_error_token {
                        queue.push_back(err);
                    } else if (next_lba as usize) >= self.cfg.num_blocks {
                        queue.push_back(DataErrorToken::OUT_OF_RANGE.bits());
                    } else {
                        for _ in 0..self.cfg.read_delay_bytes {
                            queue.push_back(0xFF);
                        }
                        self.push_read_block(&mut queue, next_lba);
                        next_lba += 1;
                    }
                }
                let out = queue.pop_front().unwrap_or(0xFF);
                self.phase = CardPhase::MultiRead {
                    next_lba,
                    queue,
                    cmd_buf,
                };
                out
            }
        }
    }

    fn handle_cmd12(&mut self, frame: &[u8], is_write_abort: bool, reached_end: bool) {
        let cmd_idx = frame[0] & 0x3F;
        let arg = u32::from_be_bytes([frame[1], frame[2], frame[3], frame[4]]);
        assert_eq!(cmd_idx, 12, "expected CMD12 to abort multi-block transfer");
        assert_eq!(arg, 0, "CMD12 argument must be 0");
        if self.crc_enabled {
            let expected = mock_crc7(&frame[..5]);
            assert_eq!(frame[5], expected, "bad CRC7 for CMD12");
        }
        self.commands_seen.push((12, arg));

        if self.cfg.cmd12_fail_with_no_response {
            self.phase = CardPhase::Idle;
            return;
        }

        let mut q = VecDeque::new();
        if !is_write_abort {
            // Non-0xFF stuff byte (MSB=0) so a driver that forgets to discard it fails immediately.
            q.push_back(0x7F);
            self.saw_cmd12_stuff_byte_check = true;
        } else if self.cfg.cmd12_stuff_byte_on_write_abort {
            q.push_back(0x7F);
        }

        let r1 = if !is_write_abort && reached_end {
            self.cfg.cmd12_end_of_card_r1.unwrap_or(0x00)
        } else {
            0x00
        };
        q.push_back(r1);
        let after = if self.cfg.cmd12_busy_bytes > 0 {
            Some(Box::new(CardPhase::BusyUntil {
                bytes_remaining: self.cfg.cmd12_busy_bytes,
                until_us: self.elapsed_us,
                after: None,
            }))
        } else {
            None
        };
        self.phase = CardPhase::SendingResponse { queue: q, next: after };
    }

    fn make_write_busy_phase(&self, after: Option<Box<CardPhase>>) -> CardPhase {
        if self.cfg.write_hang_forever {
            CardPhase::BusyUntil {
                bytes_remaining: usize::MAX,
                until_us: u64::MAX,
                after,
            }
        } else if self.cfg.write_busy_bytes > 0 || self.cfg.write_busy_duration_us > 0 {
            CardPhase::BusyUntil {
                bytes_remaining: self.cfg.write_busy_bytes,
                until_us: self.elapsed_us + self.cfg.write_busy_duration_us,
                after,
            }
        } else {
            after.map(|b| *b).unwrap_or(CardPhase::Idle)
        }
    }

    fn push_read_block(&self, queue: &mut VecDeque<u8>, lba: u32) {
        let start = lba as usize * BLOCK_SIZE;
        let data = &self.storage[start..start + BLOCK_SIZE];
        let mut crc = mock_crc16(data);
        if self.cfg.corrupt_read_crc {
            crc ^= 0xFFFF;
        }
        queue.push_back(0xFE);
        queue.extend(data.iter().copied());
        queue.extend(crc.to_be_bytes());
    }

    fn translate_addr(&self, arg: u32) -> u32 {
        match self.cfg.kind {
            MockCardKind::SdV2HighCapacity => arg,
            MockCardKind::SdV2StandardCapacity
            | MockCardKind::SdV1
            | MockCardKind::MmcUnsupported => {
                assert_eq!(
                    arg % BLOCK_SIZE as u32,
                    0,
                    "byte address must be 512-byte aligned"
                );
                arg / BLOCK_SIZE as u32
            }
        }
    }

    fn handle_command(&mut self, frame: &[u8]) {
        let cmd = frame[0] & 0x3F;
        let arg = u32::from_be_bytes([frame[1], frame[2], frame[3], frame[4]]);
        let rx_crc = frame[5];

        if cmd == 0 || cmd == 8 || self.crc_enabled {
            let expected = mock_crc7(&frame[..5]);
            assert_eq!(
                rx_crc, expected,
                "bad CRC7 for CMD{cmd}: got {rx_crc:#04x}, expected {expected:#04x}"
            );
        }

        if cmd == 0 {
            assert!(
                self.clocks_while_cs_high >= 74,
                "SD spec requires >=74 CS-high clocks before CMD0 (got {})",
                self.clocks_while_cs_high
            );
            self.cmd0_attempts += 1;
            self.commands_seen.push((cmd, arg));
            if self.cmd0_attempts <= self.cfg.cmd0_no_response_attempts {
                self.phase = CardPhase::Idle;
                return;
            }
            self.seen_cmd0 = true;
            self.in_idle = true;
            self.acmd_next = false;
            self.acmd41_count = 0;
            self.crc_enabled = false;
            self.queue_r1(R1::IN_IDLE_STATE.bits(), None);
            return;
        }

        assert!(self.seen_cmd0, "CMD{cmd} sent before CMD0");

        if self.cfg.inject_idle_on_next_cmd {
            self.cfg.inject_idle_on_next_cmd = false;
            self.commands_seen.push((cmd, arg));
            self.queue_r1(R1::IN_IDLE_STATE.bits(), None);
            return;
        }

        let is_acmd = self.acmd_next;
        self.acmd_next = false;
        self.commands_seen.push((cmd, arg));

        if is_acmd {
            match cmd {
                41 => {
                    let expected_arg = if self.cfg.kind == MockCardKind::SdV1 {
                        0
                    } else {
                        1 << 30 // HCS
                    };
                    assert_eq!(arg, expected_arg, "unexpected ACMD41 arg");
                    self.acmd41_count += 1;
                    if self.cfg.acmd41_hang_forever
                        || self.acmd41_count <= self.cfg.acmd41_idle_polls
                    {
                        self.queue_r1(R1::IN_IDLE_STATE.bits(), None);
                    } else {
                        self.in_idle = false;
                        self.queue_r1(0x00, None);
                    }
                }
                23 => {
                    if self.cfg.acmd23_illegal {
                        self.queue_r1(R1::ILLEGAL_COMMAND.bits(), None);
                    } else {
                        self.last_pre_erase_count = Some(arg);
                        self.queue_r1(0x00, None);
                    }
                }
                _ => self.queue_r1(R1::ILLEGAL_COMMAND.bits(), None),
            }
            return;
        }

        match cmd {
            8 => {
                assert_eq!(arg, 0x0000_01AA, "CMD8 argument must be 0x0000_01AA");
                if self.cfg.kind == MockCardKind::SdV1 {
                    self.queue_r1((R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND).bits(), None);
                } else {
                    self.queue_response(
                        &[
                            R1::IN_IDLE_STATE.bits(),
                            0x00,
                            0x00,
                            self.cfg.cmd8_voltage_byte,
                            self.cfg.cmd8_pattern_byte,
                        ],
                        None,
                    );
                }
            }
            55 => {
                if self.cfg.kind == MockCardKind::MmcUnsupported {
                    self.queue_r1((R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND).bits(), None);
                } else {
                    self.acmd_next = true;
                    self.queue_r1(
                        if self.in_idle {
                            R1::IN_IDLE_STATE.bits()
                        } else {
                            0x00
                        },
                        None,
                    );
                }
            }
            58 => {
                let mut ocr: u32 = 0x80FF_8000;
                if self.cfg.kind == MockCardKind::SdV2HighCapacity {
                    ocr |= 1 << 30;
                }
                let [o0, o1, o2, o3] = ocr.to_be_bytes();
                self.queue_response(&[0x00, o0, o1, o2, o3], None);
            }
            16 => {
                self.block_len = arg;
                self.queue_r1(0x00, None);
            }
            59 => {
                self.crc_enabled = arg != 0;
                self.queue_r1(0x00, None);
            }
            9 | 10 => {
                let reg = if cmd == 9 {
                    self.cfg.csd_raw
                } else {
                    self.cfg.cid_raw
                };
                let mut crc = mock_crc16(&reg);
                if self.cfg.corrupt_reg_crc {
                    crc ^= 0xFFFF;
                }
                let mut bytes = Vec::with_capacity(20);
                bytes.push(0x00);
                bytes.push(0xFE);
                bytes.extend(reg);
                bytes.extend(crc.to_be_bytes());
                self.queue_response(&bytes, None);
            }
            13 => {
                self.queue_response(&[0x00, self.cfg.cmd13_status], None);
            }
            17 => {
                let lba = self.translate_addr(arg);
                let mut q = VecDeque::new();
                q.extend(std::iter::repeat_n(0xFF, self.cfg.ncr_delay_bytes));
                q.push_back(0x00);
                if self.cfg.read_hang_forever {
                    q.extend(std::iter::repeat_n(0xFF, 8));
                    self.phase = CardPhase::SendingResponse {
                        queue: q,
                        next: None,
                    };
                    return;
                }
                if let Some(raw) = self.cfg.read_raw_token_override {
                    q.push_back(raw);
                } else if let Some(err) = self.cfg.read_error_token {
                    q.push_back(err);
                } else {
                    q.extend(std::iter::repeat_n(0xFF, self.cfg.read_delay_bytes));
                    self.push_read_block(&mut q, lba);
                }
                self.phase = CardPhase::SendingResponse {
                    queue: q,
                    next: None,
                };
            }
            18 => {
                let lba = self.translate_addr(arg);
                let next = Box::new(CardPhase::MultiRead {
                    next_lba: lba,
                    queue: VecDeque::new(),
                    cmd_buf: Vec::new(),
                });
                self.queue_r1(0x00, Some(next));
            }
            24 => {
                let lba = self.translate_addr(arg);
                self.write_block_idx = 0;
                self.queue_r1(
                    0x00,
                    Some(Box::new(CardPhase::WaitingWriteToken {
                        multi: false,
                        lba,
                        buf: Vec::with_capacity(BLOCK_SIZE + 2),
                        seen_nwr_dummy: false,
                    })),
                );
            }
            25 => {
                let lba = self.translate_addr(arg);
                self.write_block_idx = 0;
                self.queue_r1(
                    0x00,
                    Some(Box::new(CardPhase::WaitingWriteToken {
                        multi: true,
                        lba,
                        buf: Vec::with_capacity(BLOCK_SIZE + 2),
                        seen_nwr_dummy: false,
                    })),
                );
            }
            _ => self.queue_r1(R1::ILLEGAL_COMMAND.bits(), None),
        }
    }

    fn queue_r1(&mut self, r1: u8, next: Option<Box<CardPhase>>) {
        self.queue_response(&[r1], next);
    }

    fn queue_response(&mut self, bytes: &[u8], next: Option<Box<CardPhase>>) {
        let mut q = VecDeque::with_capacity(self.cfg.ncr_delay_bytes + bytes.len());
        q.extend(std::iter::repeat_n(0xFF, self.cfg.ncr_delay_bytes));
        q.extend(bytes.iter().copied());
        self.phase = CardPhase::SendingResponse { queue: q, next };
    }
}

struct MockSpi(Rc<RefCell<MockState>>);
struct MockCs(Rc<RefCell<MockState>>);
struct MockDelay(Rc<RefCell<MockState>>);

impl SpiErrorType for MockSpi {
    type Error = MockSpiError;
}

/// Future that yields `Poll::Pending` once before completing, for testing cancellation safety.
struct YieldOnce;
impl Future for YieldOnce {
    type Output = ();
    fn poll(self: std::pin::Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        Poll::Pending
    }
}

impl SpiBus<u8> for MockSpi {
    async fn read(&mut self, _words: &mut [u8]) -> Result<(), Self::Error> {
        panic!("driver must not call SpiBus::read (MOSI must stay 0xFF)");
    }

    async fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        let should_yield = {
            let mut st = self.0.borrow_mut();
            st.write_count += 1;
            if st.cfg.fail_spi_write_on_call == Some(st.write_count) {
                return Err(MockSpiError);
            }
            if st.cs_high && st.cfg.fail_cs_high {
                st.saw_trail_write_after_cs_high_err = true;
            }
            if st.cs_high && st.cfg.yield_on_trail_write && !st.yielded_trail_once {
                st.yielded_trail_once = true;
                true
            } else {
                for &b in words {
                    st.transfer_byte(b);
                }
                false
            }
        };
        if should_yield {
            YieldOnce.await;
        }
        Ok(())
    }

    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        let len = read.len().max(write.len());
        for i in 0..len {
            let mosi = write.get(i).copied().unwrap_or(0xFF);
            let miso = st.transfer_byte(mosi);
            if let Some(dst) = read.get_mut(i) {
                *dst = miso;
            }
        }
        Ok(())
    }

    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        st.transfer_count += 1;
        if st.cfg.fail_spi_transfer_on_call == Some(st.transfer_count) {
            return Err(MockSpiError);
        }
        for w in words.iter_mut() {
            *w = st.transfer_byte(*w);
        }
        Ok(())
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        let (should_yield, should_fail) = {
            let mut st = self.0.borrow_mut();
            st.flush_count += 1;
            let fail = st.cfg.fail_spi_flush_on_call == Some(st.flush_count);
            let yld = st.cfg.yield_on_flush_call == Some(st.flush_count) && !st.yielded_flush_once;
            if yld {
                st.yielded_flush_once = true;
            }
            (yld, fail)
        };
        if should_yield {
            YieldOnce.await;
        }
        if should_fail {
            return Err(MockSpiError);
        }
        Ok(())
    }
}

impl DigitalErrorType for MockCs {
    type Error = MockCsError;
}

impl OutputPin for MockCs {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.0.borrow_mut().set_cs(false);
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        if st.cfg.fail_cs_high {
            return Err(MockCsError);
        }
        st.set_cs(true);
        Ok(())
    }
}

impl DelayNs for MockDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().elapsed_us += u64::from(ns).div_ceil(1_000);
    }

    async fn delay_us(&mut self, us: u32) {
        let should_yield = {
            let mut st = self.0.borrow_mut();
            st.elapsed_us += u64::from(us);
            if st.cfg.yield_on_next_delay && !st.yielded_once {
                st.yielded_once = true;
                true
            } else {
                false
            }
        };
        if should_yield {
            YieldOnce.await;
        }
    }

    async fn delay_ms(&mut self, ms: u32) {
        self.0.borrow_mut().elapsed_us += u64::from(ms) * 1_000;
    }
}

fn make_card(
    mock_cfg: MockConfig,
    drv_cfg: Config,
) -> (SdCard<MockSpi, MockCs, MockDelay>, Rc<RefCell<MockState>>) {
    let state = Rc::new(RefCell::new(MockState::new(mock_cfg)));
    let card = SdCard::new_with_config(
        MockSpi(Rc::clone(&state)),
        MockCs(Rc::clone(&state)),
        MockDelay(Rc::clone(&state)),
        drv_cfg,
    );
    (card, state)
}

fn pattern_block(seed: u8) -> [u8; BLOCK_SIZE] {
    let mut b = [0u8; BLOCK_SIZE];
    for (i, byte) in b.iter_mut().enumerate() {
        *byte = seed.wrapping_add(i as u8);
    }
    b
}

// -----------------------------------------------------------------------------
// Integration tests
// -----------------------------------------------------------------------------

#[test]
fn init_sdhc_and_report_metadata() {
    let mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    let (mut card, state) = make_card(mock_cfg, Config::default());

    assert!(!card.is_initialized());
    assert_eq!(card.card_info(), None);

    let info = block_on(card.init()).expect("init should succeed");
    assert!(card.is_initialized());
    assert_eq!(info.card_type, CardType::SdV2HighCapacity);
    assert_eq!(info.num_blocks(), 1024);
    assert_eq!(info.size_bytes(), 1024 * 512);
    assert_eq!(info.cid.manufacturer_id(), 0x03);
    assert_eq!(info.cid.product_name(), *b"TEST1");
    assert_eq!(info.cid.manufacturing_date(), (2026, 12));

    let size = block_on(card.size()).expect("BlockDevice::size");
    assert_eq!(size, 1024 * 512);

    let st = state.borrow();
    assert!(st.trailing_clocks_since_cs_high >= 8);
    assert!(st.cs_high);
    assert!(!st.commands_seen.iter().any(|&(c, _)| c == 59));
}

#[test]
fn cmd0_retries_recover_after_no_response() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.cmd0_no_response_attempts = 3;
    let (mut card, state) = make_card(mock_cfg, Config::default());

    block_on(card.init()).expect("CMD0 should retry through NoResponse");
    assert_eq!(state.borrow().cmd0_attempts, 4);
}

#[test]
fn init_sdsc_v2_and_sdv1_byte_addressed_rw() {
    for (kind, expected_type) in [
        (
            MockCardKind::SdV2StandardCapacity,
            CardType::SdV2StandardCapacity,
        ),
        (MockCardKind::SdV1, CardType::SdV1),
    ] {
        let mock_cfg = MockConfig::new(kind, 64);
        let (mut card, state) = make_card(mock_cfg, Config::default());

        let info = block_on(card.init()).expect("init should succeed");
        assert_eq!(info.card_type, expected_type);
        assert_eq!(info.num_blocks(), 64);
        assert!(state.borrow().commands_seen.contains(&(16, 512)));

        let tx = [pattern_block(0x33), pattern_block(0x77)];
        block_on(card.write_blocks(5, &tx)).expect("multi write should succeed");
        assert!(state.borrow().commands_seen.contains(&(25, 5 * 512)));

        let mut rx = [[0u8; BLOCK_SIZE]; 2];
        block_on(card.read_blocks(5, &mut rx)).expect("multi read should succeed");
        assert!(state.borrow().commands_seen.contains(&(18, 5 * 512)));
        assert_eq!(rx, tx);

        assert_eq!(
            block_on(card.read_blocks(64, &mut rx[..1])),
            Err(Error::AddressOutOfRange)
        );
    }
}

#[test]
fn single_and_multi_block_rw_with_realistic_delays() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.ncr_delay_bytes = 3;
    mock_cfg.read_delay_bytes = 80;
    mock_cfg.write_busy_bytes = 24;
    mock_cfg.write_busy_duration_us = 3_000;
    mock_cfg.write_resp_delay_bytes = 3;
    mock_cfg.cmd12_busy_bytes = 5;
    mock_cfg.nbr_delay_after_stop_token = 1;

    let (mut card, state) = make_card(mock_cfg, Config::default());
    block_on(card.init()).unwrap();

    // Single-block write also exercises write_resp_delay_bytes
    let single_tx = pattern_block(0x01);
    block_on(card.write_blocks(2, &[single_tx])).expect("single-block write with delay");

    // Multi-block write via BlockDevice<512> with A1 alignment
    let tx_blocks = [
        Aligned::<A1, _>(pattern_block(0x10)),
        Aligned::<A1, _>(pattern_block(0x20)),
        Aligned::<A1, _>(pattern_block(0x30)),
    ];
    block_on(card.write(12, &tx_blocks)).expect("multi-block write");

    {
        let st = state.borrow();
        assert_eq!(st.last_pre_erase_count, Some(3));
        assert!(st.commands_seen.contains(&(23, 3)));
        assert!(st.commands_seen.contains(&(25, 12)));
        assert!(st.elapsed_us >= 3_000);
    }

    // Multi-block read via BlockDevice<512>
    let mut rx_blocks = [
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
    ];
    block_on(card.read(12, &mut rx_blocks)).expect("multi-block read");
    for (rx, tx) in rx_blocks.iter().zip(tx_blocks.iter()) {
        assert_eq!(&**rx, &**tx);
    }
    assert!(state.borrow().commands_seen.contains(&(18, 12)));
    assert!(state.borrow().commands_seen.contains(&(12, 0)));
    assert!(state.borrow().saw_cmd12_stuff_byte_check);

    let mut single = [[0u8; BLOCK_SIZE]];
    block_on(card.read_blocks(13, &mut single)).expect("single read");
    assert_eq!(single[0], *tx_blocks[1]);
}

#[test]
fn multi_block_write_rejection_waits_busy_and_aborts_with_cmd12() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.write_busy_bytes = 12;
    mock_cfg.write_busy_duration_us = 1_500;
    mock_cfg.cmd12_stuff_byte_on_write_abort = false; // no stuff byte on CMD25 abort
    mock_cfg.cmd12_busy_bytes = 4;

    let (mut card, state) = make_card(mock_cfg, Config::default());
    block_on(card.init()).unwrap();

    let initial = pattern_block(0x42);
    block_on(card.write_blocks(0, &[initial])).unwrap();

    {
        let mut st = state.borrow_mut();
        st.cfg.write_reject_on_block_index = Some(1);
        st.cfg.write_reject_token = Some(0x0D);
        st.commands_seen.clear();
    }

    let tx = [pattern_block(1), pattern_block(2), pattern_block(3)];
    assert_eq!(
        block_on(card.write_blocks(5, &tx)),
        Err(Error::WriteRejected)
    );
    assert!(state.borrow().commands_seen.contains(&(12, 0)));
    assert!(state.borrow().cs_high);
    assert!(card.is_initialized(), "clean CMD12 abort keeps card valid");

    // Subsequent read must succeed (proves mock exited WaitingWriteAbort cleanly).
    state.borrow_mut().cfg.write_reject_on_block_index = None;
    state.borrow_mut().cfg.write_reject_token = None;
    let mut rx = [[0u8; BLOCK_SIZE]];
    block_on(card.read_blocks(0, &mut rx)).expect("card recovered after CMD12 abort");
    assert_eq!(rx[0], initial);
}

#[test]
fn cmd18_end_of_card_tolerates_address_error_and_failed_cmd12_invalidates() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.cmd12_end_of_card_r1 = Some((R1::ADDRESS_ERROR | R1::PARAMETER_ERROR).bits());

    let (mut card, state) = make_card(mock_cfg, Config::default());
    block_on(card.init()).unwrap();

    let tail = [pattern_block(0xA1), pattern_block(0xB2)];
    block_on(card.write_blocks(1022, &tail)).unwrap();

    let mut rx = [[0u8; BLOCK_SIZE]; 2];
    block_on(card.read_blocks(1022, &mut rx)).expect("end-of-card CMD18 should tolerate R1 err");
    assert_eq!(rx, tail);

    // Failed CMD12 on CMD18 must invalidate card state.
    state.borrow_mut().cfg.cmd12_fail_with_no_response = true;
    assert_eq!(block_on(card.read_blocks(1022, &mut rx)), Err(Error::NoResponse));
    assert!(!card.is_initialized(), "failed CMD12 on CMD18 must invalidate card");

    // Re-init and verify failed CMD12 on CMD25 abort also invalidates card state.
    state.borrow_mut().trailing_clocks_since_cs_high = 8;
    block_on(card.init()).unwrap();
    {
        let mut st = state.borrow_mut();
        st.cfg.write_reject_token = Some(0x0D);
        st.cfg.cmd12_fail_with_no_response = true;
    }
    assert_eq!(block_on(card.write_blocks(0, &tail)), Err(Error::WriteRejected));
    assert!(!card.is_initialized(), "failed CMD12 on CMD25 must invalidate card");
}

#[test]
fn acmd23_illegal_fallback_and_reg_crc_mismatch() {
    let mut drv_cfg = Config::new();
    drv_cfg.enable_crc = true;

    // CMD9 CRC16 mismatch during init
    let mut bad_csd_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    bad_csd_cfg.corrupt_reg_crc = true;
    let (mut card, _) = make_card(bad_csd_cfg, drv_cfg);
    assert!(matches!(block_on(card.init()), Err(Error::CrcMismatch { .. })));

    // ACMD23 returning ILLEGAL_COMMAND falls back cleanly to CMD25
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.acmd23_illegal = true;
    let (mut card, _) = make_card(mock_cfg, Config::default());
    block_on(card.init()).unwrap();

    let tx = [pattern_block(0x11), pattern_block(0x22)];
    block_on(card.write_blocks(4, &tx)).expect("CMD25 should proceed when ACMD23 is illegal");
    let mut rx = [[0u8; BLOCK_SIZE]; 2];
    block_on(card.read_blocks(4, &mut rx)).unwrap();
    assert_eq!(rx, tx);
}

#[test]
fn crc16_enabled_roundtrip_and_errors() {
    let mut drv_cfg = Config::default();
    drv_cfg.enable_crc = true;

    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        drv_cfg,
    );
    block_on(card.init()).unwrap();
    assert!(state.borrow().crc_enabled);

    let tx = [pattern_block(0x55), pattern_block(0xAA)];
    block_on(card.write_blocks(0, &tx)).expect("CRC write should succeed");

    let mut rx = [[0u8; BLOCK_SIZE]; 2];
    block_on(card.read_blocks(0, &mut rx)).expect("CRC read should succeed");
    assert_eq!(rx, tx);

    state.borrow_mut().cfg.corrupt_read_crc = true;
    let err = block_on(card.read_blocks(0, &mut rx)).unwrap_err();
    assert!(matches!(err, Error::CrcMismatch { .. }), "got {err:?}");
    assert!(state.borrow().cs_high, "CS must be released on error");

    state.borrow_mut().cfg.corrupt_read_crc = false;
    state.borrow_mut().cfg.write_reject_token = Some(0x0B);
    let err = block_on(card.write_blocks(0, &tx[..1])).unwrap_err();
    assert_eq!(err, Error::WriteCrcError);
    assert!(state.borrow().cs_high);
}

#[test]
fn timeouts_advance_delay_timer() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.acmd41_hang_forever = true;
    let mut drv_cfg = Config::default();
    drv_cfg.init_timeout_ms = 150;
    let (mut card, state) = make_card(mock_cfg, drv_cfg);
    assert_eq!(block_on(card.init()), Err(Error::Timeout));
    assert!(state.borrow().elapsed_us >= 150_000);

    let mut drv_cfg = Config::default();
    drv_cfg.read_timeout_ms = 50;
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        drv_cfg,
    );
    block_on(card.init()).unwrap();
    let before = state.borrow().elapsed_us;
    state.borrow_mut().cfg.read_hang_forever = true;
    let mut buf = [[0u8; BLOCK_SIZE]];
    assert_eq!(block_on(card.read_blocks(0, &mut buf)), Err(Error::Timeout));
    assert!(state.borrow().elapsed_us - before >= 50_000);
    assert!(state.borrow().cs_high);

    let mut drv_cfg = Config::default();
    drv_cfg.write_timeout_ms = 80;
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        drv_cfg,
    );
    block_on(card.init()).unwrap();
    let before = state.borrow().elapsed_us;
    state.borrow_mut().cfg.write_hang_forever = true;
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(1)])),
        Err(Error::Timeout)
    );
    assert!(state.borrow().elapsed_us - before >= 80_000);
    assert!(state.borrow().cs_high);
}

#[test]
fn protocol_errors_and_idle_invalidation() {
    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.cmd8_voltage_byte = 0x02;
    let (mut card, _) = make_card(mock_cfg, Config::default());
    assert_eq!(block_on(card.init()), Err(Error::VoltageMismatch));

    let mut mock_cfg = MockConfig::new(MockCardKind::SdV2HighCapacity, 1024);
    mock_cfg.cmd8_pattern_byte = 0x55;
    let (mut card, _) = make_card(mock_cfg, Config::default());
    assert_eq!(block_on(card.init()), Err(Error::CheckPatternMismatch));

    let mock_cfg = MockConfig::new(MockCardKind::MmcUnsupported, 64);
    let (mut card, _) = make_card(mock_cfg, Config::default());
    assert_eq!(block_on(card.init()), Err(Error::UnsupportedCard));

    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );
    block_on(card.init()).unwrap();
    state.borrow_mut().cfg.read_error_token = Some(DataErrorToken::CARD_ECC_FAILED.bits());
    let mut buf = [[0u8; BLOCK_SIZE]];
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::DataError(DataErrorToken::CARD_ECC_FAILED))
    );

    state.borrow_mut().cfg.read_error_token = None;
    state.borrow_mut().cfg.read_raw_token_override = Some(0x00);
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::UnexpectedResponse(0x00))
    );
    assert!(!card.is_initialized(), "UnexpectedResponse invalidates card");

    // Re-init; post-init IN_IDLE_STATE on read rejects AND invalidates card.
    state.borrow_mut().cfg.read_raw_token_override = None;
    state.borrow_mut().trailing_clocks_since_cs_high = 8;
    block_on(card.init()).unwrap();
    state.borrow_mut().cfg.inject_idle_on_next_cmd = true;
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::CommandError(R1::IN_IDLE_STATE))
    );
    assert!(!card.is_initialized());

    // Re-init and verify CMD13 post-write status error uses R2Status.
    state.borrow_mut().trailing_clocks_since_cs_high = 8;
    block_on(card.init()).unwrap();
    state.borrow_mut().cfg.write_reject_token = Some(0x0D);
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(2)])),
        Err(Error::WriteRejected)
    );

    state.borrow_mut().cfg.write_reject_token = None;
    state.borrow_mut().cfg.cmd13_status = R2Status::WP_VIOLATION.bits();
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(3)])),
        Err(Error::WriteStatusError {
            r1: R1::empty(),
            status: R2Status::WP_VIOLATION,
        })
    );
}

#[test]
fn cancellation_and_teardown_errors_invalidate_card() {
    // 1. Cancellation inside delay_us during read
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );
    block_on(card.init()).unwrap();
    {
        let mut st = state.borrow_mut();
        st.cfg.read_delay_bytes = 80;
        st.cfg.yield_on_next_delay = true;
    }

    let mut buf = [[0u8; BLOCK_SIZE]];
    {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(card.read_blocks(0, &mut buf));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    }
    assert!(state.borrow().cs_high);
    assert!(!card.is_initialized());

    // 2. Cancellation during trailing clock write after CS high also invalidates card
    {
        let mut st = state.borrow_mut();
        st.cfg.read_delay_bytes = 0;
        st.cfg.yield_on_next_delay = false;
        st.trailing_clocks_since_cs_high = 8;
        st.phase = CardPhase::Idle;
    }
    block_on(card.init()).unwrap();
    state.borrow_mut().cfg.yield_on_trail_write = true;
    {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(card.read_blocks(0, &mut buf));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    }
    assert!(state.borrow().cs_high);
    assert!(!card.is_initialized(), "cancel during trail_write must invalidate card");

    // 3. Fallible cs.set_high() skips trail_write and invalidates card
    {
        let mut st = state.borrow_mut();
        st.cfg.yield_on_trail_write = false;
        st.trailing_clocks_since_cs_high = 8;
    }
    block_on(card.init()).unwrap();
    state.borrow_mut().cfg.fail_cs_high = true;
    assert_eq!(block_on(card.read_blocks(0, &mut buf)), Err(Error::Cs(MockCsError)));
    assert!(!card.is_initialized());
    assert!(!state.borrow().saw_trail_write_after_cs_high_err);

    // 4. Failing flush_before invalidates card
    {
        let mut st = state.borrow_mut();
        st.cfg.fail_cs_high = false;
        st.cs_high = true;
        st.trailing_clocks_since_cs_high = 8;
    }
    block_on(card.init()).unwrap();
    let next_flush = state.borrow().flush_count + 1;
    state.borrow_mut().cfg.fail_spi_flush_on_call = Some(next_flush);
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::Spi(MockSpiError))
    );
    assert!(!card.is_initialized());
}

#[test]
fn power_down_lifecycle_and_edge_cases() {
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );

    let mut buf = [[0u8; BLOCK_SIZE]];
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::NotInitialized)
    );
    assert_eq!(
        block_on(card.write_blocks(0, &buf)),
        Err(Error::NotInitialized)
    );
    assert_eq!(block_on(card.size()), Err(Error::NotInitialized));
    assert_eq!(block_on(card.flush()), Err(Error::NotInitialized));
    assert_eq!(block_on(card.deinit()), Ok(()));

    block_on(card.init()).unwrap();

    assert_eq!(block_on(card.read_blocks(0, &mut [])), Ok(()));
    assert_eq!(block_on(card.write_blocks(0, &[])), Ok(()));

    assert_eq!(
        block_on(card.read_blocks(1024, &mut buf)),
        Err(Error::AddressOutOfRange)
    );
    assert_eq!(
        block_on(card.read_blocks(u32::MAX, &mut buf)),
        Err(Error::AddressOutOfRange)
    );

    let busy_target = state.borrow().elapsed_us + 5_000;
    state.borrow_mut().pending_external_busy_until_us = Some(busy_target);
    block_on(card.flush()).expect("flush should wait for busy release");
    assert!(state.borrow().elapsed_us >= busy_target);

    // deinit() clears state even when flush() fails
    let next_flush = state.borrow().flush_count + 1;
    state.borrow_mut().cfg.fail_spi_flush_on_call = Some(next_flush);
    assert_eq!(block_on(card.deinit()), Err(Error::Spi(MockSpiError)));
    assert!(!card.is_initialized());
    assert_eq!(block_on(card.size()), Err(Error::NotInitialized));

    let (spi, cs, delay) = card.into_parts();
    let mut card = SdCard::new(spi, cs, delay);
    block_on(card.init()).expect("re-init should succeed");
    assert!(card.is_initialized());

    let flushes_before = state.borrow().flush_count;
    card.mark_uninitialized();
    assert!(!card.is_initialized());
    assert_eq!(state.borrow().flush_count, flushes_before);
}

#[test]
fn mid_transfer_spi_errors_invalidate_without_cmd12() {
    // 1. Mid-payload SPI write error during CMD24 invalidates card.
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );
    block_on(card.init()).unwrap();
    let fail_at = state.borrow().write_count + 3; // command (1) + [0xFF, 0xFE] (2) + payload (3)
    state.borrow_mut().cfg.fail_spi_write_on_call = Some(fail_at);
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(0x11)])),
        Err(Error::Spi(MockSpiError))
    );
    assert!(!card.is_initialized());

    // 2. Mid-payload SPI write error during CMD25 skips CMD12 and invalidates card.
    {
        let mut st = state.borrow_mut();
        st.cfg.fail_spi_write_on_call = None;
        st.cs_high = true;
        st.trailing_clocks_since_cs_high = 8;
        st.phase = CardPhase::Idle;
    }
    block_on(card.init()).unwrap();
    {
        let mut st = state.borrow_mut();
        st.commands_seen.clear();
        // ACMD23 uses 2 writes (CMD55 + CMD23); CMD25 uses write + [0xFF, 0xFC] + payload
        let target = st.write_count + 5;
        st.cfg.fail_spi_write_on_call = Some(target);
    }
    let tx = [pattern_block(1), pattern_block(2)];
    assert_eq!(
        block_on(card.write_blocks(0, &tx)),
        Err(Error::Spi(MockSpiError))
    );
    assert!(!card.is_initialized());
    assert!(
        !state.borrow().commands_seen.iter().any(|&(c, _)| c == 12),
        "must not send CMD12 into a mid-packet write stream"
    );
}

#[test]
fn cmd25_busy_timeout_does_not_double_wait() {
    let mut drv_cfg = Config::new();
    drv_cfg.write_timeout_ms = 60;
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        drv_cfg,
    );
    block_on(card.init()).unwrap();

    let before = state.borrow().elapsed_us;
    state.borrow_mut().cfg.write_hang_forever = true;
    let tx = [pattern_block(1), pattern_block(2)];
    assert_eq!(block_on(card.write_blocks(0, &tx)), Err(Error::Timeout));
    let elapsed = state.borrow().elapsed_us - before;
    assert!(
        (60_000..120_000).contains(&elapsed),
        "unexpected wait {elapsed} µs"
    );
    assert!(!card.is_initialized());
}

#[test]
fn write_response_upper_bits_and_cmd12_stuff_byte_on_write_abort() {
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );
    block_on(card.init()).unwrap();

    // Non-zero upper bits on write response tokens (xxx0_SSS1):
    state.borrow_mut().cfg.write_reject_token = Some(0xE5); // accepted
    block_on(card.write_blocks(0, &[pattern_block(1)])).expect("0xE5 should be accepted");

    state.borrow_mut().cfg.write_reject_token = Some(0xEB); // CRC error
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(2)])),
        Err(Error::WriteCrcError)
    );

    state.borrow_mut().cfg.write_reject_token = Some(0xED); // write error
    assert_eq!(
        block_on(card.write_blocks(0, &[pattern_block(3)])),
        Err(Error::WriteRejected)
    );

    // Non-0xFF stuff byte on CMD25 abort fails closed (invalidates card) while returning WriteRejected.
    {
        let mut st = state.borrow_mut();
        st.cfg.cmd12_stuff_byte_on_write_abort = true;
        st.cfg.write_reject_token = Some(0x0D);
    }
    let tx = [pattern_block(4), pattern_block(5)];
    assert_eq!(
        block_on(card.write_blocks(0, &tx)),
        Err(Error::WriteRejected)
    );
    assert!(!card.is_initialized());
}

#[test]
fn flush_after_error_and_flush_cancellation_invalidate_card() {
    let (mut card, state) = make_card(
        MockConfig::new(MockCardKind::SdV2HighCapacity, 1024),
        Config::default(),
    );
    block_on(card.init()).unwrap();

    // 1. Failing flush_after (second flush in with_cs) invalidates card.
    let mut buf = [[0u8; BLOCK_SIZE]];
    let flush_after_idx = state.borrow().flush_count + 2;
    state.borrow_mut().cfg.fail_spi_flush_on_call = Some(flush_after_idx);
    assert_eq!(
        block_on(card.read_blocks(0, &mut buf)),
        Err(Error::Spi(MockSpiError))
    );
    assert!(!card.is_initialized());

    // 2. Cancelling inside flush_before invalidates card.
    {
        let mut st = state.borrow_mut();
        st.cfg.fail_spi_flush_on_call = None;
        st.trailing_clocks_since_cs_high = 8;
    }
    block_on(card.init()).unwrap();
    let flush_before_idx = state.borrow().flush_count + 1;
    state.borrow_mut().cfg.yield_on_flush_call = Some(flush_before_idx);
    {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(card.read_blocks(0, &mut buf));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    }
    assert!(state.borrow().cs_high);
    assert!(!card.is_initialized());

    // 3. Cancelling inside flush_after invalidates card.
    {
        let mut st = state.borrow_mut();
        st.cfg.yield_on_flush_call = None;
        st.yielded_flush_once = false;
        st.trailing_clocks_since_cs_high = 8;
    }
    block_on(card.init()).unwrap();
    let flush_after_idx = state.borrow().flush_count + 2;
    state.borrow_mut().cfg.yield_on_flush_call = Some(flush_after_idx);
    {
        let mut cx = Context::from_waker(Waker::noop());
        let mut fut = pin!(card.read_blocks(0, &mut buf));
        assert!(matches!(fut.as_mut().poll(&mut cx), Poll::Pending));
    }
    assert!(state.borrow().cs_high);
    assert!(!card.is_initialized());
}
