use std::cell::RefCell;
use std::collections::VecDeque;
use std::convert::Infallible;
use std::future::Future;
use std::pin::pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use aligned::{A1, Aligned};
use block_device_driver::BlockDevice;
use embedded_hal::digital::{ErrorType as DigitalErrorType, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{ErrorType as SpiErrorType, SpiBus};
use sdcard_spi_async::{BLOCK_SIZE, Error, R1, SdCard};

fn block_on<F: Future>(fut: F) -> F::Output {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = pin!(fut);
    match fut.as_mut().poll(&mut cx) {
        Poll::Ready(out) => out,
        Poll::Pending => panic!("unexpected Poll::Pending"),
    }
}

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CardKind {
    Sdhc,
    Sdsc,
    SdV1,
    Mmc,
}

#[derive(Debug)]
enum Phase {
    Idle,
    ReceivingCmd(Vec<u8>),
    Responding {
        queue: VecDeque<u8>,
        next: Option<Box<Phase>>,
    },
    WaitingWriteToken {
        lba: u32,
        seen_nwr_dummy: bool,
    },
    ReceivingWriteData {
        lba: u32,
        buf: Vec<u8>,
    },
    BusyUntil {
        bytes_left: usize,
        until_us: u64,
    },
}

struct MockState {
    kind: CardKind,
    storage: Vec<u8>,
    csd_raw: [u8; 16],
    cs_high: bool,
    ever_selected: bool,
    clocks_cs_high: usize,
    trailing_clocks: usize,
    seen_cmd0: bool,
    cmd0_attempts: usize,
    cmd0_no_resp_attempts: usize,
    acmd_next: bool,
    acmd41_count: usize,
    acmd41_hang: bool,
    in_idle: bool,
    cmd8_vhs: u8,
    cmd8_pattern: u8,
    ncr_delay: usize,
    read_delay: usize,
    read_hang: bool,
    read_token_override: Option<u8>,
    write_resp_delay: usize,
    write_resp_override: Option<u8>,
    write_busy_bytes: usize,
    write_busy_us: u64,
    write_hang: bool,
    inject_idle_next: bool,
    pending_busy_until_us: Option<u64>,
    elapsed_us: u64,
    phase: Phase,
}

impl MockState {
    fn new(kind: CardKind, num_blocks: usize) -> Self {
        let c_size = (num_blocks as u32 / 1024).saturating_sub(1);
        let mut csd_raw = [0u8; 16];
        csd_raw[0] = 0x40; // CSD v2.0
        csd_raw[7] = ((c_size >> 16) & 0x3F) as u8;
        csd_raw[8] = ((c_size >> 8) & 0xFF) as u8;
        csd_raw[9] = (c_size & 0xFF) as u8;

        Self {
            kind,
            storage: vec![0u8; num_blocks * BLOCK_SIZE],
            csd_raw,
            cs_high: true,
            ever_selected: false,
            clocks_cs_high: 0,
            trailing_clocks: 0,
            seen_cmd0: false,
            cmd0_attempts: 0,
            cmd0_no_resp_attempts: 0,
            acmd_next: false,
            acmd41_count: 0,
            acmd41_hang: false,
            in_idle: true,
            cmd8_vhs: 0x01,
            cmd8_pattern: 0xAA,
            ncr_delay: 0,
            read_delay: 0,
            read_hang: false,
            read_token_override: None,
            write_resp_delay: 0,
            write_resp_override: None,
            write_busy_bytes: 0,
            write_busy_us: 0,
            write_hang: false,
            inject_idle_next: false,
            pending_busy_until_us: None,
            elapsed_us: 0,
            phase: Phase::Idle,
        }
    }

    fn set_cs(&mut self, high: bool) {
        if self.cs_high == high {
            return;
        }
        self.cs_high = high;
        if high {
            self.trailing_clocks = 0;
            return;
        }
        if self.ever_selected {
            assert!(
                self.trailing_clocks >= 8,
                "expected >=8 trailing clocks after CS high (got {})",
                self.trailing_clocks
            );
        }
        self.ever_selected = true;
        if let Some(until_us) = self.pending_busy_until_us.take()
            && self.elapsed_us < until_us
        {
            self.phase = Phase::BusyUntil {
                bytes_left: 0,
                until_us,
            };
        }
    }

    fn transfer_byte(&mut self, mosi: u8) -> u8 {
        if self.cs_high {
            assert_eq!(mosi, 0xFF, "MOSI must be 0xFF while CS is high");
            self.clocks_cs_high += 8;
            self.trailing_clocks += 8;
            return 0xFF;
        }

        match std::mem::replace(&mut self.phase, Phase::Idle) {
            Phase::Idle if mosi == 0xFF => 0xFF,
            Phase::Idle => {
                assert_eq!(mosi & 0xC0, 0x40, "bad command start byte {mosi:#04x}");
                self.phase = Phase::ReceivingCmd(vec![mosi]);
                0xFF
            }
            Phase::ReceivingCmd(mut bytes) => {
                bytes.push(mosi);
                if bytes.len() == 6 {
                    self.handle_cmd(&bytes);
                } else {
                    self.phase = Phase::ReceivingCmd(bytes);
                }
                0xFF
            }
            Phase::Responding { mut queue, next } => {
                let out = queue.pop_front().unwrap_or(0xFF);
                self.phase = if queue.is_empty() {
                    next.map(|b| *b).unwrap_or(Phase::Idle)
                } else {
                    Phase::Responding { queue, next }
                };
                out
            }
            Phase::WaitingWriteToken {
                lba,
                seen_nwr_dummy,
            } => {
                if mosi == 0xFF {
                    self.phase = Phase::WaitingWriteToken {
                        lba,
                        seen_nwr_dummy: true,
                    };
                    return 0xFF;
                }
                assert!(seen_nwr_dummy, "missing N_wr >= 1 dummy byte before 0xFE");
                assert_eq!(mosi, 0xFE, "expected data start token 0xFE");
                self.phase = Phase::ReceivingWriteData {
                    lba,
                    buf: Vec::with_capacity(BLOCK_SIZE + 2),
                };
                0xFF
            }
            Phase::ReceivingWriteData { lba, mut buf } => {
                buf.push(mosi);
                if buf.len() == BLOCK_SIZE + 2 {
                    let token = self.write_resp_override.unwrap_or(0x05);
                    if token & 0x1F == 0x05 {
                        let start = lba as usize * BLOCK_SIZE;
                        self.storage[start..start + BLOCK_SIZE]
                            .copy_from_slice(&buf[..BLOCK_SIZE]);
                    }
                    let mut q = VecDeque::from(vec![0xFF; self.write_resp_delay]);
                    q.push_back(token);
                    let next = if self.write_hang {
                        Some(Box::new(Phase::BusyUntil {
                            bytes_left: 0,
                            until_us: u64::MAX,
                        }))
                    } else if token & 0x1F == 0x05
                        && (self.write_busy_bytes > 0 || self.write_busy_us > 0)
                    {
                        Some(Box::new(Phase::BusyUntil {
                            bytes_left: self.write_busy_bytes,
                            until_us: self.elapsed_us + self.write_busy_us,
                        }))
                    } else {
                        None
                    };
                    self.phase = Phase::Responding { queue: q, next };
                } else {
                    self.phase = Phase::ReceivingWriteData { lba, buf };
                }
                0xFF
            }
            Phase::BusyUntil {
                mut bytes_left,
                until_us,
            } => {
                bytes_left = bytes_left.saturating_sub(1);
                if bytes_left == 0 && self.elapsed_us >= until_us {
                    0xFF
                } else {
                    self.phase = Phase::BusyUntil {
                        bytes_left,
                        until_us,
                    };
                    0x00
                }
            }
        }
    }

    fn handle_cmd(&mut self, frame: &[u8]) {
        let cmd = frame[0] & 0x3F;
        let arg = u32::from_be_bytes([frame[1], frame[2], frame[3], frame[4]]);
        assert_eq!(frame[5], mock_crc7(&frame[..5]), "bad CRC7 for CMD{cmd}");

        if cmd == 0 {
            assert!(self.clocks_cs_high >= 74, "need >=74 CS-high clocks before CMD0");
            self.cmd0_attempts += 1;
            if self.cmd0_attempts <= self.cmd0_no_resp_attempts {
                return;
            }
            self.seen_cmd0 = true;
            self.in_idle = true;
            self.acmd_next = false;
            self.acmd41_count = 0;
            self.reply(&[R1::IN_IDLE_STATE.bits()], None);
            return;
        }
        assert!(self.seen_cmd0, "CMD{cmd} sent before CMD0");

        if self.inject_idle_next {
            self.inject_idle_next = false;
            self.reply(&[R1::IN_IDLE_STATE.bits()], None);
            return;
        }

        let is_acmd = self.acmd_next;
        self.acmd_next = false;
        if is_acmd && cmd == 41 {
            assert_eq!(arg, 1 << 30, "ACMD41 must set HCS");
            self.acmd41_count += 1;
            if self.acmd41_hang || self.acmd41_count <= 2 {
                self.reply(&[R1::IN_IDLE_STATE.bits()], None);
            } else {
                self.in_idle = false;
                self.reply(&[0x00], None);
            }
            return;
        }

        match cmd {
            8 => {
                assert_eq!(arg, 0x0000_01AA);
                if self.kind == CardKind::SdV1 {
                    self.reply(&[(R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND).bits()], None);
                } else {
                    self.reply(&[0x01, 0x00, 0x00, self.cmd8_vhs, self.cmd8_pattern], None);
                }
            }
            55 if self.kind == CardKind::Mmc => {
                self.reply(&[(R1::IN_IDLE_STATE | R1::ILLEGAL_COMMAND).bits()], None);
            }
            55 => {
                self.acmd_next = true;
                self.reply(&[u8::from(self.in_idle)], None);
            }
            58 => {
                let mut ocr = 0x80FF_8000u32;
                if self.kind == CardKind::Sdhc {
                    ocr |= 1 << 30;
                }
                let [a, b, c, d] = ocr.to_be_bytes();
                self.reply(&[0x00, a, b, c, d], None);
            }
            9 => {
                let mut out = vec![0x00, 0xFE];
                out.extend_from_slice(&self.csd_raw);
                out.extend_from_slice(&[0xFF, 0xFF]);
                self.reply(&out, None);
            }
            17 => {
                let mut q = VecDeque::from(vec![0xFF; self.ncr_delay]);
                q.push_back(0x00);
                if self.read_hang {
                    q.extend(std::iter::repeat_n(0xFF, 4));
                } else if let Some(tok) = self.read_token_override {
                    q.push_back(tok);
                } else {
                    q.extend(std::iter::repeat_n(0xFF, self.read_delay));
                    q.push_back(0xFE);
                    let start = arg as usize * BLOCK_SIZE;
                    q.extend(&self.storage[start..start + BLOCK_SIZE]);
                    q.extend([0xFF, 0xFF]);
                }
                self.phase = Phase::Responding {
                    queue: q,
                    next: None,
                };
            }
            24 => self.reply(
                &[0x00],
                Some(Box::new(Phase::WaitingWriteToken {
                    lba: arg,
                    seen_nwr_dummy: false,
                })),
            ),
            _ => self.reply(&[R1::ILLEGAL_COMMAND.bits()], None),
        }
    }

    fn reply(&mut self, bytes: &[u8], next: Option<Box<Phase>>) {
        let mut q = VecDeque::from(vec![0xFF; self.ncr_delay]);
        q.extend(bytes.iter().copied());
        self.phase = Phase::Responding { queue: q, next };
    }
}

struct MockSpi(Rc<RefCell<MockState>>);
struct MockCs(Rc<RefCell<MockState>>);
struct MockDelay(Rc<RefCell<MockState>>);

impl SpiErrorType for MockSpi {
    type Error = Infallible;
}
impl SpiBus<u8> for MockSpi {
    async fn read(&mut self, _words: &mut [u8]) -> Result<(), Self::Error> {
        panic!("driver must not call SpiBus::read (MOSI must stay 0xFF)");
    }
    async fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        for &b in words {
            st.transfer_byte(b);
        }
        Ok(())
    }
    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        for i in 0..read.len().max(write.len()) {
            let miso = st.transfer_byte(write.get(i).copied().unwrap_or(0xFF));
            if let Some(dst) = read.get_mut(i) {
                *dst = miso;
            }
        }
        Ok(())
    }
    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        let mut st = self.0.borrow_mut();
        for w in words.iter_mut() {
            *w = st.transfer_byte(*w);
        }
        Ok(())
    }
    async fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

impl DigitalErrorType for MockCs {
    type Error = Infallible;
}
impl OutputPin for MockCs {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.0.borrow_mut().set_cs(false);
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.0.borrow_mut().set_cs(true);
        Ok(())
    }
}

impl DelayNs for MockDelay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().elapsed_us += u64::from(ns).div_ceil(1_000);
    }
    async fn delay_ms(&mut self, ms: u32) {
        self.0.borrow_mut().elapsed_us += u64::from(ms) * 1_000;
    }
}

fn make_card(kind: CardKind, blocks: usize) -> (SdCard<MockSpi, MockCs, MockDelay>, Rc<RefCell<MockState>>) {
    let st = Rc::new(RefCell::new(MockState::new(kind, blocks)));
    let card = SdCard::new(
        MockSpi(Rc::clone(&st)),
        MockCs(Rc::clone(&st)),
        MockDelay(Rc::clone(&st)),
    );
    (card, st)
}

fn pattern(seed: u8) -> [u8; BLOCK_SIZE] {
    let mut b = [0u8; BLOCK_SIZE];
    for (i, byte) in b.iter_mut().enumerate() {
        *byte = seed.wrapping_add(i as u8);
    }
    b
}

#[test]
fn init_sdhc_and_reject_unsupported() {
    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    assert!(!card.is_initialized());
    block_on(card.init()).unwrap();
    assert_eq!(card.num_blocks(), Some(1024));
    assert_eq!(card.size_bytes(), Some(1024 * 512));
    assert_eq!(block_on(card.size()), Ok(1024 * 512));
    assert!(st.borrow().cs_high);
    assert!(st.borrow().trailing_clocks >= 8);

    for kind in [CardKind::SdV1, CardKind::Sdsc, CardKind::Mmc] {
        let (mut c, _) = make_card(kind, 1024);
        assert_eq!(block_on(c.init()), Err(Error::UnsupportedCard), "{kind:?}");
    }

    let (mut c, st) = make_card(CardKind::Sdhc, 1024);
    st.borrow_mut().csd_raw[0] = 0x00;
    assert_eq!(block_on(c.init()), Err(Error::InvalidCsd));
}

#[test]
fn cmd0_retries_recover_after_no_response() {
    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    st.borrow_mut().cmd0_no_resp_attempts = 3;
    block_on(card.init()).unwrap();
    assert_eq!(st.borrow().cmd0_attempts, 4);
}

#[test]
fn read_write_blocks_and_block_device_trait() {
    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    {
        let mut s = st.borrow_mut();
        s.ncr_delay = 2;
        s.read_delay = 20;
        s.write_resp_delay = 2;
        s.write_busy_bytes = 8;
        s.write_busy_us = 2_000;
    }
    block_on(card.init()).unwrap();

    let tx = [
        Aligned::<A1, _>(pattern(0x10)),
        Aligned::<A1, _>(pattern(0x20)),
        Aligned::<A1, _>(pattern(0x30)),
    ];
    block_on(card.write(5, &tx)).unwrap();
    assert!(st.borrow().elapsed_us >= 2_000);

    let mut rx = [
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
        Aligned::<A1, _>([0u8; BLOCK_SIZE]),
    ];
    block_on(card.read(5, &mut rx)).unwrap();
    for (a, b) in rx.iter().zip(tx.iter()) {
        assert_eq!(&**a, &**b);
    }

    let mut one = [0u8; BLOCK_SIZE];
    block_on(card.read_block(6, &mut one)).unwrap();
    assert_eq!(one, *tx[1]);
}

#[test]
fn protocol_errors() {
    let (mut c, st) = make_card(CardKind::Sdhc, 1024);
    st.borrow_mut().cmd8_vhs = 0x02;
    assert_eq!(block_on(c.init()), Err(Error::VoltageMismatch));

    let (mut c, st) = make_card(CardKind::Sdhc, 1024);
    st.borrow_mut().cmd8_pattern = 0x55;
    assert_eq!(block_on(c.init()), Err(Error::CheckPatternMismatch));

    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    block_on(card.init()).unwrap();

    // Write response token upper bits (xxx0_SSS1).
    st.borrow_mut().write_resp_override = Some(0xE5);
    block_on(card.write_block(0, &pattern(1))).unwrap();
    st.borrow_mut().write_resp_override = Some(0xEB);
    assert_eq!(block_on(card.write_block(0, &pattern(2))), Err(Error::WriteCrcError));
    st.borrow_mut().write_resp_override = Some(0xED);
    assert_eq!(block_on(card.write_block(0, &pattern(3))), Err(Error::WriteRejected));

    // Unexpected read token and post-init IN_IDLE_STATE.
    let mut buf = [0u8; BLOCK_SIZE];
    st.borrow_mut().read_token_override = Some(0x00);
    assert_eq!(block_on(card.read_block(0, &mut buf)), Err(Error::UnexpectedResponse(0x00)));
    st.borrow_mut().read_token_override = None;
    st.borrow_mut().inject_idle_next = true;
    assert_eq!(block_on(card.read_block(0, &mut buf)), Err(Error::CommandError(R1::IN_IDLE_STATE)));
}

#[test]
fn timeouts_advance_delay_timer() {
    let (mut c, st) = make_card(CardKind::Sdhc, 1024);
    st.borrow_mut().acmd41_hang = true;
    assert_eq!(block_on(c.init()), Err(Error::Timeout));
    assert!(st.borrow().elapsed_us >= 1_000_000);

    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    block_on(card.init()).unwrap();
    let before = st.borrow().elapsed_us;
    st.borrow_mut().read_hang = true;
    let mut buf = [0u8; BLOCK_SIZE];
    assert_eq!(block_on(card.read_block(0, &mut buf)), Err(Error::Timeout));
    assert!(st.borrow().elapsed_us - before >= 200_000);

    let before = st.borrow().elapsed_us;
    st.borrow_mut().write_hang = true;
    assert_eq!(block_on(card.write_block(0, &pattern(1))), Err(Error::Timeout));
    assert!(st.borrow().elapsed_us - before >= 500_000);
}

#[test]
fn power_down_lifecycle_and_edge_cases() {
    let (mut card, st) = make_card(CardKind::Sdhc, 1024);
    let mut buf = [0u8; BLOCK_SIZE];

    assert_eq!(block_on(card.read_block(0, &mut buf)), Err(Error::NotInitialized));
    assert_eq!(block_on(card.size()), Err(Error::NotInitialized));
    assert_eq!(block_on(card.deinit()), Ok(()));

    block_on(card.init()).unwrap();
    assert_eq!(block_on(card.read(0, &mut [])), Ok(()));
    assert_eq!(block_on(card.read_block(1024, &mut buf)), Err(Error::AddressOutOfRange));
    assert_eq!(block_on(card.write(u32::MAX, &[Aligned([0; BLOCK_SIZE])])), Err(Error::AddressOutOfRange));

    let target = st.borrow().elapsed_us + 5_000;
    st.borrow_mut().pending_busy_until_us = Some(target);
    block_on(card.flush()).unwrap();
    assert!(st.borrow().elapsed_us >= target);

    block_on(card.deinit()).unwrap();
    assert!(!card.is_initialized());

    let (spi, cs, delay) = card.into_parts();
    let mut card = SdCard::new(spi, cs, delay);
    block_on(card.init()).unwrap();
    card.mark_uninitialized();
    assert!(!card.is_initialized());
}
