//! I2C1 slave link (`PB6` = SCL, `PB7` = SDA, 7-bit address `0x42`).
//!
//! `embassy-stm32` only exposes master mode for the STM32F1 I2Cv1 peripheral,
//! so this module drives `pac::I2C1` directly in interrupt-driven slave mode.
//!
//! Matches `crates/esp32/src/i2c_bus.rs`:
//! - Master `write_read` writes a 24-byte [`RoutineCommand`] and reads 1 byte
//!   ([`CommandStatus`]: `Accepted`, `Busy`, or `Invalid`).
//! - Master `read` drains up to 64 bytes of queued ASCII telemetry lines,
//!   padded with `0x00` when fewer bytes are pending.
//!
//! A valid command received while a routine is running is rejected with
//! `Busy`; it is never enqueued and never preempts the active routine.

use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering};

use cortex_m::peripheral::NVIC;
use defmt::{info, warn};
use embassy_stm32::Peri;
use embassy_stm32::pac;
use embassy_stm32::pac::gpio::vals::{CnfOut, Mode};
use embassy_stm32::peripherals::{I2C1, PB6, PB7};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use heapless::{Deque, String};
use protocol::{CommandStatus, MAX_LINE, PACKET_LEN, RoutineCommand, Telemetry};

pub const SLAVE_ADDRESS: u8 = 0x42;

/// True while `RoutineRunner` is executing a measurement routine.
///
/// The I2C event IRQ reads this to reject new commands with `Busy` instead of
/// enqueueing them and preempting the active run.
pub static RUNNING: AtomicBool = AtomicBool::new(false);

const TX_QUEUE_CAPACITY: usize = 512;

/// Commands decoded from the ESP32 master waiting for the routine runner.
pub static COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, RoutineCommand, 2> = Channel::new();

static TX_BYTES: Mutex<CriticalSectionRawMutex, RefCell<Deque<u8, TX_QUEUE_CAPACITY>>> =
    Mutex::new(RefCell::new(Deque::new()));
static SLAVE_STATE: Mutex<CriticalSectionRawMutex, RefCell<SlaveState>> =
    Mutex::new(RefCell::new(SlaveState::new()));

pub struct TelemetryTxQueue {
    _private: (),
}

impl Default for TelemetryTxQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl TelemetryTxQueue {
    pub const fn new() -> Self {
        Self { _private: () }
    }

    pub fn clear(&self) {
        TX_BYTES.lock(|q| q.borrow_mut().clear());
    }

    /// Formats one [`Telemetry`] sample as `current voltage time_ms[_freq]\n`
    /// and pushes it into the I2C TX queue.
    ///
    /// When the queue is full, the oldest complete line is dropped so a
    /// partial line is never emitted as a valid sample.
    pub fn push_sample(&self, sample: Telemetry) {
        let mut line = String::<{ MAX_LINE + 2 }>::new();
        if writeln!(line, "{sample}").is_err() {
            return;
        }

        TX_BYTES.lock(|q| {
            let mut q = q.borrow_mut();

            while q.len() + line.len() > TX_QUEUE_CAPACITY && !q.is_empty() {
                while let Some(byte) = q.pop_front() {
                    if byte == b'\n' {
                        break;
                    }
                }
            }

            if q.len() + line.len() > TX_QUEUE_CAPACITY {
                return;
            }

            for &b in line.as_bytes() {
                let _ = q.push_back(b);
            }
        });
    }
}

struct SlaveState {
    rx_buf: [u8; PACKET_LEN],
    rx_len: usize,
    /// Status byte reserved for the read phase of a command transaction.
    ///
    /// `None` means the next telemetry read serves bytes from `TX_BYTES`.
    pending_status: Option<CommandStatus>,
}

impl SlaveState {
    const fn new() -> Self {
        Self {
            rx_buf: [0; PACKET_LEN],
            rx_len: 0,
            pending_status: None,
        }
    }
}

fn pop_tx_byte() -> u8 {
    TX_BYTES.lock(|q| q.borrow_mut().pop_front().unwrap_or(0x00))
}

/// Configures `PB6` (SCL) and `PB7` (SDA) as alternate-function open-drain and
/// initializes `I2C1` in 7-bit slave mode (`0x42`) with event/error interrupts.
pub fn init(_i2c: Peri<'static, I2C1>, _pb6: Peri<'static, PB6>, _pb7: Peri<'static, PB7>) {
    pac::RCC.apb2enr().modify(|w| {
        w.set_gpioben(true);
        w.set_afioen(true);
    });
    pac::RCC.apb1enr().modify(|w| w.set_i2c1en(true));
    pac::RCC.apb1rstr().modify(|w| w.set_i2c1rst(true));
    pac::RCC.apb1rstr().modify(|w| w.set_i2c1rst(false));

    // PB6 (SCL) and PB7 (SDA): Alternate Function Open-Drain, 50 MHz (`CNF = 0b11`).
    pac::GPIOB.cr(0).modify(|w| {
        w.set_mode(6, Mode::OUTPUT50MHZ);
        w.set_cnf_out(6, CnfOut::ALT_OPEN_DRAIN);
        w.set_mode(7, Mode::OUTPUT50MHZ);
        w.set_cnf_out(7, CnfOut::ALT_OPEN_DRAIN);
    });

    let i2c = pac::I2C1;
    i2c.cr1().write(|w| w.set_swrst(true));
    i2c.cr1().write(|w| w.set_swrst(false));

    // APB1 = 36 MHz (`FREQ = 36`).
    i2c.cr2().write(|w| {
        w.set_freq(36);
        w.set_itevten(true);
        w.set_itbufen(true);
        w.set_iterren(true);
    });

    // 7-bit own address `0x42` (`ADD[7:1]`).
    i2c.oar1().write(|w| {
        w.set_add((SLAVE_ADDRESS as u16) << 1);
    });

    i2c.cr1().write(|w| {
        w.set_pe(true);
        w.set_ack(true);
    });

    unsafe {
        NVIC::unmask(pac::Interrupt::I2C1_EV);
        NVIC::unmask(pac::Interrupt::I2C1_ER);
    }

    info!("I2C1 slave listening on 0x{:02x}", SLAVE_ADDRESS);
}

pub fn on_event_irq() {
    let i2c = pac::I2C1;
    let sr1 = i2c.sr1().read();

    // Address matched (EV1): clear ADDR by reading SR1 followed by SR2.
    if sr1.addr() {
        let sr2 = i2c.sr2().read();
        SLAVE_STATE.lock(|st| {
            let mut st = st.borrow_mut();
            if !sr2.tra() {
                // Start of a command write: reset RX and drop any status left
                // over from a transaction that never had a read phase.
                st.rx_len = 0;
                st.pending_status = None;
            } else if st.rx_len > 0 && st.rx_len != PACKET_LEN {
                // Truncated write followed by a read: answer Invalid in the
                // read phase instead of serving telemetry bytes.
                st.pending_status = Some(CommandStatus::Invalid);
            }
        });
    }

    // Receive buffer not empty (EV2).
    if sr1.rxne() {
        let byte = i2c.dr().read().dr();
        SLAVE_STATE.lock(|st| {
            let mut st = st.borrow_mut();
            if st.rx_len < PACKET_LEN {
                let idx = st.rx_len;
                st.rx_buf[idx] = byte;
                st.rx_len += 1;

                if st.rx_len == PACKET_LEN {
                    st.pending_status = Some(match RoutineCommand::decode(st.rx_buf) {
                        Ok(routine)
                            if !RUNNING.load(Ordering::Acquire)
                                && COMMAND_CHANNEL.try_send(routine).is_ok() =>
                        {
                            CommandStatus::Accepted
                        }
                        Ok(_) => CommandStatus::Busy,
                        Err(_) => CommandStatus::Invalid,
                    });
                }
            } else {
                st.pending_status = Some(CommandStatus::Invalid);
            }
        });
    }

    // Transmit buffer empty (EV3 / EV3-1). Only serve bytes while the slave is
    // actually transmitting; this keeps a status reply separate from telemetry.
    if sr1.txe() && i2c.sr2().read().tra() {
        let out = SLAVE_STATE.lock(|st| {
            let mut st = st.borrow_mut();
            st.pending_status
                .take()
                .map_or_else(pop_tx_byte, |status| status as u8)
        });
        i2c.dr().write(|w| w.set_dr(out));
    }

    // Stop condition detected (EV4): clear STOPF by reading SR1 (done above)
    // and writing CR1.
    if sr1.stopf() {
        SLAVE_STATE.lock(|st| {
            let mut st = st.borrow_mut();
            if st.rx_len > 0 {
                if st.rx_len != PACKET_LEN {
                    st.pending_status = Some(CommandStatus::Invalid);
                } else if st.pending_status.is_some() {
                    // Complete write without a read phase: do not leak a status
                    // byte into the next telemetry read.
                    st.pending_status = None;
                }
            }
            st.rx_len = 0;
        });
        i2c.cr1().modify(|w| {
            w.set_pe(true);
            w.set_ack(true);
        });
    }
}

pub fn on_error_irq() {
    let i2c = pac::I2C1;
    let sr1 = i2c.sr1().read();
    if sr1.af() {
        i2c.sr1().modify(|w| w.set_af(false));
    }
    if sr1.berr() || sr1.arlo() || sr1.ovr() {
        warn!("I2C1 bus error");
        i2c.sr1().modify(|w| {
            w.set_berr(false);
            w.set_arlo(false);
            w.set_ovr(false);
        });
        SLAVE_STATE.lock(|st| {
            let mut st = st.borrow_mut();
            st.rx_len = 0;
            st.pending_status = None;
        });
    }
}
