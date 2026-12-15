//! Continuous ADC1 sampling task (`adc_handler.c`).
//!
//! Reads `PA0` (`ADC1_IN0`, current) and `PA1` (`ADC1_IN1`, voltage), converts
//! them through [`Calibration`], and publishes the latest physical values.

use core::cell::{Cell, RefCell};

use embassy_stm32::Peri;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::peripherals::{ADC1, PA0, PA1};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Ticker};

use crate::acquisition::{Calibration, DEFAULT_CURRENT_COEFFS, DEFAULT_VOLTAGE_COEFFS};

#[derive(Clone, Copy, Debug, Default)]
pub struct Reading {
    pub current_a: f32,
    pub voltage_v: f32,
}

pub struct SharedAdc {
    reading: Mutex<CriticalSectionRawMutex, Cell<Reading>>,
    calibration: Mutex<CriticalSectionRawMutex, RefCell<Calibration>>,
    period_us: Mutex<CriticalSectionRawMutex, Cell<u64>>,
}

impl Default for SharedAdc {
    fn default() -> Self {
        Self::new()
    }
}

impl SharedAdc {
    pub const fn new() -> Self {
        Self {
            reading: Mutex::new(Cell::new(Reading {
                current_a: 0.0,
                voltage_v: 0.0,
            })),
            calibration: Mutex::new(RefCell::new(Calibration {
                voltage: DEFAULT_VOLTAGE_COEFFS,
                current: DEFAULT_CURRENT_COEFFS,
            })),
            period_us: Mutex::new(Cell::new(20_000)), // 50 Hz default (`Control_AcquisitionRate(50)`)
        }
    }

    pub fn latest(&self) -> Reading {
        self.reading.lock(Cell::get)
    }

    pub fn set_acquisition_rate_hz(&self, freq_hz: f32) {
        if freq_hz > 0.0 {
            let period_us = (1_000_000.0 / freq_hz) as u64;
            self.period_us.lock(|p| p.set(period_us.max(100)));
        }
    }

    pub fn with_calibration<R>(&self, f: impl FnOnce(&mut Calibration) -> R) -> R {
        self.calibration.lock(|cal| f(&mut cal.borrow_mut()))
    }

    fn update(&self, raw_current: u16, raw_voltage: u16) {
        let reading = self.calibration.lock(|cal| {
            let cal = cal.borrow();
            Reading {
                current_a: cal.convert_current(raw_current),
                voltage_v: cal.convert_voltage(raw_voltage),
            }
        });
        self.reading.lock(|r| r.set(reading));
    }

    fn current_period(&self) -> Duration {
        Duration::from_micros(self.period_us.lock(Cell::get))
    }
}

/// Runs the periodic ADC1 acquisition loop forever.
#[embassy_executor::task]
pub async fn adc_task(
    mut adc: Adc<'static, ADC1>,
    mut pa0_current: Peri<'static, PA0>,
    mut pa1_voltage: Peri<'static, PA1>,
    shared: &'static SharedAdc,
) {
    let mut period = shared.current_period();
    let mut ticker = Ticker::every(period);

    loop {
        ticker.next().await;

        let new_period = shared.current_period();
        if new_period != period {
            period = new_period;
            ticker = Ticker::every(period);
        }

        let raw_current = adc.read(&mut pa0_current, SampleTime::CYCLES1_5).await;
        let raw_voltage = adc.read(&mut pa1_voltage, SampleTime::CYCLES1_5).await;
        shared.update(raw_current, raw_voltage);
    }
}
