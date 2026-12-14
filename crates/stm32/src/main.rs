#![no_std]
#![no_main]

mod acquisition;
mod adc;
mod gpio;
mod i2c_slave;
mod routines;
mod signal_generator;

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::adc::Adc;
use embassy_stm32::dac::Dac;
use embassy_stm32::dma::NoDma;
use stm32_metapac::interrupt;
use embassy_stm32::rcc::{
    ADCPrescaler, AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllSource, Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::Config;
use panic_probe as _;

use crate::acquisition::{CurrentScale, VoltageScale};
use crate::adc::SharedAdc;
use crate::gpio::FrontEndGpio;
use crate::i2c_slave::{COMMAND_CHANNEL, TelemetryTxQueue};
use crate::routines::RoutineRunner;
use crate::signal_generator::SignalGenerator;

static SHARED_ADC: SharedAdc = SharedAdc::new();
static TX_QUEUE: TelemetryTxQueue = TelemetryTxQueue::new();

fn clock_config() -> Config {
    let mut config = Config::default();

    // Matches `SystemClock_Config()` in `STM32/Core/Src/main.c`:
    // HSE (8 MHz) * PLLMUL_9 = 72 MHz SYSCLK, APB1 = 36 MHz, APB2 = 72 MHz, ADC = 12 MHz.
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll = Some(Pll {
        src: PllSource::HSE,
        prediv: embassy_stm32::rcc::PllPreDiv::DIV1,
        mul: PllMul::MUL9,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV1;
    config.rcc.adc_pre = ADCPrescaler::DIV6;

    config
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(clock_config());
    info!("SAAESSC STM32F103RE booted (72 MHz)");

    let mut gpio = FrontEndGpio::new(
        p.PC0, p.PC1, p.PC2, p.PB14, p.PB15, p.PC6, p.PC7, p.PC8, p.PC9,
    );

    // Default startup state from `main.c`:
    // `Control_AcquisitionRate(50); ScaleControlinput(3, 0);`
    SHARED_ADC.set_acquisition_rate_hz(50.0);
    SHARED_ADC.with_calibration(|cal| {
        gpio.set_input_scales(VoltageScale::Scale3, CurrentScale::Scale0, cal);
    });

    let adc = Adc::new(p.ADC1);
    spawner.spawn(adc::adc_task(adc, p.PA0, p.PA1, &SHARED_ADC).unwrap());

    i2c_slave::init(p.I2C1, p.PB6, p.PB7);

    let dac = Dac::new(p.DAC1, NoDma, NoDma, p.PA4, p.PA5);
    let (dac_ch1, dac_ch2) = dac.split();
    let siggen = SignalGenerator::new(dac_ch1, dac_ch2);

    let mut runner = RoutineRunner::new(gpio, siggen, &SHARED_ADC, &TX_QUEUE);

    loop {
        let cmd = COMMAND_CHANNEL.receive().await;
        runner.run(cmd).await;
    }
}

#[interrupt]
fn I2C1_EV() {
    i2c_slave::on_event_irq();
}

#[interrupt]
fn I2C1_ER() {
    i2c_slave::on_error_irq();
}
