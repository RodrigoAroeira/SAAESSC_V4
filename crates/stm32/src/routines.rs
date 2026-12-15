//! Supercapacitor characterization routines (`test_routines_handler.c`).

use defmt::info;
use embassy_time::{Duration, Instant, Ticker, Timer};
use protocol::{RoutineCommand, Telemetry};

use crate::adc::SharedAdc;
use crate::gpio::{FrontEndGpio, OperationMode};
use crate::i2c_slave::{COMMAND_CHANNEL, TelemetryTxQueue};
use crate::signal_generator::{SignalGenerator, WaveformType};

const WAVE_SAMPLES: usize = 256;
const EIS_SAMPLES: usize = 8;

pub struct RoutineRunner<'d> {
    gpio: FrontEndGpio<'d>,
    siggen: SignalGenerator<'d>,
    adc: &'static SharedAdc,
    tx_queue: &'static TelemetryTxQueue,
    wave_buf: [u16; WAVE_SAMPLES],
}

impl<'d> RoutineRunner<'d> {
    pub fn new(
        gpio: FrontEndGpio<'d>,
        siggen: SignalGenerator<'d>,
        adc: &'static SharedAdc,
        tx_queue: &'static TelemetryTxQueue,
    ) -> Self {
        Self {
            gpio,
            siggen,
            adc,
            tx_queue,
            wave_buf: [0; WAVE_SAMPLES],
        }
    }

    pub async fn run(&mut self, command: RoutineCommand) {
        self.tx_queue.clear();

        match command {
            RoutineCommand::Eis {
                min_millihz,
                max_millihz,
                points,
                vpp_uv,
            } => {
                let min_hz = (min_millihz as f32) / 1_000.0;
                let max_hz = (max_millihz as f32) / 1_000.0;
                let vpp_v = if vpp_uv == 0 {
                    0.1
                } else {
                    (vpp_uv as f32) / 1_000_000.0
                };
                self.impedance_spectroscopy(min_hz, max_hz, points, vpp_v)
                    .await;
            }
            RoutineCommand::Cv {
                vpp_mv,
                offset_mv,
                scan_rate_uv_s,
                cycles,
            } => {
                let vpp_v = (vpp_mv as f32) / 1_000.0;
                let offset_v = (offset_mv as f32) / 1_000.0;
                let scan_rate_mv_s = (scan_rate_uv_s as f32) / 1_000.0;
                self.cyclic_voltammetry(vpp_v, offset_v, scan_rate_mv_s, cycles)
                    .await;
            }
            RoutineCommand::Cccd {
                current_ua,
                shunt_mohm,
                max_mv,
                min_mv,
                cycles,
            } => {
                let current_ma = (current_ua as f32) / 1_000.0;
                let shunt_ohm = (shunt_mohm as f32) / 1_000.0;
                let max_v = (max_mv as f32) / 1_000.0;
                let min_v = (min_mv as f32) / 1_000.0;
                self.cccd(current_ma, shunt_ohm, max_v, min_v, cycles).await;
            }
            RoutineCommand::Cccsd {
                current_ua,
                shunt_mohm,
                max_mv,
                discharge_s,
            } => {
                let current_ma = (current_ua as f32) / 1_000.0;
                let shunt_ohm = (shunt_mohm as f32) / 1_000.0;
                let max_v = (max_mv as f32) / 1_000.0;
                self.cccsd(current_ma, shunt_ohm, max_v, discharge_s as f32)
                    .await;
            }
        }

        self.gpio.enable_output(false);
        self.siggen.stop();
        info!("Routine finished");
    }

    fn interrupted() -> bool {
        !COMMAND_CHANNEL.is_empty()
    }

    fn emit(&self, start: Instant, frequency_hz: Option<f32>) {
        let reading = self.adc.latest();
        let time_ms = start.elapsed().as_millis() as u32;
        self.tx_queue.push_sample(Telemetry::Sample {
            current_a: reading.current_a,
            voltage_v: reading.voltage_v,
            time_ms,
            frequency_hz,
        });
    }

    /// `ImpedanceSpectroscopy`
    async fn impedance_spectroscopy(
        &mut self,
        min_freq_hz: f32,
        max_freq_hz: f32,
        num_frequencies: u16,
        vpp_v: f32,
    ) {
        if num_frequencies == 0 || min_freq_hz <= 0.0 {
            return;
        }

        info!(
            "Starting EIS: {}..{} Hz ({} pts)",
            min_freq_hz, max_freq_hz, num_frequencies
        );

        let step = if num_frequencies > 1 {
            (max_freq_hz - min_freq_hz) / (num_frequencies as f32)
        } else {
            0.0
        };

        self.gpio.set_source_mode(OperationMode::Voltage);
        self.siggen.prepare(
            &mut self.gpio,
            WaveformType::Sine,
            vpp_v,
            0.0,
            &mut self.wave_buf[..EIS_SAMPLES],
        );

        let started = Instant::now();

        for i in 0..num_frequencies {
            if Self::interrupted() {
                break;
            }

            let freq = min_freq_hz + step * (i as f32);
            let sample_period_us = ((1_000_000.0 / (freq * (EIS_SAMPLES as f32))) as u64).max(50);
            let mut ticker = Ticker::every(Duration::from_micros(sample_period_us));

            self.gpio.enable_output(true);

            // 5 complete periods of `EIS_SAMPLES` points each (`Get_Periods() < 5`)
            let total_steps = 5 * EIS_SAMPLES;
            for step_idx in 0..total_steps {
                if Self::interrupted() {
                    return;
                }
                self.siggen.write_ch1(self.wave_buf[step_idx % EIS_SAMPLES]);
                self.emit(started, Some(freq));
                ticker.next().await;
            }

            // 200 ms stabilization between frequencies (`HAL_Delay(200)`)
            Timer::after(Duration::from_millis(200)).await;
        }
    }

    /// `CiclicVoltametry`
    async fn cyclic_voltammetry(
        &mut self,
        vpp: f32,
        offset: f32,
        scan_rate_mv_s: f32,
        cycles: u16,
    ) {
        if vpp <= 0.0 || scan_rate_mv_s <= 0.0 || cycles == 0 {
            return;
        }

        // f = ScanRate_mVs / (2 * vpp * 1000)
        let freq = scan_rate_mv_s / (2.0 * vpp * 1000.0);
        let sample_period_us = ((1_000_000.0 / (freq * (WAVE_SAMPLES as f32))) as u64).max(100);

        info!(
            "Starting CV: vpp={}V offset={}V freq={}Hz cycles={}",
            vpp, offset, freq, cycles
        );

        self.siggen.prepare(
            &mut self.gpio,
            WaveformType::Triangular,
            vpp,
            offset,
            &mut self.wave_buf,
        );
        self.gpio.set_source_mode(OperationMode::Voltage);
        self.gpio.enable_output(true);

        let started = Instant::now();
        let mut ticker = Ticker::every(Duration::from_micros(sample_period_us));

        for _cycle in 0..cycles {
            for idx in 0..WAVE_SAMPLES {
                if Self::interrupted() {
                    return;
                }
                self.siggen.write_ch1(self.wave_buf[idx]);
                self.emit(started, None);
                ticker.next().await;
            }
        }
    }

    /// `ConstantCurrent_ChargeDischarge`
    async fn cccd(
        &mut self,
        current_ma: f32,
        shunt_ohm: f32,
        max_voltage_v: f32,
        min_voltage_v: f32,
        cycles: u16,
    ) {
        if cycles == 0 {
            return;
        }

        let vc = 2.0 * current_ma * (shunt_ohm + 0.235) / 1000.0;
        info!(
            "Starting CCCD: I={}mA Vc={}V cycles={}",
            current_ma, vc, cycles
        );

        self.siggen.prepare(
            &mut self.gpio,
            WaveformType::Constant,
            vc,
            0.0062,
            &mut self.wave_buf[..1],
        );
        self.gpio.set_source_mode(OperationMode::Current);
        self.gpio.enable_output(true);

        let started = Instant::now();
        let mut ticker = Ticker::every(Duration::from_millis(50));
        let mut charging = true;

        for _cycle in 0..cycles {
            loop {
                if Self::interrupted() {
                    return;
                }

                let v_sc = self.adc.latest().voltage_v;

                if charging && v_sc >= max_voltage_v {
                    self.siggen.prepare(
                        &mut self.gpio,
                        WaveformType::Constant,
                        -vc,
                        0.0062,
                        &mut self.wave_buf[..1],
                    );
                    charging = false;
                } else if !charging && v_sc <= min_voltage_v {
                    self.siggen.prepare(
                        &mut self.gpio,
                        WaveformType::Constant,
                        vc,
                        0.0062,
                        &mut self.wave_buf[..1],
                    );
                    charging = true;
                    break;
                }

                self.emit(started, None);
                ticker.next().await;
            }
        }
    }

    /// `ConstantCurrent_Charge_SelfDischarge`
    async fn cccsd(
        &mut self,
        current_ma: f32,
        shunt_ohm: f32,
        max_voltage_v: f32,
        discharge_time_s: f32,
    ) {
        let vc = 2.0 * current_ma * (shunt_ohm + 0.235) / 1000.0;
        info!(
            "Starting CCCSD: I={}mA max={}V discharge={}s",
            current_ma, max_voltage_v, discharge_time_s
        );

        self.siggen.prepare(
            &mut self.gpio,
            WaveformType::Constant,
            vc,
            0.0062,
            &mut self.wave_buf[..1],
        );
        self.gpio.set_source_mode(OperationMode::Current);
        self.gpio.enable_output(true);

        let started = Instant::now();
        let mut charging = true;
        let mut discharge_started: Option<Instant> = None;

        loop {
            if Self::interrupted() {
                return;
            }

            let v_sc = self.adc.latest().voltage_v;

            if charging && v_sc >= max_voltage_v {
                discharge_started = Some(Instant::now());
                self.gpio.enable_output(false);
                charging = false;
            }

            if let Some(t0) = discharge_started
                && t0.elapsed().as_millis() >= (discharge_time_s * 1000.0) as u64
            {
                break;
            }

            self.emit(started, None);

            if charging {
                Timer::after(Duration::from_millis(10)).await;
            } else {
                Timer::after(Duration::from_millis(1000)).await;
            }
        }
    }
}
