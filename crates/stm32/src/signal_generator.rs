//! Waveform synthesis and dual-channel DAC output (`signal_generator_handler.c`).

use core::f32::consts::PI;

use embassy_stm32::dac::{DacChannel, Value};
use embassy_stm32::dma::NoDma;
use embassy_stm32::peripherals::DAC1;
use libm::sinf;

use crate::gpio::FrontEndGpio;

const DAC_CENTER: f32 = 2048.0;
const DAC_MAX: u16 = 4095;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)]
pub enum WaveformType {
    Sine,
    Square,
    Triangular,
    Constant,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputType {
    Waveform,
    Offset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputScale {
    Scale0,
    Scale1,
    Scale2,
    Scale3,
}

impl OutputScale {
    pub const fn factors(self) -> (f32, f32) {
        // (scale_off, scale_wave)
        match self {
            Self::Scale0 => (696.4409, 696.9758),
            Self::Scale1 => (992.5011, 1001.7532),
            Self::Scale2 => (2084.1471, 3174.7238),
            Self::Scale3 => (18_162.67, 18_342.566),
        }
    }
}

pub fn clamp_dac(value: f32) -> u16 {
    if value <= 0.0 {
        0
    } else if value >= DAC_MAX as f32 {
        DAC_MAX
    } else {
        value as u16
    }
}

/// Fills `buffer` with one period of `waveform` (`GenerateVector`).
pub fn fill_vector(
    waveform: WaveformType,
    buffer: &mut [u16],
    vpp: f32,
    output_type: OutputType,
    scale: OutputScale,
) {
    let (scale_off, scale_wave) = scale.factors();
    let (gain, effective_vpp) = match output_type {
        OutputType::Offset => (scale_off, -2.0 * vpp),
        OutputType::Waveform => (scale_wave, vpp),
    };

    let len = buffer.len();
    if len == 0 {
        return;
    }

    match waveform {
        WaveformType::Sine => {
            let n = len as f32;
            for (i, slot) in buffer.iter_mut().enumerate() {
                let phase = (2.0 * PI * (i as f32)) / n;
                *slot = clamp_dac(DAC_CENTER + ((effective_vpp / 2.0) * gain) * sinf(phase));
            }
        }
        WaveformType::Square => {
            let half = len / 2;
            let high = clamp_dac(DAC_CENTER + (effective_vpp / 2.0) * gain);
            let low = clamp_dac(DAC_CENTER - (effective_vpp / 2.0) * gain);
            for (i, slot) in buffer.iter_mut().enumerate() {
                *slot = if i < half { high } else { low };
            }
        }
        WaveformType::Triangular => {
            let half = (len / 2).max(1);
            let half_f = half as f32;
            let base_low = DAC_CENTER - (effective_vpp / 2.0) * gain;
            let base_high = DAC_CENTER + (effective_vpp / 2.0) * gain;

            for (i, slot) in buffer.iter_mut().enumerate() {
                if i < half {
                    *slot = clamp_dac(base_low + (effective_vpp * gain * (i as f32)) / half_f);
                } else {
                    let step = (i - half) as f32;
                    *slot = clamp_dac(base_high - (effective_vpp * gain * step) / half_f);
                }
            }
        }
        WaveformType::Constant => {
            let code = clamp_dac(DAC_CENTER + (effective_vpp / 2.0) * gain);
            buffer.fill(code);
        }
    }
}

pub struct SignalGenerator<'d> {
    ch1: DacChannel<'d, DAC1, 1, NoDma>,
    ch2: DacChannel<'d, DAC1, 2, NoDma>,
}

impl<'d> SignalGenerator<'d> {
    pub fn new(
        mut ch1: DacChannel<'d, DAC1, 1, NoDma>,
        mut ch2: DacChannel<'d, DAC1, 2, NoDma>,
    ) -> Self {
        ch1.enable();
        ch2.enable();
        Self { ch1, ch2 }
    }

    pub fn write_ch1(&mut self, code: u16) {
        self.ch1.set(Value::Bit12Right(code.min(DAC_MAX)));
    }

    pub fn write_ch2(&mut self, code: u16) {
        self.ch2.set(Value::Bit12Right(code.min(DAC_MAX)));
    }

    /// Configures output attenuator switches, sets `DAC2` offset, and prepares
    /// `wave_buf` for `DAC1`. For [`WaveformType::Constant`], writes `DAC1`
    /// immediately.
    pub fn prepare(
        &mut self,
        gpio: &mut FrontEndGpio<'_>,
        waveform: WaveformType,
        vpp: f32,
        offset: f32,
        wave_buf: &mut [u16],
    ) {
        let scale = gpio.set_output_scale_for_vpp(vpp);
        fill_vector(waveform, wave_buf, vpp, OutputType::Waveform, scale);

        let mut offset_sample = [0u16; 1];
        fill_vector(
            WaveformType::Constant,
            &mut offset_sample,
            offset,
            OutputType::Offset,
            scale,
        );
        self.write_ch2(offset_sample[0]);

        if waveform == WaveformType::Constant && !wave_buf.is_empty() {
            self.write_ch1(wave_buf[0]);
        }
    }

    pub fn stop(&mut self) {
        self.write_ch1(DAC_CENTER as u16);
        self.write_ch2(DAC_CENTER as u16);
    }
}
