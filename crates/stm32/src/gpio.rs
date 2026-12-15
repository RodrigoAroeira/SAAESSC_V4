//! Analog front-end relay, mode, and programmable-gain switches (`gpio_handler.c`).

use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, Output, Pin, Speed};

use crate::acquisition::{Calibration, CurrentScale, VoltageScale};
use crate::signal_generator::OutputScale;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationMode {
    Current,
    Voltage,
}

pub struct FrontEndGpio<'d> {
    out_en0: Output<'d>,     // PC0
    out_en1: Output<'d>,     // PC1 (INH)
    source_mode: Output<'d>, // PC2 (LOW = VOLTAGE, HIGH = CURRENT)
    out_scale0: Output<'d>,  // PB14
    out_scale1: Output<'d>,  // PB15
    in_v_scale0: Output<'d>, // PC6
    in_v_scale1: Output<'d>, // PC7
    in_i_scale0: Output<'d>, // PC8
    in_i_scale1: Output<'d>, // PC9
}

impl<'d> FrontEndGpio<'d> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        pc0: Peri<'d, impl Pin>,
        pc1: Peri<'d, impl Pin>,
        pc2: Peri<'d, impl Pin>,
        pb14: Peri<'d, impl Pin>,
        pb15: Peri<'d, impl Pin>,
        pc6: Peri<'d, impl Pin>,
        pc7: Peri<'d, impl Pin>,
        pc8: Peri<'d, impl Pin>,
        pc9: Peri<'d, impl Pin>,
    ) -> Self {
        Self {
            out_en0: Output::new(pc0, Level::Low, Speed::Low),
            out_en1: Output::new(pc1, Level::Low, Speed::Low),
            source_mode: Output::new(pc2, Level::Low, Speed::Low),
            out_scale0: Output::new(pb14, Level::Low, Speed::Low),
            out_scale1: Output::new(pb15, Level::Low, Speed::Low),
            in_v_scale0: Output::new(pc6, Level::Low, Speed::Low),
            in_v_scale1: Output::new(pc7, Level::Low, Speed::Low),
            in_i_scale0: Output::new(pc8, Level::Low, Speed::Low),
            in_i_scale1: Output::new(pc9, Level::Low, Speed::Low),
        }
    }

    pub fn enable_output(&mut self, enable: bool) {
        if enable {
            self.out_en0.set_high();
            self.out_en1.set_high();
        } else {
            self.out_en0.set_low();
            self.out_en1.set_low();
        }
    }

    pub fn set_source_mode(&mut self, mode: OperationMode) {
        match mode {
            OperationMode::Voltage => self.source_mode.set_low(),
            OperationMode::Current => self.source_mode.set_high(),
        }
    }

    /// Selects the output attenuator/gain stage for `vpp` and returns the
    /// matching DAC scaling constants (`ScaleControlOutput`).
    pub fn set_output_scale_for_vpp(&mut self, vpp: f32) -> OutputScale {
        let vpp = vpp.abs();

        if vpp > 3.3 {
            // 5.4 V scale
            self.out_scale0.set_low();
            self.out_scale1.set_low();
            OutputScale::Scale0
        } else if vpp > 1.0 {
            // 3.3 V scale
            self.out_scale0.set_low();
            self.out_scale1.set_high();
            OutputScale::Scale1
        } else if vpp > 0.2 {
            // 1.0 V scale
            self.out_scale0.set_high();
            self.out_scale1.set_low();
            OutputScale::Scale2
        } else {
            // 0.200 V scale
            self.out_scale0.set_high();
            self.out_scale1.set_high();
            OutputScale::Scale3
        }
    }

    /// Configures input PGA switches and updates calibration curves (`ScaleControlinput`).
    pub fn set_input_scales(
        &mut self,
        voltage_scale: VoltageScale,
        current_scale: CurrentScale,
        calibration: &mut Calibration,
    ) {
        calibration.set_voltage_scale(voltage_scale);
        match voltage_scale {
            VoltageScale::Scale0 => {
                self.in_v_scale0.set_low();
                self.in_v_scale1.set_low();
            }
            VoltageScale::Scale1 => {
                self.in_v_scale0.set_high();
                self.in_v_scale1.set_low();
            }
            VoltageScale::Scale2 => {
                self.in_v_scale0.set_low();
                self.in_v_scale1.set_high();
            }
            VoltageScale::Scale3 => {
                self.in_v_scale0.set_high();
                self.in_v_scale1.set_high();
            }
        }

        calibration.set_current_scale(current_scale);
        match current_scale {
            CurrentScale::Scale0 => {
                self.in_i_scale0.set_high();
                self.in_i_scale1.set_high();
            }
            CurrentScale::Scale1 => {
                self.in_i_scale0.set_high();
                self.in_i_scale1.set_low();
            }
        }
    }
}
