//! Polynomial calibration curves converting 12-bit ADC readings into physical
//! volts and amperes (`acquisition_handler.c`).

const ADC_FULL_SCALE: f32 = 4095.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)]
pub enum VoltageScale {
    Scale0 = 0,
    Scale1 = 1,
    Scale2 = 2,
    Scale3 = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)]
pub enum CurrentScale {
    Scale0 = 0, // 1V range
    Scale1 = 1,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct VoltageCoeffs {
    a1: f32,
    a3: f32,
    a4: f32,
    a5: f32,
    a6: f32,
    b1: f32,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct CurrentCoeffs {
    c0: f32,
    c1: f32,
    c2: f32,
    c3: f32,
    c4: f32,
    c5: f32,
    c6: f32,
    c7: f32,
    c8: f32,
    c9: f32,
}

pub(crate) const DEFAULT_VOLTAGE_COEFFS: VoltageCoeffs = VoltageCoeffs {
    a1: 19.7338,
    a3: -22.6679,
    a4: 43.6774,
    a5: -40.6009,
    a6: 12.7643,
    b1: 6.84603,
};

pub(crate) const DEFAULT_CURRENT_COEFFS: CurrentCoeffs = CurrentCoeffs {
    c9: 87.368,
    c8: -947.226_87,
    c7: 2725.848,
    c6: -3_633.707_3,
    c5: 2_611.359,
    c4: -1_048.172_4,
    c3: 226.214_26,
    c2: -23.136_818,
    c1: 3.139_263_6,
    c0: -1.008_389_7,
};

pub struct Calibration {
    pub(crate) voltage: VoltageCoeffs,
    pub(crate) current: CurrentCoeffs,
}

impl Default for Calibration {
    fn default() -> Self {
        Self {
            voltage: DEFAULT_VOLTAGE_COEFFS,
            current: DEFAULT_CURRENT_COEFFS,
        }
    }
}

impl Calibration {
    pub fn set_voltage_scale(&mut self, scale: VoltageScale) {
        match scale {
            VoltageScale::Scale0 => {
                self.voltage.a1 = 0.000_000_113_7;
                self.voltage.b1 = 0.120_179_46;
            }
            VoltageScale::Scale1 => {
                self.voltage.a1 = 0.0005;
                self.voltage.b1 = 0.9326;
            }
            VoltageScale::Scale2 => {
                self.voltage.a1 = 0.001_581_072_6;
                self.voltage.b1 = 2.925_538_3;
            }
            VoltageScale::Scale3 => {
                self.voltage = DEFAULT_VOLTAGE_COEFFS;
            }
        }
    }

    pub fn set_current_scale(&mut self, scale: CurrentScale) {
        match scale {
            CurrentScale::Scale0 => {
                self.current = DEFAULT_CURRENT_COEFFS;
            }
            CurrentScale::Scale1 => {
                self.current.c1 = 0.0003;
                self.current.c0 = -0.8349;
            }
        }
    }

    /// Evaluates the voltage polynomial (`ConvertOutputVoltage`).
    pub fn convert_voltage(&self, raw: u16) -> f32 {
        let x = (raw as f32) / ADC_FULL_SCALE;
        let c = self.voltage;
        let mut y = c.a6;
        y = y * x + c.a5;
        y = y * x + c.a4;
        y = y * x + c.a3;
        // Note: a2 is intentionally zero in the original firmware.
        y = y * x + c.a1;
        y * x - c.b1
    }

    /// Evaluates the current polynomial (`ConvertOutputCurrent`).
    pub fn convert_current(&self, raw: u16) -> f32 {
        let x = (raw as f32) / ADC_FULL_SCALE;
        let c = self.current;
        let mut y = c.c9;
        y = y * x + c.c8;
        y = y * x + c.c7;
        y = y * x + c.c6;
        y = y * x + c.c5;
        y = y * x + c.c4;
        y = y * x + c.c3;
        y = y * x + c.c2;
        y = y * x + c.c1;
        y * x + c.c0
    }
}
