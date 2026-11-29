//! This device's input mapping: a Vial keymap of the buttons, and the analog axes as Vial encoders.
//!
//! Keymap positions (row, col), matching vial.json:
//! - row 0, cols 0..8: d-pad buttons, bit i of the expander button byte is `dpad_i` at (0, i)
//! - row 1: (1, 0) stick click, (1, 1) bumper
//!
//! Each [`Axis`] is an encoder: its counter-clockwise keycode applies on negative deflection,
//! clockwise on positive, ticking at a rate proportional to deflection. Movement keycodes only
//! move on axes; on buttons they do nothing.

use defmt::Format;
use fixed::types::{I16F16, I1F15};
use logic::{sensitivity_mapping, MouseReport, RelativeAccumulator};
use postcard::experimental::max_size::MaxSize;
use rmk_types::keycode::HidKeyCode;
use serde::{Deserialize, Serialize};
use vial_device::{Direction, EncoderMap, Keycode, Keymap};

pub const LAYERS: usize = 1;
pub const ROWS: usize = 2;
pub const COLS: usize = 8;
pub const ENCODERS: usize = 3;

pub type DeviceKeymap = Keymap<LAYERS, ROWS, COLS>;
pub type DeviceEncoders = EncoderMap<LAYERS, ENCODERS>;

const STICK_BTN: (usize, usize) = (1, 0);
const BUMPER: (usize, usize) = (1, 1);

/// Encoder index of each analog axis
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    X = 0,
    Y = 1,
    Trigger = 2,
}

/// Ticks per second at full deflection, per [`Axis`]
const AXIS_RATES: [i32; ENCODERS] = [63, 63, 127];

/// Persistent input configuration
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, MaxSize, Format)]
pub struct InputConfig {
    pub keymap: DeviceKeymap,
    pub encoders: DeviceEncoders,
}

impl Default for InputConfig {
    /// The mapping from before configuration was possible
    fn default() -> Self {
        use HidKeyCode::*;
        let mut keymap = DeviceKeymap::default();
        let keys = &mut keymap.keys_mut()[0];
        keys[0][1] = Keycode(MouseBtn4 as u16); // back
        keys[0][7] = Keycode(MouseBtn5 as u16); // forward
        keys[STICK_BTN.0][STICK_BTN.1] = Keycode(MouseBtn1 as u16);

        let mut encoders = DeviceEncoders::default();
        let axes = &mut encoders.keys_mut()[0];
        axes[Axis::X as usize] = [Keycode::NO; 2]; // broken hardware
        // inverted scroll
        axes[Axis::Y as usize] = [Keycode(MouseWheelUp as u16), Keycode(MouseWheelDown as u16)];
        axes[Axis::Trigger as usize] = [Keycode::NO, Keycode(MouseWheelDown as u16)];
        Self { keymap, encoders }
    }
}

/// Instantaneous state of the physical inputs
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Inputs {
    /// expander button bitmask, bit i = dpad_i
    pub dpad: u8,
    pub stick_btn: bool,
    pub bumper: bool,
    /// linearized axes, in [`Axis`] order
    pub axes: [I1F15; ENCODERS],
}

impl Inputs {
    /// Each button's keymap (row, col), and whether it is pressed
    fn buttons(&self) -> impl Iterator<Item = ((usize, usize), bool)> + '_ {
        let dpad = (0..COLS).map(|i| ((0, i), self.dpad & (1 << i) != 0));
        dpad.chain([(STICK_BTN, self.stick_btn), (BUMPER, self.bumper)])
    }
}

/// Maps [`Inputs`] through the configuration into mouse reports
#[derive(Default)]
pub struct Mapper {
    accums: [RelativeAccumulator; ENCODERS],
}

impl Mapper {
    /// `dt_ms`: time since the previous report
    pub fn report(&mut self, keymap: &DeviceKeymap, encoders: &DeviceEncoders, inputs: &Inputs, dt_ms: u64) -> MouseReport {
        let mut report = MouseReport::default();
        for ((row, col), pressed) in inputs.buttons() {
            if let (true, Ok(keycode)) = (pressed, keymap.get(0, row, col)) {
                report = report.apply_keycode(keycode, None);
            }
        }

        for (axis, (value, accum)) in inputs.axes.iter().zip(&mut self.accums).enumerate() {
            let value = sensitivity_mapping(*value);
            let rate = I16F16::from_num(value).saturating_abs().saturating_mul_int(AXIS_RATES[axis]);
            let ticks = accum.update(rate, dt_ms);
            if value != I1F15::ZERO {
                let dir = if value < 0 { Direction::Ccw } else { Direction::Cw };
                if let Ok(keycode) = encoders.get(0, axis, dir) {
                    report = report.apply_keycode(keycode, Some(ticks));
                }
            }
        }
        report
    }
}
