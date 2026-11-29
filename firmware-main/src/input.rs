//! This device's input mapping: a Vial keymap of the buttons, and the analog axes as Vial encoders.
//!
//! Keymap positions (row, col), matching vial.json:
//! - row 0, cols 0..8: d-pad buttons, bit i of the expander button byte is `dpad_i` at (0, i)
//! - row 1: (1, 0) stick click, (1, 1) bumper
//!
//! Each [`Axis`] is an encoder: its counter-clockwise keycode applies on negative deflection,
//! clockwise on positive, ticking at a rate proportional to deflection. Movement keycodes only
//! move on axes; on buttons they do nothing.

use fixed::types::{I16F16, I1F15};
use logic::{sensitivity_mapping, MouseReport, RelativeAccumulator};
use rmk_types::keycode::HidKeyCode;
use vial_device::{Direction, EncoderMap, Keycode, Keymap, MatrixPos};

use crate::prelude::*;

pub const LAYERS: usize = 1;
pub const ROWS: usize = 2;
pub const COLS: usize = 8;
pub const ENCODERS: usize = 3;

pub type DeviceKeymap = Keymap<LAYERS, ROWS, COLS>;
pub type DeviceEncoders = EncoderMap<LAYERS, ENCODERS>;

const STICK_BTN: MatrixPos = MatrixPos { row: 1, col: 0 };
const BUMPER: MatrixPos = MatrixPos { row: 1, col: 1 };

/// Encoder index of each analog axis
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    #[allow(dead_code)] // unmapped by default
    X = 0,
    Y = 1,
    Trigger = 2,
}

/// Ticks per second at full deflection, per [`Axis`]
const AXIS_RATES: [i32; ENCODERS] = [63, 63, 127];

/// The mapping from before configuration was possible
pub fn default_keymap() -> DeviceKeymap {
    use HidKeyCode::*;
    let mut keymap = DeviceKeymap::empty();
    unwrap!(keymap.set(0, (0, 1), Keycode(MouseBtn4 as u16))); // back
    unwrap!(keymap.set(0, (0, 7), Keycode(MouseBtn5 as u16))); // forward
    unwrap!(keymap.set(0, STICK_BTN, Keycode(MouseBtn1 as u16)));
    keymap
}

/// X is unmapped (broken hardware); Y and the trigger scroll inverted
pub fn default_encoders() -> DeviceEncoders {
    use HidKeyCode::*;
    let mut encoders = DeviceEncoders::empty();
    unwrap!(encoders.set(0, Axis::Y as usize, Direction::Ccw, Keycode(MouseWheelUp as u16)));
    unwrap!(encoders.set(0, Axis::Y as usize, Direction::Cw, Keycode(MouseWheelDown as u16)));
    unwrap!(encoders.set(0, Axis::Trigger as usize, Direction::Cw, Keycode(MouseWheelDown as u16)));
    encoders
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
    /// Each button's keymap position, and whether it is pressed
    fn buttons(&self) -> impl Iterator<Item = (MatrixPos, bool)> + '_ {
        let dpad = (0..COLS as u8).map(|i| (MatrixPos { row: 0, col: i }, self.dpad & (1 << i) != 0));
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
        for (pos, pressed) in inputs.buttons() {
            if let (true, Ok(keycode)) = (pressed, keymap.get(0, pos)) {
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
