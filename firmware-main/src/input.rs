//! This device's input mapping: a Vial keymap of the buttons, and the analog axes as Vial encoders,
//! on [`LAYERS`] layers.
//!
//! Keymap positions (row, col), matching vial.json:
//! - row 0, cols 0..8: d-pad buttons, bit i of the expander button byte is `dpad_i` at (0, i)
//! - row 1: (1, 0) stick click, (1, 1) bumper
//!
//! Each [`Axis`] is an encoder: its counter-clockwise keycode is held on negative deflection,
//! clockwise on positive, once the deflection reaches [`logic::PRESS_THRESHOLD`] either way, and
//! applies at the rate of the deflection, in [0, 1]. A button applies its keycode at a rate of 1.
//! Movement keycodes move at the rate times the QMK mouse keys top speed set in [`InputSettings`].

use defmt::Format;
use fixed::types::{I16F16, I1F15};
use logic::{
    sensitivity_mapping, top_speed, KeyboardReport, Layers, MouseAccumulator, MouseReport,
    MouseSpeed, PRESS_THRESHOLD,
};
use postcard::experimental::max_size::MaxSize;
use rmk_types::keycode::HidKeyCode;
use serde::{Deserialize, Serialize};
use via_device::{
    qsid, Direction, EncoderMap, Keycode, Keymap, MatrixPos, QmkField, QmkSettingsContainer,
    Setting,
};

use crate::prelude::*;

pub const LAYERS: usize = 4;
pub const ROWS: usize = 2;
pub const COLS: usize = 8;
pub const ENCODERS: usize = 3;

pub type DeviceKeymap = Keymap<LAYERS, ROWS, COLS>;
pub type DeviceEncoderMap = EncoderMap<LAYERS, ENCODERS>;

const STICK_BTN: MatrixPos = MatrixPos { row: 1, col: 0 };
const BUMPER: MatrixPos = MatrixPos { row: 1, col: 1 };

/// Physical buttons, in [`Inputs::buttons`] order
const BUTTONS: usize = COLS + 2;
/// Keys of the layer engine: the buttons, then each axis' two directions
const KEYS: usize = BUTTONS + 2 * ENCODERS;

/// The layer engine's key for an axis direction
const fn axis_key(axis: usize, dir: Direction) -> usize {
    BUTTONS + 2 * axis + dir as usize
}

/// Encoder index of each analog axis
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    #[allow(dead_code)] // unmapped by default
    X = 0,
    Y = 1,
    Trigger = 2,
}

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
pub fn default_encoder_map() -> DeviceEncoderMap {
    use HidKeyCode::*;
    let mut encoder_map = DeviceEncoderMap::empty();
    unwrap!(encoder_map.set(
        0,
        Axis::Y as usize,
        Direction::Ccw,
        Keycode(MouseWheelUp as u16)
    ));
    unwrap!(encoder_map.set(
        0,
        Axis::Y as usize,
        Direction::Cw,
        Keycode(MouseWheelDown as u16)
    ));
    unwrap!(encoder_map.set(
        0,
        Axis::Trigger as usize,
        Direction::Cw,
        Keycode(MouseWheelDown as u16)
    ));
    encoder_map
}

/// Supported QMK settings
#[derive(Clone, Copy, PartialEq, Eq, Debug, Format, Serialize, Deserialize, MaxSize)]
pub struct InputSettings {
    /// ms before an unused one-shot layer ends, 0 for never
    pub oneshot_timeout_ms: qsid::OneshotTimeout,
    pub interval_ms: qsid::MousekeyInterval,
    pub move_delta: qsid::MousekeyMoveDelta,
    pub max_speed: qsid::MousekeyMaxSpeed,
    pub wheel_interval_ms: qsid::MousekeyWheelInterval,
    pub wheel_max_speed: qsid::MousekeyWheelMaxSpeed,
}

impl Default for InputSettings {
    /// From before configuration was possible: 62.5 ticks/s at full stick deflection, cursor or
    /// wheel. vial-qmk's one-shot timeout.
    fn default() -> Self {
        Self {
            oneshot_timeout_ms: Setting(5000),
            interval_ms: Setting(16),
            move_delta: Setting(1),
            max_speed: Setting(1),
            wheel_interval_ms: Setting(16),
            wheel_max_speed: Setting(1),
        }
    }
}

impl QmkSettingsContainer for InputSettings {
    fn fields(&mut self) -> impl QmkField {
        (
            &mut self.oneshot_timeout_ms,
            &mut self.interval_ms,
            &mut self.move_delta,
            &mut self.max_speed,
            &mut self.wheel_interval_ms,
            &mut self.wheel_max_speed,
        )
    }
}

impl InputSettings {
    /// Convert QMK intervals and speeds, to ticks per second at full deflection
    pub fn mouse_speed(&self) -> MouseSpeed {
        MouseSpeed {
            cursor: top_speed(
                u32::from(*self.move_delta) * u32::from(*self.max_speed),
                *self.interval_ms,
            ),
            wheel: top_speed(u32::from(*self.wheel_max_speed), *self.wheel_interval_ms),
        }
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
    /// Each button's keymap position, and whether it is pressed
    fn buttons(&self) -> impl Iterator<Item = (MatrixPos, bool)> + '_ {
        let dpad =
            (0..COLS as u8).map(|i| (MatrixPos { row: 0, col: i }, self.dpad & (1 << i) != 0));
        dpad.chain([(STICK_BTN, self.stick_btn), (BUMPER, self.bumper)])
    }
}

/// The reports for one input state
#[derive(Default)]
pub struct Reports {
    pub mouse: MouseReport,
    pub keyboard: KeyboardReport,
}

/// Maps [`Inputs`] through the configuration into reports
#[derive(Default)]
pub struct Mapper {
    mouse: MouseAccumulator,
    layers: Layers<KEYS>,
    now_ms: u64,
}

impl Mapper {
    /// `dt_ms`: time since the previous report
    pub fn report(
        &mut self,
        keymap: &DeviceKeymap,
        encoder_map: &DeviceEncoderMap,
        settings: &InputSettings,
        inputs: &Inputs,
        dt_ms: u64,
    ) -> Reports {
        self.now_ms = self.now_ms.saturating_add(dt_ms);
        let now = self.now_ms;
        let axes = inputs.axes.map(sensitivity_mapping);

        for (key, (pos, pressed)) in inputs.buttons().enumerate() {
            self.layers
                .update(key, pressed, now, |layer| keymap.get(layer, pos).ok());
        }
        for (axis, value) in axes.iter().enumerate() {
            // [pressed, released]: the released direction is updated first, so a flip releases
            // before it presses
            let dirs = if I16F16::from_num(*value).saturating_abs() < PRESS_THRESHOLD {
                None
            } else if *value < 0 {
                Some([Direction::Ccw, Direction::Cw])
            } else {
                Some([Direction::Cw, Direction::Ccw])
            };
            let mut update = |dir: Direction, pressed: bool| {
                let lookup = |layer: u8| encoder_map.get(layer as usize, axis, dir).ok();
                self.layers
                    .update(axis_key(axis, dir), pressed, now, lookup);
            };
            match dirs {
                Some([pressed, released]) => {
                    update(released, false);
                    update(pressed, true);
                }
                // within the threshold: neither is pressed
                None => {
                    update(Direction::Ccw, false);
                    update(Direction::Cw, false);
                }
            }
        }
        self.layers.expire(now, *settings.oneshot_timeout_ms);

        let speed = settings.mouse_speed();
        let buttons = (0..BUTTONS)
            .filter_map(|key| self.layers.held(key))
            .map(|keycode| (keycode, I16F16::ONE));
        let axes = axes.iter().enumerate().filter_map(|(axis, value)| {
            let held = [Direction::Ccw, Direction::Cw]
                .into_iter()
                .find_map(|dir| self.layers.held(axis_key(axis, dir)));
            held.map(|keycode| (keycode, I16F16::from_num(*value).saturating_abs()))
        });
        let mut reports = Reports::default();
        for (keycode, rate) in buttons.chain(axes) {
            reports.mouse =
                reports
                    .mouse
                    .apply_keycode(keycode, rate, &speed, dt_ms, &mut self.mouse);
            reports.keyboard = reports.keyboard.apply_keycode(keycode, rate);
        }
        reports
    }
}
