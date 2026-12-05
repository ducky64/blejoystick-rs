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
//! Some keycodes are defined as "live" and exempt from the layer engine for axes, to allow operation
//! at sub-threshold deflection.
//!
//! The air mouse axes ([`Axis::GyroX`], [`Axis::GyroY`], [`Axis::GyroRoll`]) are rotation rates (see
//! [`logic::AirMouse`]), full deflection at [`logic::FULL_RATE_DPS`]. By default they act on
//! [`AIR_MOUSE_LAYER`] only, held with the bumper as a clutch: they move the cursor, and roll pans.
//!
//! [`input_task`] maps continuously, connected or not, so device keys like [`CustomKeycode::PowerOff`]
//! always work; the BLE connection sends the [`Reports`] it queues. A report that needs sending
//! is activity, which keeps the device from idling off.

use defmt::Format;
use embassy_futures::select::select;
use embassy_time::{Duration, Instant};
use fixed::types::{I16F16, I1F15};
use logic::{
    sensitivity_mapping, top_speed, ConsumerReport, KeyId, KeyboardReport, LayerKey, LayerState,
    MouseAccumulator, MouseReport, MouseSpeed, PRESS_THRESHOLD,
};
use postcard::experimental::max_size::MaxSize;
use rmk_types::keycode::HidKeyCode;
use serde::{Deserialize, Serialize};
use via_device::{
    qsid, Direction, EncoderMap, KeyAction, Keycode, Keymap, LayerAction, MatrixPos, QmkField,
    QmkSettingsContainer, Setting,
};

use crate::ble_peripheral::BLE_BOMDS_MAX;
use crate::bus::{CalibrationState, GlobalBus};
use crate::prelude::*;

pub const LAYERS: usize = 5;
pub const ROWS: usize = 2;
pub const COLS: usize = 8;
pub const ENCODERS: usize = 6;  // number of items presenting as encoders
pub const ANALOG_AXES: usize = 3;  // stick and trigger

pub type DeviceKeymap = Keymap<LAYERS, ROWS, COLS>;
pub type DeviceEncoderMap = EncoderMap<LAYERS, ENCODERS>;

const STICK_BTN: MatrixPos = MatrixPos { row: 1, col: 0 };
const BUMPER: MatrixPos = MatrixPos { row: 1, col: 1 };

/// Encoder index of each analog axis
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    #[allow(dead_code)] // unmapped by default
    X = 0,  // positive right
    Y = 1,  // positive down
    Trigger = 2,  // positive pressed
    GyroX = 3,  // positive right
    GyroY = 4,  // positive down
    GyroRoll = 5,  // positive clockwise
}

/// The device's custom keycodes, as QK_KB_n, matching vial.json `customKeycodes[n]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Format, strum::FromRepr)]
#[repr(u8)]
pub enum CustomKeycode {
    PowerOff = 0,
    Calibrate = 1,
    BtNext = 2,
}

impl CustomKeycode {
    pub const fn keycode(self) -> Keycode {
        KeyAction::Custom(self as u8).encode()
    }
}

impl From<CustomKeycode> for Keycode {
    fn from(custom: CustomKeycode) -> Self {
        custom.keycode()
    }
}

impl TryFrom<Keycode> for CustomKeycode {
    type Error = Keycode;
    fn try_from(keycode: Keycode) -> Result<Self, Keycode> {
        match keycode.decode() {
            KeyAction::Custom(n) => Self::from_repr(n).ok_or(keycode),
            _ => Err(keycode),
        }
    }
}

/// Key hold duration to initiatiate some uncommon actions.
const HOLD_DURATION: Duration = Duration::from_secs(1);
const FN_LAYER: u8 = LAYERS as u8 - 1;  // Default system function layer
const AIR_MOUSE_LAYER: u8 = 2;

pub fn default_keymap() -> DeviceKeymap {
    use HidKeyCode::*;
    let mut keymap = DeviceKeymap::empty();
    unwrap!(keymap.set(0, (0, 1), KeyAction::Mouse(MouseBtn4 as u8).encode())); // back
    unwrap!(keymap.set(0, (0, 7), KeyAction::Mouse(MouseBtn5 as u8).encode())); // forward
    unwrap!(keymap.set(0, STICK_BTN, KeyAction::Mouse(MouseBtn1 as u8).encode()));
    unwrap!(keymap.set(0, (0, 3), LayerAction::OneShot(FN_LAYER).encode()));
    unwrap!(keymap.set(0, BUMPER, LayerAction::Momentary(AIR_MOUSE_LAYER).encode())); // air mouse clutch
    unwrap!(keymap.set(FN_LAYER, STICK_BTN, CustomKeycode::PowerOff.into()));
    keymap
}

pub fn default_encoder_map() -> DeviceEncoderMap {
    use HidKeyCode::*;
    let mut encoder_map = DeviceEncoderMap::empty();
    unwrap!(encoder_map.set(0, Axis::X as u8, Direction::Ccw, KeyAction::Mouse(MouseWheelLeft as u8).encode()));
    unwrap!(encoder_map.set(0, Axis::X as u8, Direction::Cw, KeyAction::Mouse(MouseWheelRight as u8).encode()));
    unwrap!(encoder_map.set(0, Axis::Y as u8, Direction::Ccw, KeyAction::Mouse(MouseWheelUp as u8).encode()));
    unwrap!(encoder_map.set(0, Axis::Y as u8, Direction::Cw, KeyAction::Mouse(MouseWheelDown as u8).encode()));
    unwrap!(encoder_map.set(0, Axis::Trigger as u8, Direction::Cw, KeyAction::Mouse(MouseWheelDown as u8).encode()));

    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroX as u8, Direction::Ccw, KeyAction::Mouse(MouseLeft as u8).encode()));
    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroX as u8, Direction::Cw, KeyAction::Mouse(MouseRight as u8).encode()));
    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroY as u8, Direction::Ccw, KeyAction::Mouse(MouseUp as u8).encode()));
    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroY as u8, Direction::Cw, KeyAction::Mouse(MouseDown as u8).encode()));
    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroRoll as u8, Direction::Ccw, KeyAction::Mouse(MouseWheelLeft as u8).encode()));
    unwrap!(encoder_map.set(AIR_MOUSE_LAYER, Axis::GyroRoll as u8, Direction::Cw, KeyAction::Mouse(MouseWheelRight as u8).encode()));
    encoder_map
}

/// Supported QMK settings
#[derive(Clone, Copy, PartialEq, Eq, Debug, Format, Serialize, Deserialize, MaxSize)]
pub struct InputSettings {
    pub oneshot_timeout_ms: qsid::OneshotTimeout,
    pub interval_ms: qsid::MousekeyInterval,
    pub move_delta: qsid::MousekeyMoveDelta,
    pub max_speed: qsid::MousekeyMaxSpeed,
    pub wheel_interval_ms: qsid::MousekeyWheelInterval,
    pub wheel_max_speed: qsid::MousekeyWheelMaxSpeed,
}

impl Default for InputSettings {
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

/// Provides a unified key namespace (including encoder axes) for the layer engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Format)]
enum DeviceKey {
    Matrix(MatrixPos),
    Encoder { axis: usize, dir: Direction },
}

impl DeviceKey {
    const COUNT: usize = ROWS * COLS + 2 * ENCODERS;
}

impl LayerKey for DeviceKey {
    fn key_id(self) -> KeyId {
        let id = match self {
            Self::Matrix(pos) => usize::from(pos.row) * COLS + usize::from(pos.col),
            Self::Encoder { axis, dir } => ROWS * COLS + 2 * axis + dir as usize,
        };
        KeyId(id as u8)
    }
}

impl Inputs {
    /// Each button's keymap position, and whether it is pressed
    fn buttons(&self) -> impl Iterator<Item = (MatrixPos, bool)> + '_ {
        let dpad =
            (0..COLS as u8).map(|i| (MatrixPos { row: 0, col: i }, self.dpad & (1 << i) != 0));
        dpad.chain([(STICK_BTN, self.stick_btn), (BUMPER, self.bumper)])
    }
}

/// The reports for one input state, and the device functions it holds
#[derive(Default)]
pub struct Reports {
    pub mouse: MouseReport,
    pub keyboard: KeyboardReport,
    pub consumer: ConsumerReport,
    /// The first held custom keycode (if any), for upper layers to act on.
    pub custom: Option<CustomKeycode>,
}

impl Reports {
    /// Applies `keycode` at `rate` to every report, over `dt_ms`
    fn apply_keycode(
        self,
        keycode: Keycode,
        rate: I16F16,
        speed: &MouseSpeed,
        dt_ms: u64,
        mouse: &mut MouseAccumulator,
    ) -> Self {
        let custom = CustomKeycode::try_from(keycode).ok().filter(|_| rate >= PRESS_THRESHOLD);
        let action = keycode.decode();
        Self {
            mouse: self.mouse.apply_action(action, rate, speed, dt_ms, mouse),
            keyboard: self.keyboard.apply_action(action, rate),
            consumer: self.consumer.apply_action(action, rate),
            custom: self.custom.or(custom),
        }
    }
}

/// Maps [`Inputs`] through the configuration into reports
#[derive(Default)]
pub struct Mapper {
    mouse: MouseAccumulator,
    layers: LayerState<DeviceKey, { DeviceKey::COUNT }, LAYERS>,
    /// time of the previous report, for movement over the time since
    last_ms: Option<u64>,
}

impl Mapper {
    /// For analog axes only, these keycodes are considered "live" and exempt from the held behavior of the layer engine.
    /// This allows these to trigger on sub-threshold deflection as well as untrigger when its layer changes.
    pub fn is_live_keycode(keycode: Keycode) -> bool {
        use rmk_types::keycode::HidKeyCode::*;
        keycode == KeyAction::No.encode() 
            || keycode == KeyAction::Mouse(MouseUp as u8).encode()
            || keycode == KeyAction::Mouse(MouseDown as u8).encode()
            || keycode == KeyAction::Mouse(MouseLeft as u8).encode()
            || keycode == KeyAction::Mouse(MouseRight as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelUp as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelDown as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelLeft as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelRight as u8).encode()
    }

    /// Maps `inputs`, as of now: movement covers the time since the previous report, none for
    /// the first.
    pub fn report(
        &mut self,
        keymap: &DeviceKeymap,
        encoder_map: &DeviceEncoderMap,
        settings: &InputSettings,
        inputs: &Inputs,
    ) -> Reports {
        let now_ms = Instant::now().as_millis();
        let dt_ms = self.last_ms.map_or(0, |last| now_ms.saturating_sub(last));
        self.last_ms = Some(now_ms);

        let axes = inputs.axes.map(sensitivity_mapping);

        let timeout = *settings.oneshot_timeout_ms;
        let mut layers = self.layers.resolver(now_ms, timeout, |key, layer| match key {
            DeviceKey::Matrix(pos) => keymap.get(layer, pos).ok(),
            DeviceKey::Encoder { axis, dir } => encoder_map.get(layer, axis as u8, dir).ok(),
        });
        for (pos, pressed) in inputs.buttons() {
            layers.update(DeviceKey::Matrix(pos), pressed);
        }
        for (axis, value) in axes.iter().enumerate() {
            let pressed = if I16F16::from_num(*value).saturating_abs() < PRESS_THRESHOLD {
                None
            } else if *value < 0 {
                Some(Direction::Ccw)
            } else {
                Some(Direction::Cw)
            };
            // the other direction is released first, so a flip releases before it presses
            for dir in [Direction::Ccw, Direction::Cw] {
                if pressed != Some(dir) {
                    layers.update(DeviceKey::Encoder { axis, dir }, false);
                }
            }
            if let Some(dir) = pressed {
                layers.update(DeviceKey::Encoder { axis, dir }, true);
            }
        }

        let speed = settings.mouse_speed();
        let mut reports = Reports::default();
        for (pos, _) in inputs.buttons() {
            if let Some(keycode) = layers.held_keycode(DeviceKey::Matrix(pos)) {
                reports = reports.apply_keycode(keycode, I16F16::ONE, &speed, dt_ms, &mut self.mouse);
            }
        }
        for (axis, value) in axes.iter().enumerate() {
            for dir in [Direction::Ccw, Direction::Cw] {
                let rate = match dir {
                    Direction::Ccw => value.saturating_neg().max(I1F15::ZERO),
                    Direction::Cw => (*value).max(I1F15::ZERO),
                };
                // special behavior for live keycodes
                let mut keycode = layers.held_keycode(DeviceKey::Encoder { axis, dir });
                if Self::is_live_keycode(keycode.unwrap_or(KeyAction::No.encode())) && rate > 0 {
                    let current_keycode = layers.resolve(DeviceKey::Encoder { axis, dir });
                    if Self::is_live_keycode(current_keycode) {
                        keycode = Some(current_keycode);
                    }
                }
                if let Some(keycode) = keycode {
                    reports = reports.apply_keycode(keycode, rate.into(), &speed, dt_ms, &mut self.mouse);
                }
            }
        }
        reports
    }
}

/// Maps the inputs on every joystick or IMU sample, connected or not: handles device functions, marks
/// activity when the reports change (or move), and queues the reports for the BLE connection.
#[embassy_executor::task]
pub async fn input_task(bus: &'static GlobalBus) {
    let mut joystick_reader = unwrap!(bus.joystick_state.receiver());
    let mut air_mouse_reader = unwrap!(bus.air_mouse.receiver());
    let mut mapper = Mapper::default();
    // the held device keycode, and since when
    let mut held_custom: Option<(CustomKeycode, Instant)> = None;
    let mut last_mouse = MouseReport::default();
    let mut last_keyboard = KeyboardReport::default();
    let mut last_consumer = ConsumerReport::default();

    loop {
        // the IMU samples faster than the joystick, so it clocks the mapping while running
        select(joystick_reader.changed(), air_mouse_reader.changed()).await;

        let inputs = bus.inputs();
        // one consistent copy of the live settings for the whole mapping
        let settings = bus.settings.get();
        let reports = mapper.report(&settings.keymap, &settings.encoder_map, &settings.input, &inputs);

        let prev_custom = held_custom;
        held_custom = reports.custom.map(|custom| match held_custom {
            Some((held, since)) if held == custom => (held, since),
            _ => (custom, Instant::now()),
        });
        // calibration presses are from nothing held, so the hold that starts calibration (and the
        // press that completes it) doesn't also do the next step
        let cal_state = bus.calibration_state.try_get().unwrap_or_default();
        match (prev_custom, held_custom) {
            (_, Some((CustomKeycode::PowerOff, since))) if since.elapsed() >= HOLD_DURATION => {
                info!("power off held for {} ms, requesting shutdown", HOLD_DURATION.as_millis());
                bus.shutdown_requested.sender().send(true);
            }
            (None, Some((CustomKeycode::Calibrate, _))) if cal_state == CalibrationState::Idle => {
                bus.calibration_state.sender().send(CalibrationState::MeasureCenter);
            }
            (_, Some((CustomKeycode::Calibrate, since)))
                if cal_state == CalibrationState::MeasureCenter && since.elapsed() >= HOLD_DURATION =>
            {
                bus.calibration_state.sender().send(CalibrationState::MeasureStick);
            }
            (None, Some((CustomKeycode::BtNext, _))) => {
                bus.ble_active_bond
                    .sender()
                    .send_modify(|profile| *profile = Some(profile.map_or(0, |p| (p + 1) % BLE_BOMDS_MAX as u8)));
            }
            (_, None) if cal_state == CalibrationState::MeasureCenter => {
                bus.calibration_state.sender().send(CalibrationState::Idle); // released early: aborted
            }
            (None, Some((CustomKeycode::Calibrate, _))) if cal_state == CalibrationState::MeasureStick => {
                bus.calibration_state.sender().send(CalibrationState::MeasureTrigger);
            }
            (None, Some((CustomKeycode::Calibrate, _))) if cal_state == CalibrationState::MeasureTrigger => {
                bus.calibration_state.sender().send(CalibrationState::Idle); // completed
            }
            _ => {}
        }

        // the same reports that the connection sends, so held inputs that do nothing idle off
        if reports.mouse.needs_send(&last_mouse)
            || reports.keyboard.needs_send(&last_keyboard)
            || reports.consumer.needs_send(&last_consumer)
        {
            bus.activity();
        }
        last_mouse = reports.mouse;
        last_keyboard = reports.keyboard;
        last_consumer = reports.consumer;

        // dropped when the queue is full: no one is connected, or the connection is behind
        let _ = bus.reports.try_send(reports);
    }
}
