//! Persistent (non-volatile) device settings.
//!
//! Settings are a single in-memory-cached record managed by `embedded-nvm-settings`,
//! serialized with `versioned-postcard` and stored with `sequential-storage` in the
//! STORAGE flash region (see memory.x).
//!
//! To change the format (see the versioned-postcard README):
//! - appending fields: append them to [`SettingsWire`] as `Option`s
//! - otherwise: keep the current struct as the `Prev` version, and bump `TAG`

use defmt::Format;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};
use fixed::types::U0F16;
use logic::{AxisCalibration, Calibration};
use versioned_postcard::max_size::WireFixed;
use versioned_postcard::{Base, Version};

use crate::ble_peripheral::StoredBondInformation;
use crate::input::{
    default_encoder_map, default_keymap, DeviceEncoderMap, DeviceKeymap, InputSettings,
};

/// All persistent settings
#[derive(Clone, Copy, PartialEq, Debug, Format)]
pub struct Settings {
    pub bond: Option<StoredBondInformation>,
    /// Configured over Vial (see src/via.rs)
    pub keymap: DeviceKeymap,
    pub encoder_map: DeviceEncoderMap,
    pub input: InputSettings,
    pub calibration: Calibration,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            bond: None,
            keymap: default_keymap(),
            encoder_map: default_encoder_map(),
            input: InputSettings::default(),
            calibration: Calibration::default(),
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct SettingsWire {
    bond: Option<StoredBondInformation>,
    keymap: Option<DeviceKeymap>,     // appended field
    encoder_map: Option<DeviceEncoderMap>, // appended field
    input: Option<InputSettings>,     // appended field
    calibration: Option<CalibrationWire>, // appended field
}

impl From<SettingsWire> for Settings {
    fn from(w: SettingsWire) -> Self {
        Settings {
            bond: w.bond,
            keymap: w.keymap.unwrap_or_else(default_keymap),
            encoder_map: w.encoder_map.unwrap_or_else(default_encoder_map),
            input: w.input.unwrap_or_default(),
            calibration: w.calibration.map(Calibration::from).unwrap_or_default(),
        }
    }
}

impl From<Settings> for SettingsWire {
    fn from(s: Settings) -> Self {
        SettingsWire {
            bond: s.bond,
            keymap: Some(s.keymap),
            encoder_map: Some(s.encoder_map),
            input: Some(s.input),
            calibration: Some(s.calibration.into()),
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct AxisCalibrationWire {
    center: WireFixed<U0F16>,
    center_zone: WireFixed<U0F16>,
    fullscale: WireFixed<U0F16>,
}

impl From<AxisCalibrationWire> for AxisCalibration {
    fn from(w: AxisCalibrationWire) -> Self {
        AxisCalibration { center: w.center.0, center_zone: w.center_zone.0, fullscale: w.fullscale.0 }
    }
}

impl From<AxisCalibration> for AxisCalibrationWire {
    fn from(c: AxisCalibration) -> Self {
        AxisCalibrationWire {
            center: WireFixed(c.center),
            center_zone: WireFixed(c.center_zone),
            fullscale: WireFixed(c.fullscale),
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct CalibrationWire {
    x: AxisCalibrationWire,
    y: AxisCalibrationWire,
    trig: AxisCalibrationWire,
}

impl From<CalibrationWire> for Calibration {
    fn from(w: CalibrationWire) -> Self {
        Calibration { x: w.x.into(), y: w.y.into(), trig: w.trig.into() }
    }
}

impl From<Calibration> for CalibrationWire {
    fn from(c: Calibration) -> Self {
        CalibrationWire { x: c.x.into(), y: c.y.into(), trig: c.trig.into() }
    }
}

impl Version for Settings {
    const TAG: u16 = 1;
    type Wire = SettingsWire;
    type Prev = Base;
    fn from_prev(p: Base) -> Self {
        match p {}
    }
}

/// Serialization buffer size: the largest record plus the 1-byte sequential-storage key,
/// rounded up to the flash word size as required by sequential-storage.
pub const SETTINGS_BUF_SIZE: usize = (<Settings as Version>::RECORD_MAX + 1).next_multiple_of(4);
