//! Persistent (non-volatile) device settings.
//!
//! Settings are a single in-memory-cached record managed by `embedded-nvm-settings`,
//! serialized with `versioned-postcard` and stored with `sequential-storage` in the
//! STORAGE flash region (see memory.x).
//!
//! The cache ([`NvSettings`], in `GlobalBus::settings`) is the only live copy: tasks read it with
//! `get()`, and Vial edits it in place through [`SettingsField`] backends. `commit()` persists it.
//!
//! To change the format (see the versioned-postcard README):
//! - appending fields: append them to [`SettingsWire`] as `Option`s
//! - otherwise: keep the current struct as the `Prev` version, and bump `TAG`

use defmt::Format;
use embassy_embedded_hal::adapter::BlockingAsync;
use embedded_nvm_settings::{SeqNvmSettings, SeqStorageBackend, VersionedPostcardFormat};
use fixed::types::{I16F16, U0F16};
use logic::{Coupling, Scaling};
use postcard::experimental::max_size::MaxSize;
use sequential_storage::cache::NoCache;
use sequential_storage::map::{MapConfig, MapStorage};
use serde::{Deserialize, Serialize};
use versioned_postcard::max_size::WireFixed;
use versioned_postcard::{Base, Version};
use via_device::Resizable;
use via_device::{EncoderBackend, EncoderPos, Error, KeyPos, Keycode, KeymapBackend, QmkSettingsBackend};

use crate::ble_peripheral::{StoredBondInformation, BLE_PROFILES};
use crate::bus::{FlashPartition, SharedFlash};
use crate::input::{default_encoder_map, default_keymap, DeviceEncoderMap, DeviceKeymap, InputSettings, ANALOG_AXES};
use crate::joystick::STICK;
use crate::prelude::*;

/// All persistent settings
#[derive(Clone, Copy, PartialEq, Debug, Format)]
pub struct Settings {
    pub bonds: [Option<StoredBondInformation>; BLE_PROFILES],
    pub ble_profile: u8, // active BLE profile, index into `bonds``
    pub keymap: DeviceKeymap,
    pub encoder_map: DeviceEncoderMap,
    pub input: InputSettings,
    /// Analog axis calibrations, in `crate::input::Axis` order (see src/joystick.rs)
    pub calibration: [Scaling; ANALOG_AXES],
    /// Coupling from the stick axes into the trigger reading, in [`STICK`] order
    pub trigger_coupling: [Coupling; STICK.len()],
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            bonds: [None; BLE_PROFILES],
            ble_profile: 0,
            keymap: default_keymap(),
            encoder_map: default_encoder_map(),
            input: InputSettings::default(),
            calibration: [Scaling::default(); ANALOG_AXES],
            trigger_coupling: [Coupling::default(); { STICK.len() }],
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct SettingsWire {
    bond: Option<StoredBondInformation>, // legacy, load-only field
    // Resizable: changing the dimensions in src/input.rs keeps keys by position, without a TAG bump
    keymap: Option<Resizable<DeviceKeymap>>,               // appended field
    encoder_map: Option<Resizable<DeviceEncoderMap>>,      // appended field
    input: Option<InputSettings>,                          // appended field
    calibration: Option<[ScalingWire; ANALOG_AXES]>,       // appended field
    trigger_coupling: Option<[CouplingWire; STICK.len()]>, // appended field
    // Resizable: changing BLE_PROFILES keeps bonds by profile, without a TAG bump
    bonds: Option<Resizable<[Option<StoredBondInformation>; BLE_PROFILES]>>, // appended field
    ble_profile: Option<u8>,                                                 // appended field
}

impl From<SettingsWire> for Settings {
    fn from(w: SettingsWire) -> Self {
        let bonds = if let Some(bonds) = w.bonds {
            // prefer new format
            bonds.into()
        } else if let Some(bond) = w.bond {
            // load old format
            let mut arr = [None; BLE_PROFILES];
            arr[0] = Some(bond);
            arr
        } else {
            [None; BLE_PROFILES]
        };
        Settings {
            bonds,
            ble_profile: w.ble_profile.filter(|&p| (p as usize) < BLE_PROFILES).unwrap_or(0),
            keymap: w.keymap.map_or_else(default_keymap, Into::into),
            encoder_map: w.encoder_map.map_or_else(default_encoder_map, Into::into),
            input: w.input.unwrap_or_default(),
            calibration: w
                .calibration
                .map_or([Scaling::default(); ANALOG_AXES], |c| c.map(Into::into)),
            trigger_coupling: w
                .trigger_coupling
                .map_or([Coupling::default(); { STICK.len() }], |c| c.map(Into::into)),
        }
    }
}

impl From<Settings> for SettingsWire {
    fn from(s: Settings) -> Self {
        SettingsWire {
            bond: None, // legacy field
            keymap: Some(s.keymap.into()),
            encoder_map: Some(s.encoder_map.into()),
            input: Some(s.input),
            calibration: Some(s.calibration.map(Into::into)),
            trigger_coupling: Some(s.trigger_coupling.map(Into::into)),
            bonds: Some(s.bonds.into()),
            ble_profile: Some(s.ble_profile),
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct ScalingWire {
    center: WireFixed<U0F16>,
    center_zone: WireFixed<U0F16>,
    fullscale: WireFixed<U0F16>,
}

impl From<ScalingWire> for Scaling {
    fn from(w: ScalingWire) -> Self {
        Scaling {
            center: w.center.0,
            center_zone: w.center_zone.0,
            fullscale: w.fullscale.0,
        }
    }
}

impl From<Scaling> for ScalingWire {
    fn from(c: Scaling) -> Self {
        ScalingWire {
            center: WireFixed(c.center),
            center_zone: WireFixed(c.center_zone),
            fullscale: WireFixed(c.fullscale),
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize, MaxSize)]
pub struct CouplingWire {
    gain: WireFixed<I16F16>,
}

impl From<CouplingWire> for Coupling {
    fn from(w: CouplingWire) -> Self {
        Coupling { gain: w.gain.0 }
    }
}

impl From<Coupling> for CouplingWire {
    fn from(c: Coupling) -> Self {
        CouplingWire {
            gain: WireFixed(c.gain),
        }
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

type StorageFlash = BlockingAsync<FlashPartition>;

/// Persistent settings, stored in the STORAGE partition.
/// The NVM_START / NVM_SIZE const parameters are 0 since they are unused: the storage is built
/// with `SeqStorageBackend::from_storage` using the partition range from the linker symbols.
pub type NvSettings = SeqNvmSettings<Settings, StorageFlash, NoCache, 0, 0, SETTINGS_BUF_SIZE>;

/// Settings at their defaults, until loaded with `NvSettings::load`
pub fn init(flash: &'static SharedFlash) -> NvSettings {
    // STORAGE region from memory.x, unchanged from the pre-bootloader layout (0xFE000..0x100000)
    let storage_partition = firmware_common::linker_partition!(flash, __storage_start, __storage_end);
    let storage_size = storage_partition.size();
    NvSettings::new(
        SeqStorageBackend::from_storage(MapStorage::new(
            BlockingAsync::new(storage_partition),
            MapConfig::new(0..storage_size),
            NoCache::new(),
        )),
        VersionedPostcardFormat,
    )
}

/// One field of the settings cache, as a `via-device` backend: reads copy the settings out of the
/// cache (one short critical section), and writes update the cache in place, marking it dirty for
/// the next `commit()`.
pub struct SettingsField<T: 'static> {
    settings: &'static NvSettings,
    field: fn(&mut Settings) -> &mut T,
}

impl<T> SettingsField<T> {
    /// `field` selects the field, eg `|s| &mut s.keymap`
    pub fn new(settings: &'static NvSettings, field: fn(&mut Settings) -> &mut T) -> Self {
        Self { settings, field }
    }

    /// Applies `f` to a copy of the field
    fn read<U>(&self, f: impl FnOnce(&mut T) -> U) -> U {
        f((self.field)(&mut self.settings.get()))
    }

    /// Applies `f` to the field in the cache
    fn write<U>(&self, f: impl FnOnce(&mut T) -> U) -> U {
        let mut result = None;
        self.settings.update(|mut s| {
            result = Some(f((self.field)(&mut s)));
            s
        });
        unwrap!(result) // update always calls its closure
    }
}

impl<T: KeymapBackend> KeymapBackend for SettingsField<T> {
    const LAYERS: u8 = T::LAYERS;
    const ROWS: u8 = T::ROWS;
    const COLS: u8 = T::COLS;

    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error> {
        self.read(|t| t.keycode(pos))
    }

    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error> {
        self.write(|t| t.set_keycode(pos, keycode))
    }
}

impl<T: EncoderBackend> EncoderBackend for SettingsField<T> {
    const LAYERS: u8 = T::LAYERS;
    const COUNT: u8 = T::COUNT;

    fn keycode(&self, pos: EncoderPos) -> Result<Keycode, Error> {
        self.read(|t| t.keycode(pos))
    }

    fn set_keycode(&mut self, pos: EncoderPos, keycode: Keycode) -> Result<(), Error> {
        self.write(|t| t.set_keycode(pos, keycode))
    }
}

impl<T: QmkSettingsBackend> QmkSettingsBackend for SettingsField<T> {
    fn next_above(&mut self, qsid: u16) -> Option<u16> {
        self.read(|t| t.next_above(qsid))
    }

    fn get(&mut self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        self.read(|t| t.get(qsid, value))
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        self.write(|t| t.set(qsid, value))
    }

    fn reset(&mut self) {
        self.write(|t| t.reset())
    }
}
