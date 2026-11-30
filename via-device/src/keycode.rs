/// A QMK keycode, numbered as in QMK >= 0.19 (`quantum/keycodes.h`), which Vial protocol 6 uses.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(transparent))]
#[cfg_attr(feature = "postcard", derive(postcard::experimental::max_size::MaxSize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(transparent)]
pub struct Keycode(pub u16);

/// A HID keyboard/keypad page usage (HID Usage Tables, page 0x07)
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HidUsage(pub u8);

/// A HID consumer page usage (HID Usage Tables, page 0x0C): media, browser and app launch keys
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ConsumerUsage(pub u16);

/// What a [`Keycode`] does, decoded: QMK's keycode ranges, with the ranges that have their own type
/// decoded by its `TryFrom<Keycode>`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum KeyAction {
    No,
    Transparent,
    /// A basic code that is a HID keyboard usage (0x04..=0xA4, modifiers 0xE0..=0xE7)
    Hid(HidUsage),
    /// System control: power, sleep, wake
    System(u8),
    /// Consumer control: media, browser, app launch, as [`ConsumerUsage`] decodes it
    Consumer(ConsumerUsage),
    /// QMK mouse keys: cursor, buttons, wheel, acceleration
    Mouse(u8),
    /// A basic key with modifiers; `mods` is QMK's 5-bit mod mask (bit 4: right-hand)
    Modified {
        mods: u8,
        usage: HidUsage,
    },
    ModTap(u16),
    /// Every QMK layer key, as [`LayerAction`] decodes it
    Layer(LayerAction),
    /// `OSM(mods)`, QMK's 5-bit mod mask (bit 4: right-hand)
    OneShotMods(u8),
    Macro(u8),
    /// QK_KB_n, the keyboard-level custom keycodes (vial.json `customKeycodes[n]`)
    Custom(u8),
    Other(u16),
}

/// A QMK layer key (`quantum/quantum_keycodes.h`). Applying it, and its timing, is up to a key engine.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LayerAction {
    /// `LT(n, kc)`: layer n while held, `keycode` (a basic keycode) when tapped; layers 0 - 15
    Tap { layer: u8, keycode: Keycode },
    /// `LM(n, mods)`: layer n and `mods` (QMK's 5-bit mod mask, bit 4: right-hand) while held;
    /// layers 0 - 15
    WithMods { layer: u8, mods: u8 },
    /// `TO(n)`: activates layer n and deactivates all others but the default layer
    To(u8),
    /// `MO(n)`: layer n is active while held
    Momentary(u8),
    /// `DF(n)`: sets the default (base) layer
    Default(u8),
    /// `TG(n)`: toggles layer n
    Toggle(u8),
    /// `OSL(n)`: layer n is active for the next key press
    OneShot(u8),
    /// `TT(n)`: layer n while held, toggled after `TAPPING_TOGGLE` taps
    TapToggle(u8),
    /// `PDF(n)`: sets the default layer, and persists it
    PersistentDefault(u8),
    /// `TL_LOWR`: the tri layer lower layer, and the upper one while `TL_UPPR` is held too
    TriLayerLower,
    /// `TL_UPPR`: the tri layer upper layer, and the lower one while `TL_LOWR` is held too
    TriLayerUpper,
    /// `QK_LLCK`: locks the highest active layer on
    Lock,
}

impl Keycode {
    pub const NO: Keycode = Keycode(0x0000);
    pub const TRANSPARENT: Keycode = Keycode(0x0001);

    /// What this keycode does: each type with its own QMK ranges decodes them, then the rest by
    /// range. A few comparisons, whatever the keycode.
    pub const fn decode(self) -> KeyAction {
        if let Some(usage) = HidUsage::from_keycode(self) {
            return KeyAction::Hid(usage);
        }
        if let Some(usage) = ConsumerUsage::from_keycode(self) {
            return KeyAction::Consumer(usage);
        }
        if let Some(action) = LayerAction::from_keycode(self) {
            return KeyAction::Layer(action);
        }
        let code = self.0;
        let low = code as u8;
        match code {
            0x0000 => KeyAction::No,
            0x0001 => KeyAction::Transparent,
            0x00A5..=0x00A7 => KeyAction::System(low),
            0x00CD..=0x00DF => KeyAction::Mouse(low),
            0x0100..=0x1FFF => KeyAction::Modified {
                mods: (code >> 8) as u8,
                usage: HidUsage(low),
            },
            0x2000..=0x3FFF => KeyAction::ModTap(code),
            0x52A0..=0x52BF => KeyAction::OneShotMods(low & 0x1F),
            0x7700..=0x777F => KeyAction::Macro(low & 0x7F),
            0x7E00..=0x7E3F => KeyAction::Custom(low & 0x3F),
            _ => KeyAction::Other(code),
        }
    }
}

impl HidUsage {
    /// A plain key: a basic keycode that is its HID keyboard usage (`KC_A` 0x04 .. `KC_EXSEL` 0xA4,
    /// and the modifiers 0xE0 .. 0xE7)
    pub const fn from_keycode(keycode: Keycode) -> Option<Self> {
        match keycode.0 {
            0x0004..=0x00A4 | 0x00E0..=0x00E7 => Some(HidUsage(keycode.0 as u8)),
            _ => None,
        }
    }
}

impl KeyAction {
    /// The keycode that does this: the inverse of [`Keycode::decode`], so the way to write a
    /// keycode for what it does. Fields past their QMK range are masked to it, eg `Custom(n)` to
    /// n < 64 and `Layer(Momentary(n))` to n < 32.
    pub const fn encode(self) -> Keycode {
        Keycode(match self {
            KeyAction::No => 0x0000,
            KeyAction::Transparent => 0x0001,
            KeyAction::Hid(HidUsage(usage)) => usage as u16,
            KeyAction::System(code) | KeyAction::Mouse(code) => code as u16,
            KeyAction::Consumer(usage) => return usage.encode(),
            KeyAction::Modified {
                mods,
                usage: HidUsage(usage),
            } => ((mods as u16 & 0x1F) << 8) | usage as u16,
            KeyAction::ModTap(code) | KeyAction::Other(code) => code,
            KeyAction::Layer(action) => return action.encode(),
            KeyAction::OneShotMods(mods) => 0x52A0 | (mods as u16 & 0x1F),
            KeyAction::Macro(n) => 0x7700 | (n as u16 & 0x7F),
            KeyAction::Custom(n) => 0x7E00 | (n as u16 & 0x3F),
        })
    }
}

impl ConsumerUsage {
    /// QMK's consumer keycodes and their usages, as QMK's `KEYCODE2CONSUMER` (`tmk_core/protocol/report.h`)
    /// In contiguous order, allowing a fast from_keycode.
    pub const QMK_KEYCODES: [(Keycode, ConsumerUsage); 27] = [
        (Keycode(0x00A8), ConsumerUsage(0x0E2)), // KC_AUDIO_MUTE: Mute
        (Keycode(0x00A9), ConsumerUsage(0x0E9)), // KC_AUDIO_VOL_UP: Volume Increment
        (Keycode(0x00AA), ConsumerUsage(0x0EA)), // KC_AUDIO_VOL_DOWN: Volume Decrement
        (Keycode(0x00AB), ConsumerUsage(0x0B5)), // KC_MEDIA_NEXT_TRACK: Scan Next Track
        (Keycode(0x00AC), ConsumerUsage(0x0B6)), // KC_MEDIA_PREV_TRACK: Scan Previous Track
        (Keycode(0x00AD), ConsumerUsage(0x0B7)), // KC_MEDIA_STOP: Stop
        (Keycode(0x00AE), ConsumerUsage(0x0CD)), // KC_MEDIA_PLAY_PAUSE: Play/Pause
        (Keycode(0x00AF), ConsumerUsage(0x183)), // KC_MEDIA_SELECT: AL Consumer Control Configuration
        (Keycode(0x00B0), ConsumerUsage(0x0CC)), // KC_MEDIA_EJECT: Stop/Eject
        (Keycode(0x00B1), ConsumerUsage(0x18A)), // KC_MAIL: AL Email Reader
        (Keycode(0x00B2), ConsumerUsage(0x192)), // KC_CALCULATOR: AL Calculator
        (Keycode(0x00B3), ConsumerUsage(0x194)), // KC_MY_COMPUTER: AL Local Machine Browser
        (Keycode(0x00B4), ConsumerUsage(0x221)), // KC_WWW_SEARCH: AC Search
        (Keycode(0x00B5), ConsumerUsage(0x223)), // KC_WWW_HOME: AC Home
        (Keycode(0x00B6), ConsumerUsage(0x224)), // KC_WWW_BACK: AC Back
        (Keycode(0x00B7), ConsumerUsage(0x225)), // KC_WWW_FORWARD: AC Forward
        (Keycode(0x00B8), ConsumerUsage(0x226)), // KC_WWW_STOP: AC Stop
        (Keycode(0x00B9), ConsumerUsage(0x227)), // KC_WWW_REFRESH: AC Refresh
        (Keycode(0x00BA), ConsumerUsage(0x22A)), // KC_WWW_FAVORITES: AC Bookmarks
        (Keycode(0x00BB), ConsumerUsage(0x0B3)), // KC_MEDIA_FAST_FORWARD: Fast Forward
        (Keycode(0x00BC), ConsumerUsage(0x0B4)), // KC_MEDIA_REWIND: Rewind
        (Keycode(0x00BD), ConsumerUsage(0x06F)), // KC_BRIGHTNESS_UP: Display Brightness Increment
        (Keycode(0x00BE), ConsumerUsage(0x070)), // KC_BRIGHTNESS_DOWN: Display Brightness Decrement
        (Keycode(0x00BF), ConsumerUsage(0x19F)), // KC_CONTROL_PANEL: AL Control Panel
        (Keycode(0x00C0), ConsumerUsage(0x1CB)), // KC_ASSISTANT: AL Context-aware Desktop Assistant
        (Keycode(0x00C1), ConsumerUsage(0x29F)), // KC_MISSION_CONTROL: AC Desktop Show All Windows
        (Keycode(0x00C2), ConsumerUsage(0x2A0)), // KC_LAUNCHPAD: AC Soft Key Left
    ];

    pub const fn from_keycode(keycode: Keycode) -> Option<Self> {
        const _: () = {
            let table = ConsumerUsage::QMK_KEYCODES;
            let mut i = 0;
            while i < table.len() {
                assert!(
                    table[i].0 .0 == table[0].0 .0 + i as u16,
                    "QMK_KEYCODES must be consecutive"
                );
                i += 1;
            }
        };

        let index = keycode.0.wrapping_sub(Self::QMK_KEYCODES[0].0 .0) as usize;
        if index < Self::QMK_KEYCODES.len() {
            Some(Self::QMK_KEYCODES[index].1)
        } else {
            None
        }
    }

    /// The QMK keycode of this usage, as [`KeyAction::encode`]; `KC_NO` for a usage QMK has no
    /// keycode for.
    pub const fn encode(self) -> Keycode {
        let mut i = 0;
        while i < Self::QMK_KEYCODES.len() {
            let (keycode, usage) = Self::QMK_KEYCODES[i];
            if usage.0 == self.0 {
                return keycode;
            }
            i += 1;
        }
        Keycode::NO
    }
}

impl LayerAction {
    /// A layer key. One-shot mods (`OSM`), in the middle of QMK's layer range, are not.
    pub const fn from_keycode(keycode: Keycode) -> Option<Self> {
        let code = keycode.0;
        let layer = (code & 0x1F) as u8;
        Some(match code {
            0x4000..=0x4FFF => LayerAction::Tap {
                layer: (code >> 8 & 0xF) as u8,
                keycode: Keycode(code & 0xFF),
            },
            0x5000..=0x51FF => LayerAction::WithMods {
                layer: (code >> 5 & 0xF) as u8,
                mods: layer,
            },
            0x5200..=0x521F => LayerAction::To(layer),
            0x5220..=0x523F => LayerAction::Momentary(layer),
            0x5240..=0x525F => LayerAction::Default(layer),
            0x5260..=0x527F => LayerAction::Toggle(layer),
            0x5280..=0x529F => LayerAction::OneShot(layer),
            0x52C0..=0x52DF => LayerAction::TapToggle(layer),
            0x52E0..=0x52FF => LayerAction::PersistentDefault(layer),
            0x7C77 => LayerAction::TriLayerLower,
            0x7C78 => LayerAction::TriLayerUpper,
            0x7C7B => LayerAction::Lock,
            _ => return None,
        })
    }

    /// The keycode that does this, as [`KeyAction::encode`]
    pub const fn encode(self) -> Keycode {
        const fn layer(base: u16, layer: u8) -> u16 {
            base | (layer as u16 & 0x1F)
        }
        Keycode(match self {
            LayerAction::Tap { layer, keycode } => 0x4000 | ((layer as u16 & 0xF) << 8) | (keycode.0 & 0xFF),
            LayerAction::WithMods { layer, mods } => 0x5000 | ((layer as u16 & 0xF) << 5) | (mods as u16 & 0x1F),
            LayerAction::To(l) => layer(0x5200, l),
            LayerAction::Momentary(l) => layer(0x5220, l),
            LayerAction::Default(l) => layer(0x5240, l),
            LayerAction::Toggle(l) => layer(0x5260, l),
            LayerAction::OneShot(l) => layer(0x5280, l),
            LayerAction::TapToggle(l) => layer(0x52C0, l),
            LayerAction::PersistentDefault(l) => layer(0x52E0, l),
            LayerAction::TriLayerLower => 0x7C77,
            LayerAction::TriLayerUpper => 0x7C78,
            LayerAction::Lock => 0x7C7B,
        })
    }
}

impl From<KeyAction> for Keycode {
    fn from(action: KeyAction) -> Self {
        action.encode()
    }
}

impl From<LayerAction> for Keycode {
    fn from(action: LayerAction) -> Self {
        action.encode()
    }
}

impl From<Keycode> for KeyAction {
    fn from(keycode: Keycode) -> Self {
        keycode.decode()
    }
}

impl TryFrom<Keycode> for HidUsage {
    type Error = Keycode;
    fn try_from(keycode: Keycode) -> Result<Self, Keycode> {
        Self::from_keycode(keycode).ok_or(keycode)
    }
}

impl TryFrom<Keycode> for ConsumerUsage {
    type Error = Keycode;
    fn try_from(keycode: Keycode) -> Result<Self, Keycode> {
        Self::from_keycode(keycode).ok_or(keycode)
    }
}

impl TryFrom<Keycode> for LayerAction {
    type Error = Keycode;
    fn try_from(keycode: Keycode) -> Result<Self, Keycode> {
        Self::from_keycode(keycode).ok_or(keycode)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hid_usage_boundaries() {
        // QMK keycodes.h: KC_A 0x04 .. KC_EXSEL 0xA4 and KC_LEFT_CTRL 0xE0 .. KC_RIGHT_GUI 0xE7
        // equal their HID usages; 0xA5 (KC_SYSTEM_POWER) and 0xE8 do not.
        for code in [0x04, 0xA4, 0xE0, 0xE7] {
            assert_eq!(HidUsage::try_from(Keycode(code)), Ok(HidUsage(code as u8)));
            assert_eq!(Keycode(code).decode(), KeyAction::Hid(HidUsage(code as u8)));
        }
        assert_eq!(HidUsage::try_from(Keycode(0xA5)), Err(Keycode(0xA5)));
        assert_eq!(Keycode(0xA5).decode(), KeyAction::System(0xA5));
        assert_eq!(Keycode(0xE8).decode(), KeyAction::Other(0xE8));
        assert_eq!(Keycode(0x03).decode(), KeyAction::Other(0x03));
    }

    #[test]
    fn consumer_usages() {
        // QMK keycodes.h and report.h: KC_AUDIO_MUTE, KC_MEDIA_EJECT, KC_LAUNCHPAD
        for (code, usage) in [(0xA8, 0x0E2), (0xB0, 0x0CC), (0xC2, 0x2A0)] {
            assert_eq!(Keycode(code).decode(), KeyAction::Consumer(ConsumerUsage(usage)));
            assert_eq!(ConsumerUsage(usage).encode(), Keycode(code));
        }
        // past KC_LAUNCHPAD, in QMK's consumer range, nothing is defined
        assert_eq!(ConsumerUsage::try_from(Keycode(0xC3)), Err(Keycode(0xC3)));
        assert_eq!(Keycode(0xCC).decode(), KeyAction::Other(0xCC));
        assert_eq!(ConsumerUsage(0x0E5).encode(), Keycode::NO); // Bass Boost: no QMK keycode
    }

    #[test]
    fn encode_inverts_decode() {
        for code in 0..=u16::MAX {
            assert_eq!(Keycode(code).decode().encode(), Keycode(code), "{code:04x}");
        }
        assert_eq!(
            Keycode::from(KeyAction::Layer(LayerAction::Momentary(3))),
            Keycode(0x5223)
        );
        assert_eq!(
            Keycode::from(LayerAction::Tap {
                layer: 2,
                keycode: Keycode(0x04)
            }),
            Keycode(0x4204)
        );
        assert_eq!(KeyAction::Custom(0).encode(), Keycode(0x7E00));
        assert_eq!(
            KeyAction::Modified {
                mods: 0x12,
                usage: HidUsage(0x05)
            }
            .encode(),
            Keycode(0x1205)
        ); // RSFT(KC_B)
    }

    #[test]
    fn layer_ranges() {
        use LayerAction::*;
        // QMK keycodes.h: QK_TO .. QK_ONE_SHOT_LAYER_MAX, 32 layers each
        for (base, action) in [
            (0x5200, To as fn(u8) -> LayerAction),
            (0x5220, Momentary),
            (0x5240, Default),
            (0x5260, Toggle),
            (0x5280, OneShot),
            (0x52C0, TapToggle),
            (0x52E0, PersistentDefault),
        ] {
            assert_eq!(LayerAction::try_from(Keycode(base)).ok(), Some(action(0)));
            assert_eq!(LayerAction::try_from(Keycode(base + 0x1F)).ok(), Some(action(31)));
            assert_eq!(Keycode(base).decode(), KeyAction::Layer(action(0)));
        }
        // LT(layer, kc) = 0x4000 | layer << 8 | kc; LM(layer, mod) = 0x5000 | layer << 5 | mod
        assert_eq!(
            LayerAction::try_from(Keycode(0x4000)).ok(),
            Some(Tap {
                layer: 0,
                keycode: Keycode::NO
            })
        );
        assert_eq!(
            LayerAction::try_from(Keycode(0x4104)).ok(),
            Some(Tap {
                layer: 1,
                keycode: Keycode(0x04)
            })
        );
        assert_eq!(
            LayerAction::try_from(Keycode(0x4FFF)).ok(),
            Some(Tap {
                layer: 15,
                keycode: Keycode(0xFF)
            })
        );
        assert_eq!(
            LayerAction::try_from(Keycode(0x5000)).ok(),
            Some(WithMods { layer: 0, mods: 0 })
        );
        assert_eq!(
            LayerAction::try_from(Keycode(0x5042)).ok(),
            Some(WithMods { layer: 2, mods: 0x02 })
        ); // LM(2, MOD_LSFT)
        assert_eq!(
            LayerAction::try_from(Keycode(0x51FF)).ok(),
            Some(WithMods { layer: 15, mods: 0x1F })
        );
        assert_eq!(LayerAction::try_from(Keycode(0x7C77)).ok(), Some(TriLayerLower));
        assert_eq!(LayerAction::try_from(Keycode(0x7C78)).ok(), Some(TriLayerUpper));
        assert_eq!(LayerAction::try_from(Keycode(0x7C7B)).ok(), Some(Lock));
        // QK_MOD_TAP_MAX, QK_ONE_SHOT_MOD.., QK_SWAP_HANDS, QK_TRI_LAYER_UPPER + 1 .. QK_LAYER_LOCK - 1, KC_A
        for code in [0x3FFF, 0x52A0, 0x52BF, 0x5600, 0x7C79, 0x7C7A, 0x0004] {
            assert_eq!(LayerAction::try_from(Keycode(code)), Err(Keycode(code)), "{code:04x}");
        }
        assert_eq!(Keycode(0x52A2).decode(), KeyAction::OneShotMods(0x02)); // OSM(MOD_LSFT)
        assert_eq!(Keycode(0x5300).decode(), KeyAction::Other(0x5300));
    }
}
