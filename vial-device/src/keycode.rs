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

/// What a keycode is, by QMK keycode range
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum KeycodeKind {
    No,
    Transparent,
    /// A basic code that is a HID keyboard usage (0x04..=0xA4, modifiers 0xE0..=0xE7)
    Hid(HidUsage),
    /// System control: power, sleep, wake
    System(u8),
    /// Consumer control: media, browser, app launch
    Consumer(u8),
    /// QMK mouse keys: cursor, buttons, wheel, acceleration
    Mouse(u8),
    /// A basic key with modifiers; `mods` is QMK's 5-bit mod mask (bit 4: right-hand)
    Modified { mods: u8, usage: HidUsage },
    ModTap(u16),
    LayerTap(u16),
    /// Layer keys: MO, TG, TO, DF, OSL, LM, TT, and one-shot mods
    Layer(u16),
    Macro(u8),
    /// QK_KB_n, the keyboard-level custom keycodes (vial.json `customKeycodes[n]`)
    Custom(u8),
    Other(u16),
}

impl Keycode {
    pub const NO: Keycode = Keycode(0x0000);
    pub const TRANSPARENT: Keycode = Keycode(0x0001);

    pub const fn kind(self) -> KeycodeKind {
        let code = self.0;
        let low = code as u8;
        match code {
            0x0000 => KeycodeKind::No,
            0x0001 => KeycodeKind::Transparent,
            0x0004..=0x00A4 | 0x00E0..=0x00E7 => KeycodeKind::Hid(HidUsage(low)),
            0x00A5..=0x00A7 => KeycodeKind::System(low),
            0x00A8..=0x00CC => KeycodeKind::Consumer(low),
            0x00CD..=0x00DF => KeycodeKind::Mouse(low),
            0x0100..=0x1FFF => KeycodeKind::Modified { mods: (code >> 8) as u8, usage: HidUsage(low) },
            0x2000..=0x3FFF => KeycodeKind::ModTap(code),
            0x4000..=0x4FFF => KeycodeKind::LayerTap(code),
            0x5000..=0x52FF => KeycodeKind::Layer(code),
            0x7700..=0x777F => KeycodeKind::Macro(low & 0x7F),
            0x7E00..=0x7E3F => KeycodeKind::Custom(low & 0x3F),
            _ => KeycodeKind::Other(code),
        }
    }

    /// The HID keyboard usage, if this keycode is a plain key. Otherwise what it is instead:
    /// eg mouse and consumer codes go into other reports.
    pub const fn to_hid(self) -> Result<HidUsage, KeycodeKind> {
        match self.kind() {
            KeycodeKind::Hid(usage) => Ok(usage),
            kind => Err(kind),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hid_usage_boundaries() {
        // QMK keycodes.h: KC_A 0x04 .. KC_EXSEL 0xA4 and KC_LEFT_CTRL 0xE0 .. KC_RIGHT_GUI 0xE7
        // equal their HID usages; 0xA5 (KC_SYSTEM_POWER) and 0xE8 do not.
        assert_eq!(Keycode(0x04).to_hid(), Ok(HidUsage(0x04)));
        assert_eq!(Keycode(0xA4).to_hid(), Ok(HidUsage(0xA4)));
        assert_eq!(Keycode(0xE0).to_hid(), Ok(HidUsage(0xE0)));
        assert_eq!(Keycode(0xE7).to_hid(), Ok(HidUsage(0xE7)));
        assert_eq!(Keycode(0xA5).to_hid(), Err(KeycodeKind::System(0xA5)));
        assert_eq!(Keycode(0xE8).to_hid(), Err(KeycodeKind::Other(0xE8)));
        assert_eq!(Keycode(0x03).to_hid(), Err(KeycodeKind::Other(0x03)));
    }
}
