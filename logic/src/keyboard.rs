//! The HID keyboard report (boot keyboard layout, without the LED output report), built by
//! applying the keycodes active for it.

use fixed::types::I16F16;
use usbd_hid::descriptor::generator_prelude::*;
use via_device::{HidUsage, KeyAction, Keycode};

#[gen_hid_descriptor(
    (collection = APPLICATION, usage_page = GENERIC_DESKTOP, usage = KEYBOARD) = {
        (usage_page = KEYBOARD, usage_min = 0xE0, usage_max = 0xE7) = {
            #[packed_bits = 8] #[item_settings(data,variable,absolute)] modifier=input;
        };
        (usage_min = 0x00, usage_max = 0xFF) = {
            #[item_settings(constant,variable,absolute)] reserved=input;
        };
        (usage_page = KEYBOARD, usage_min = 0x00, usage_max = 0xDD) = {
            #[item_settings(data,array,absolute)] keycodes=input;
        };
    }
)]
#[derive(Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeyboardReport {
    /// bit i: usage 0xE0 + i (LCtrl, LShift, LAlt, LGui, RCtrl, RShift, RAlt, RGui)
    pub modifier: u8,
    pub reserved: u8,
    /// pressed usages, 0 for none
    pub keycodes: [u8; 6],
}

impl KeyboardReport {
    pub const SIZE: usize = core::mem::size_of::<KeyboardReport>();
    pub const DESC_SIZE: usize = KeyboardReport::DESC.len();

    /// Applies one active keycode at `rate`, in [0, 1]: 1 for a key press, the deflection for an
    /// axis. Plain keys and modifiers, and keys with QMK modifiers, are held from
    /// [`crate::PRESS_THRESHOLD`]. Other keycodes do nothing. Past 6 keys, more are dropped.
    pub fn apply_keycode(self, keycode: Keycode, rate: I16F16) -> Self {
        if rate < crate::PRESS_THRESHOLD {
            return self;
        }
        match keycode.decode() {
            KeyAction::Hid(usage) => self.with_usage(usage),
            KeyAction::Modified { mods, usage } => {
                // QMK's 5-bit mod mask: Ctrl, Shift, Alt, Gui, then bit 4 for the right-hand side
                let mut report = self.with_usage(usage);
                report.modifier |= if mods & 0x10 != 0 { (mods & 0x0F) << 4 } else { mods & 0x0F };
                report
            }
            _ => self,
        }
    }

    /// Whether this report must be sent, given the one sent before: it holds keys, so only a change
    /// is sent.
    pub fn needs_send(&self, last: &KeyboardReport) -> bool {
        self != last
    }

    fn with_usage(mut self, HidUsage(usage): HidUsage) -> Self {
        if (0xE0..=0xE7).contains(&usage) {
            self.modifier |= 1 << (usage - 0xE0);
        } else if !self.keycodes.contains(&usage) {
            if let Some(slot) = self.keycodes.iter_mut().find(|k| **k == 0) {
                *slot = usage;
            }
        }
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use via_device::LayerAction;

    /// Applies plain keys, by HID usage
    fn apply(usages: &[u8]) -> KeyboardReport {
        usages.iter().fold(KeyboardReport::default(), |report, &usage| {
            report.apply_keycode(KeyAction::Hid(HidUsage(usage)).encode(), I16F16::ONE)
        })
    }

    fn apply_keycodes(keycodes: &[Keycode]) -> KeyboardReport {
        keycodes.iter().fold(KeyboardReport::default(), |report, &code| report.apply_keycode(code, I16F16::ONE))
    }

    const fn modified(mods: u8, usage: u8) -> Keycode {
        KeyAction::Modified { mods, usage: HidUsage(usage) }.encode()
    }

    #[test]
    fn keys_and_modifiers() {
        let report = apply(&[0x04, 0xE1, 0x05, 0x04]);
        assert_eq!(report, KeyboardReport { modifier: 0x02, reserved: 0, keycodes: [0x04, 0x05, 0, 0, 0, 0] });
    }

    #[test]
    fn qmk_modified_keys() {
        // LCTL(KC_A) 0x0104, RSFT(KC_B) 0x1205, LCTL(LALT(KC_C)) 0x0506
        assert_eq!(apply_keycodes(&[modified(0x01, 0x04)]), KeyboardReport { modifier: 0x01, reserved: 0, keycodes: [0x04, 0, 0, 0, 0, 0] });
        assert_eq!(apply_keycodes(&[modified(0x12, 0x05)]), KeyboardReport { modifier: 0x20, reserved: 0, keycodes: [0x05, 0, 0, 0, 0, 0] });
        assert_eq!(apply_keycodes(&[modified(0x05, 0x06)]).modifier, 0x05);
    }

    #[test]
    fn held_from_half_rate() {
        let report = KeyboardReport::default();
        let a = KeyAction::Hid(HidUsage(0x04)).encode();
        assert_eq!(report.apply_keycode(a, I16F16::from_num(0.49)), report);
        assert_eq!(report.apply_keycode(a, I16F16::from_num(0.5)).keycodes[0], 0x04);
    }

    #[test]
    fn rollover_drops_past_six() {
        let report = apply(&[0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A]);
        assert_eq!(report.keycodes, [0x04, 0x05, 0x06, 0x07, 0x08, 0x09]);
    }

    #[test]
    fn other_keycodes_do_nothing() {
        // KC_NO, KC_TRNS, MS_BTN1, MO(1), KC_SYSTEM_POWER
        let others = [
            KeyAction::No,
            KeyAction::Transparent,
            KeyAction::Mouse(0xD1),
            KeyAction::Layer(LayerAction::Momentary(1)),
            KeyAction::System(0xA5),
        ];
        assert_eq!(apply_keycodes(&others.map(KeyAction::encode)), KeyboardReport::default());
    }

    #[test]
    fn needs_send_on_change() {
        let idle = KeyboardReport::default();
        let held = apply(&[0x04]);
        assert!(!idle.needs_send(&idle));
        assert!(!held.needs_send(&held));
        assert!(held.needs_send(&idle));
        assert!(idle.needs_send(&held));
    }

    #[test]
    fn serializes_in_descriptor_order() {
        let mut buf = [0u8; KeyboardReport::SIZE];
        let report = KeyboardReport { modifier: 0x22, reserved: 0, keycodes: [4, 5, 0, 0, 0, 0] };
        assert_eq!(report.serialize(&mut buf).unwrap(), KeyboardReport::SIZE);
        assert_eq!(buf, [0x22, 0, 4, 5, 0, 0, 0, 0]);
    }
}
