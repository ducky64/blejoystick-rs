//! The HID keyboard report (boot keyboard layout, without the LED output report), built by
//! applying the keycodes active for it.

use fixed::types::I16F16;
use usbd_hid::descriptor::generator_prelude::*;
use via_device::{HidUsage, KeyAction};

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

    /// Applies one active key action at `rate`, in [0, 1]: 1 for a key press, the deflection for
    /// an axis. Plain keys and modifiers, and keys with QMK modifiers, are held from
    /// [`crate::PRESS_THRESHOLD`]. Other actions do nothing. Past 6 keys, more are dropped.
    pub fn apply_action(self, action: KeyAction, rate: I16F16) -> Self {
        if rate < crate::PRESS_THRESHOLD {
            return self;
        }
        match action {
            KeyAction::Hid(usage) => self.with_usage(usage),
            KeyAction::Modified { mods, usage } => {
                // QMK's 5-bit mod mask: Ctrl, Shift, Alt, Gui, then bit 4 for the right-hand side
                let mut report = self.with_usage(usage);
                report.modifier |= if mods & 0x10 != 0 {
                    (mods & 0x0F) << 4
                } else {
                    mods & 0x0F
                };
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
    use rmk_types::keycode::HidKeyCode;
    use via_device::LayerAction;

    const A: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::A as u8));
    const B: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::B as u8));
    const C: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::C as u8));
    const D: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::D as u8));
    const E: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::E as u8));
    const F: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::F as u8));
    const G: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::G as u8));
    const LSFT: KeyAction = KeyAction::Hid(HidUsage(HidKeyCode::LShift as u8));

    /// Applies `actions`, pressed
    fn apply_actions(actions: &[KeyAction]) -> KeyboardReport {
        actions.iter().fold(KeyboardReport::default(), |report, &action| {
            report.apply_action(action, I16F16::ONE)
        })
    }

    /// `code` with QMK's 5-bit mod mask `mods`
    const fn modified(mods: u8, code: HidKeyCode) -> KeyAction {
        KeyAction::Modified {
            mods,
            usage: HidUsage(code as u8),
        }
    }

    #[test]
    fn keys_and_modifiers() {
        let report = apply_actions(&[A, LSFT, B, A]);
        assert_eq!(
            report,
            KeyboardReport {
                modifier: 0x02,
                reserved: 0,
                keycodes: [0x04, 0x05, 0, 0, 0, 0]
            }
        );
    }

    #[test]
    fn qmk_modified_keys() {
        // LCTL(KC_A) 0x0104, RSFT(KC_B) 0x1205, LCTL(LALT(KC_C)) 0x0506
        assert_eq!(
            apply_actions(&[modified(0x01, HidKeyCode::A)]),
            KeyboardReport {
                modifier: 0x01,
                reserved: 0,
                keycodes: [0x04, 0, 0, 0, 0, 0]
            }
        );
        assert_eq!(
            apply_actions(&[modified(0x12, HidKeyCode::B)]),
            KeyboardReport {
                modifier: 0x20,
                reserved: 0,
                keycodes: [0x05, 0, 0, 0, 0, 0]
            }
        );
        assert_eq!(apply_actions(&[modified(0x05, HidKeyCode::C)]).modifier, 0x05);
    }

    #[test]
    fn held_from_half_rate() {
        let report = KeyboardReport::default();
        assert_eq!(report.apply_action(A, I16F16::from_num(0.49)), report);
        assert_eq!(report.apply_action(A, I16F16::from_num(0.5)).keycodes[0], 0x04);
    }

    #[test]
    fn rollover_drops_past_six() {
        let report = apply_actions(&[A, B, C, D, E, F, G]);
        assert_eq!(report.keycodes, [0x04, 0x05, 0x06, 0x07, 0x08, 0x09]);
    }

    #[test]
    fn other_keycodes_do_nothing() {
        let others = [
            KeyAction::No,
            KeyAction::Transparent,
            KeyAction::Mouse(HidKeyCode::MouseBtn1 as u8),
            KeyAction::Layer(LayerAction::Momentary(1)),
            KeyAction::System(HidKeyCode::SystemPower as u8),
        ];
        assert_eq!(apply_actions(&others), KeyboardReport::default());
    }

    #[test]
    fn needs_send_on_change() {
        let idle = KeyboardReport::default();
        let held = apply_actions(&[A]);
        assert!(!idle.needs_send(&idle));
        assert!(!held.needs_send(&held));
        assert!(held.needs_send(&idle));
        assert!(idle.needs_send(&held));
    }

    #[test]
    fn serializes_in_descriptor_order() {
        let mut buf = [0u8; KeyboardReport::SIZE];
        let report = KeyboardReport {
            modifier: 0x22,
            reserved: 0,
            keycodes: [4, 5, 0, 0, 0, 0],
        };
        assert_eq!(report.serialize(&mut buf).unwrap(), KeyboardReport::SIZE);
        assert_eq!(buf, [0x22, 0, 4, 5, 0, 0, 0, 0]);
    }
}
