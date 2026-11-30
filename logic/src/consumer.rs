//! The HID consumer control report (media, browser and app launch keys), built by applying the
//! keycodes active for it.

use fixed::types::I16F16;
use usbd_hid::descriptor::generator_prelude::*;
use via_device::{ConsumerUsage, KeyAction};

#[gen_hid_descriptor(
    (collection = APPLICATION, usage_page = CONSUMER, usage = CONSUMER_CONTROL) = {
        (usage_page = CONSUMER, usage_min = 0x00, usage_max = 0x2A0) = {
            #[item_settings(data,array,absolute,not_null)] usage=input;
        };
    }
)]

/// Can't derive `defmt::Format` because `usage` is unaligned.
#[derive(Default)]
pub struct ConsumerReport {
    pub usage: u16,
}

impl ConsumerReport {
    pub const SIZE: usize = core::mem::size_of::<ConsumerReport>();
    pub const DESC_SIZE: usize = ConsumerReport::DESC.len();

    /// Applies one active key action at `rate`, in [0, 1]: 1 for a key press, the deflection for
    /// an axis. A consumer key is held from [`crate::PRESS_THRESHOLD`]; the report holds one, so
    /// the first applied wins. Other actions do nothing.
    pub fn apply_action(self, action: KeyAction, rate: I16F16) -> Self {
        match action {
            KeyAction::Consumer(ConsumerUsage(usage)) if self.usage == 0 && rate >= crate::PRESS_THRESHOLD => {
                Self { usage }
            }
            _ => self,
        }
    }

    /// Whether this report must be sent, given the one sent before: it holds a key, so only a
    /// change is sent.
    pub fn needs_send(&self, last: &ConsumerReport) -> bool {
        self != last
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use via_device::Keycode;

    fn apply(keycodes: &[(u16, f32)]) -> ConsumerReport {
        keycodes
            .iter()
            .fold(ConsumerReport::default(), |report, &(code, rate)| {
                report.apply_action(Keycode(code).decode(), I16F16::from_num(rate))
            })
    }

    #[test]
    fn first_held_key_wins() {
        // KC_AUDIO_VOL_UP, KC_AUDIO_MUTE
        assert_eq!({ apply(&[(0xA9, 1.0), (0xA8, 1.0)]).usage }, 0x0E9);
        assert_eq!({ apply(&[(0xA9, 0.49), (0xA8, 0.5)]).usage }, 0x0E2);
    }

    #[test]
    fn other_keycodes_do_nothing() {
        // KC_NO, KC_A, MS_BTN1, KC_SYSTEM_POWER, and a code in QMK's consumer range it doesn't define
        assert_eq!(
            apply(&[(0x00, 1.0), (0x04, 1.0), (0xD1, 1.0), (0xA5, 1.0), (0xCC, 1.0)]),
            ConsumerReport::default()
        );
    }

    #[test]
    fn serializes_as_a_little_endian_usage() {
        let mut buf = [0u8; ConsumerReport::SIZE];
        assert_eq!(
            ConsumerReport { usage: 0x0E9 }.serialize(&mut buf).unwrap(),
            ConsumerReport::SIZE
        );
        assert_eq!(buf, [0xE9, 0x00]);
    }
}
