//! The HID mouse report, built by applying the keycodes active for it.

use rmk_types::keycode::HidKeyCode;
use usbd_hid::descriptor::generator_prelude::*;
use vial_device::{Keycode, KeycodeKind};

#[gen_hid_descriptor(
    (collection = APPLICATION, usage_page = GENERIC_DESKTOP, usage = MOUSE) = {
        (collection = PHYSICAL, usage = POINTER) = {
            (usage_page = BUTTON, usage_min = BUTTON_1, usage_max = BUTTON_8) = {
                #[packed_bits = 8] #[item_settings(data,variable,absolute)] buttons=input;
            };
            (usage_page = GENERIC_DESKTOP,) = {
                (usage = X,) = {
                    #[item_settings(data,variable,relative)] x=input;
                };
                (usage = Y,) = {
                    #[item_settings(data,variable,relative)] y=input;
                };
                (usage = WHEEL,) = {
                    #[item_settings(data,variable,relative)] wheel=input;
                };
            };
            (usage_page = CONSUMER,) = {
                (usage = AC_PAN,) = {
                    #[item_settings(data,variable,relative)] pan=input;
                };
            };
        };
    }
)]
#[derive(Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MouseReport {
    pub buttons: u8,
    /// positive right
    pub x: i8,
    /// positive down
    pub y: i8,
    /// positive up
    pub wheel: i8,
    /// positive right
    pub pan: i8,
}

impl MouseReport {
    pub const SIZE: usize = core::mem::size_of::<MouseReport>();
    pub const DESC_SIZE: usize = MouseReport::DESC.len();

    /// Applies one active keycode: a mouse button is held, and a movement keycode moves `ticks` in
    /// its direction. Movement needs `ticks`, as from an encoder-like axis; a plain key press
    /// passes `None`. Other keycodes do nothing.
    pub fn apply_keycode(self, keycode: Keycode, ticks: Option<i8>) -> Self {
        use HidKeyCode::*;
        let KeycodeKind::Mouse(code) = keycode.kind() else {
            return self;
        };
        let ticks = ticks.unwrap_or(0);
        let mut report = self;
        match HidKeyCode::from(code) {
            button @ (MouseBtn1 | MouseBtn2 | MouseBtn3 | MouseBtn4 | MouseBtn5 | MouseBtn6 | MouseBtn7 | MouseBtn8) => {
                report.buttons |= 1 << (button as u8 - MouseBtn1 as u8)
            }
            MouseUp => report.y = report.y.saturating_sub(ticks),
            MouseDown => report.y = report.y.saturating_add(ticks),
            MouseLeft => report.x = report.x.saturating_sub(ticks),
            MouseRight => report.x = report.x.saturating_add(ticks),
            MouseWheelUp => report.wheel = report.wheel.saturating_add(ticks),
            MouseWheelDown => report.wheel = report.wheel.saturating_sub(ticks),
            MouseWheelLeft => report.pan = report.pan.saturating_sub(ticks),
            MouseWheelRight => report.pan = report.pan.saturating_add(ticks),
            _ => {}
        }
        report
    }

    /// Whether this report must be sent, given the one sent before: movement is relative, so a
    /// report that moves is sent even when it repeats.
    pub fn needs_send(&self, last: &MouseReport) -> bool {
        self != last || self.x != 0 || self.y != 0 || self.wheel != 0 || self.pan != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keycode(code: HidKeyCode) -> Keycode {
        Keycode(code as u16)
    }

    fn apply(keycodes: &[(HidKeyCode, Option<i8>)]) -> MouseReport {
        keycodes.iter().fold(MouseReport::default(), |report, &(code, ticks)| report.apply_keycode(keycode(code), ticks))
    }

    #[test]
    fn buttons_are_held() {
        use HidKeyCode::*;
        assert_eq!(apply(&[(MouseBtn1, None), (MouseBtn8, Some(3))]).buttons, 0x81);
        assert_eq!(apply(&[(MouseBtn4, None), (MouseBtn4, None)]).buttons, 0x08);
    }

    #[test]
    fn movement_follows_ticks() {
        use HidKeyCode::*;
        let report = apply(&[(MouseUp, Some(2)), (MouseRight, Some(3)), (MouseWheelDown, Some(4)), (MouseWheelLeft, Some(5))]);
        assert_eq!(report, MouseReport { buttons: 0, x: 3, y: -2, wheel: -4, pan: -5 });
        let report = apply(&[(MouseDown, Some(2)), (MouseLeft, Some(3)), (MouseWheelUp, Some(4)), (MouseWheelRight, Some(5))]);
        assert_eq!(report, MouseReport { buttons: 0, x: -3, y: 2, wheel: 4, pan: 5 });
        assert_eq!(apply(&[(MouseUp, None)]), MouseReport::default());
    }

    #[test]
    fn movement_sums_and_saturates() {
        use HidKeyCode::*;
        assert_eq!(apply(&[(MouseWheelUp, Some(3)), (MouseWheelDown, Some(5))]).wheel, -2);
        assert_eq!(apply(&[(MouseRight, Some(100)), (MouseRight, Some(100))]).x, i8::MAX);
        assert_eq!(apply(&[(MouseRight, Some(-100)), (MouseRight, Some(-100))]).x, i8::MIN);
    }

    #[test]
    fn other_keycodes_do_nothing() {
        let report = MouseReport::default();
        for code in [Keycode::NO, Keycode::TRANSPARENT, Keycode(0x04), Keycode(0x0104), Keycode(HidKeyCode::MouseAccel0 as u16)] {
            assert_eq!(report.apply_keycode(code, Some(1)), report);
        }
    }

    #[test]
    fn needs_send() {
        let idle = MouseReport::default();
        let pressed = MouseReport { buttons: 1, ..idle };
        let moving = MouseReport { x: 1, ..idle };
        assert!(!idle.needs_send(&idle));
        assert!(!pressed.needs_send(&pressed));
        assert!(pressed.needs_send(&idle));
        assert!(idle.needs_send(&pressed)); // release
        assert!(moving.needs_send(&moving));
        assert!(idle.needs_send(&moving)); // movement stops; harmless, as it moves by 0
    }

    #[test]
    fn serializes_in_descriptor_order() {
        let mut buf = [0u8; MouseReport::SIZE];
        let report = MouseReport { buttons: 0x81, x: 1, y: -1, wheel: 2, pan: -2 };
        assert_eq!(report.serialize(&mut buf).unwrap(), MouseReport::SIZE);
        assert_eq!(buf, [0x81, 0x01, 0xFF, 0x02, 0xFE]);
    }
}
