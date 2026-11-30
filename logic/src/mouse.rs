//! The HID mouse report, built by applying the keycodes active for it.

use fixed::types::{I16F16, I32F32};
use rmk_types::keycode::HidKeyCode;
use usbd_hid::descriptor::generator_prelude::*;
use via_device::{KeyAction, Keycode};

use crate::RelativeAccumulator;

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

    /// Applies one keycode active for `dt_ms`, at `rate`, in [0, 1]: 1 for a key press, the
    /// deflection for an axis. A mouse button is held from [`crate::PRESS_THRESHOLD`]; a movement
    /// keycode moves at `rate` times its `speed`, adding its whole ticks to the report and carrying
    /// the fraction in `accum`. Other keycodes do nothing.
    pub fn apply_keycode(
        self,
        keycode: Keycode,
        rate: I16F16,
        speed: &MouseSpeed,
        dt_ms: u64,
        accum: &mut MouseAccumulator,
    ) -> Self {
        use HidKeyCode::*;
        let KeyAction::Mouse(code) = keycode.decode() else {
            return self;
        };
        let cursor = speed.cursor.saturating_mul(rate);
        let wheel = speed.wheel.saturating_mul(rate);
        let mut report = self;
        match HidKeyCode::from(code) {
            button @ (MouseBtn1 | MouseBtn2 | MouseBtn3 | MouseBtn4 | MouseBtn5 | MouseBtn6
            | MouseBtn7 | MouseBtn8) => {
                if rate >= crate::PRESS_THRESHOLD {
                    report.buttons |= 1 << (button as u8 - MouseBtn1 as u8)
                }
            }
            MouseUp => report.y = report.y.saturating_add(accum.y.update(-cursor, dt_ms)),
            MouseDown => report.y = report.y.saturating_add(accum.y.update(cursor, dt_ms)),
            MouseLeft => report.x = report.x.saturating_add(accum.x.update(-cursor, dt_ms)),
            MouseRight => report.x = report.x.saturating_add(accum.x.update(cursor, dt_ms)),
            MouseWheelUp => {
                report.wheel = report
                    .wheel
                    .saturating_add(accum.wheel.update(wheel, dt_ms))
            }
            MouseWheelDown => {
                report.wheel = report
                    .wheel
                    .saturating_add(accum.wheel.update(-wheel, dt_ms))
            }
            MouseWheelLeft => {
                report.pan = report.pan.saturating_add(accum.pan.update(-wheel, dt_ms))
            }
            MouseWheelRight => {
                report.pan = report.pan.saturating_add(accum.pan.update(wheel, dt_ms))
            }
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

/// Movement speeds at a rate of 1 (a key press, or full deflection), in ticks per second
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MouseSpeed {
    pub cursor: I16F16,
    pub wheel: I16F16,
}

/// Each report axis' fractional ticks, carried over to the next report
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MouseAccumulator {
    x: RelativeAccumulator,
    y: RelativeAccumulator,
    wheel: RelativeAccumulator,
    pan: RelativeAccumulator,
}

/// QMK mouse keys' top speed, in ticks per second: `steps` ticks every `interval_ms`, saturating.
/// An interval of 0 counts as 1 ms.
pub fn top_speed(steps: u32, interval_ms: u16) -> I16F16 {
    I16F16::saturating_from_num(
        I32F32::saturating_from_num(u64::from(steps) * 1000) / I32F32::from_num(interval_ms.max(1)),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use via_device::HidUsage;

    const SPEED: MouseSpeed = MouseSpeed {
        cursor: I16F16::lit("100"),
        wheel: I16F16::lit("10"),
    };

    /// The report of `keycodes`, each at its rate for `dt_ms`
    fn apply(
        keycodes: &[(HidKeyCode, f32)],
        dt_ms: u64,
        accum: &mut MouseAccumulator,
    ) -> MouseReport {
        keycodes
            .iter()
            .fold(MouseReport::default(), |report, &(code, rate)| {
                report.apply_keycode(
                    KeyAction::Mouse(code as u8).encode(),
                    I16F16::from_num(rate),
                    &SPEED,
                    dt_ms,
                    accum,
                )
            })
    }

    /// The report of `keycodes`, each at its rate for 1 s, from nothing carried over
    fn report(keycodes: &[(HidKeyCode, f32)]) -> MouseReport {
        apply(keycodes, 1000, &mut MouseAccumulator::default())
    }

    #[test]
    fn buttons_are_held_from_half_rate() {
        use HidKeyCode::*;
        assert_eq!(report(&[(MouseBtn1, 1.0), (MouseBtn8, 0.5)]).buttons, 0x81);
        assert_eq!(report(&[(MouseBtn4, 1.0), (MouseBtn4, 1.0)]).buttons, 0x08);
        assert_eq!(report(&[(MouseBtn1, 0.49)]).buttons, 0);
    }

    #[test]
    fn movement_follows_rate_and_speed() {
        use HidKeyCode::*;
        let up_right = report(&[
            (MouseUp, 1.0),
            (MouseRight, 0.5),
            (MouseWheelDown, 1.0),
            (MouseWheelLeft, 0.25),
        ]);
        assert_eq!(
            up_right,
            MouseReport {
                buttons: 0,
                x: 50,
                y: -100,
                wheel: -10,
                pan: -3
            }
        ); // -2.5 floors
        let down_left = report(&[
            (MouseDown, 1.0),
            (MouseLeft, 1.0),
            (MouseWheelUp, 1.0),
            (MouseWheelRight, 1.0),
        ]);
        assert_eq!(
            down_left,
            MouseReport {
                buttons: 0,
                x: -100,
                y: 100,
                wheel: 10,
                pan: 10
            }
        );
    }

    #[test]
    fn inputs_add_up_and_saturate() {
        use HidKeyCode::*;
        assert_eq!(
            report(&[(MouseWheelUp, 1.0), (MouseWheelDown, 0.5)]).wheel,
            5
        );
        assert_eq!(report(&[(MouseRight, 1.0), (MouseRight, 1.0)]).x, i8::MAX);
        assert_eq!(report(&[(MouseLeft, 1.0), (MouseLeft, 1.0)]).x, i8::MIN);
    }

    #[test]
    fn other_keycodes_do_nothing() {
        let mut accum = MouseAccumulator::default();
        let report = MouseReport::default();
        for code in [
            KeyAction::No,
            KeyAction::Transparent,
            KeyAction::Hid(HidUsage(0x04)),
            KeyAction::Modified {
                mods: 0x01,
                usage: HidUsage(0x04),
            },
            KeyAction::Mouse(HidKeyCode::MouseAccel0 as u8),
        ] {
            assert_eq!(
                report.apply_keycode(code.encode(), I16F16::ONE, &SPEED, 1000, &mut accum),
                report
            );
        }
        assert_eq!(accum, MouseAccumulator::default());
    }

    #[test]
    fn carries_fractions() {
        use HidKeyCode::*;
        let mut accum = MouseAccumulator::default();
        // 100 and 5 ticks/s, over 50 ms: 5 and 0.25 ticks
        let reports: Vec<_> = (0..4)
            .map(|_| {
                apply(
                    &[(MouseBtn1, 1.0), (MouseRight, 1.0), (MouseWheelUp, 0.5)],
                    50,
                    &mut accum,
                )
            })
            .collect();
        assert!(reports
            .iter()
            .all(|r| r.buttons == 1 && r.x == 5 && r.y == 0 && r.pan == 0));
        assert_eq!(
            reports.iter().map(|r| r.wheel).collect::<Vec<_>>(),
            [0, 0, 0, 1]
        );
    }

    #[test]
    fn top_speeds() {
        assert_eq!(top_speed(1, 16), I16F16::from_num(62.5));
        assert_eq!(top_speed(80, 20), I16F16::from_num(4000)); // QMK's defaults: 8 x 10 per 20 ms
        assert_eq!(top_speed(1, 0), I16F16::from_num(1000));
        assert_eq!(top_speed(u32::MAX, 1), I16F16::MAX);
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
        let report = MouseReport {
            buttons: 0x81,
            x: 1,
            y: -1,
            wheel: 2,
            pan: -2,
        };
        assert_eq!(report.serialize(&mut buf).unwrap(), MouseReport::SIZE);
        assert_eq!(buf, [0x81, 0x01, 0xFF, 0x02, 0xFE]);
    }
}
