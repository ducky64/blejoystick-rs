//! Vial's QMK settings (`FE 09` .. `FE 0C`): numbered settings ("qsids") the GUI shows in its
//! QMK Settings tab, for the qsids the device lists.
//!
//! The GUI knows each qsid's title, tab and width from its own
//! [qmk_settings.json](https://github.com/vial-kb/vial-gui/blob/main/src/main/resources/base/qmk_settings.json);
//! values are unsigned little endian of that width. Firmware side:
//! [vial-qmk `qmk_settings.c`](https://github.com/vial-kb/vial-qmk/blob/vial/quantum/qmk_settings.c).

use crate::command::{Command, VialCommand};
use crate::{Capability, Error, Packet};

/// qsids, as vial-qmk's `qmk_settings.c` numbers them, with their widths in bytes.
pub mod qsid {
    pub const GRAVE_ESC_OVERRIDE: u16 = 1; // 1 byte
    pub const COMBO_TERM: u16 = 2; // ms, 2 bytes
    pub const AUTO_SHIFT: u16 = 3; // 1 byte
    pub const AUTO_SHIFT_TIMEOUT: u16 = 4; // ms, 2 bytes
    pub const ONESHOT_TAP_TOGGLE: u16 = 5; // 1 byte
    pub const ONESHOT_TIMEOUT: u16 = 6; // ms (or 0 for never), 2 bytes
    pub const TAPPING_TERM: u16 = 7; // ms, 2 bytes
    pub const MOUSEKEY_DELAY: u16 = 9; // ms, 2 bytes
    pub const MOUSEKEY_INTERVAL: u16 = 10; // ms, 2 bytes
    pub const MOUSEKEY_MOVE_DELTA: u16 = 11; // Steps, 2 bytes
    pub const MOUSEKEY_MAX_SPEED: u16 = 12;    // Steps, 2 bytes
    pub const MOUSEKEY_TIME_TO_MAX: u16 = 13;  // 2 bytes
    pub const MOUSEKEY_WHEEL_DELAY: u16 = 14;  // ms, 2 bytes
    pub const MOUSEKEY_WHEEL_INTERVAL: u16 = 15;   // ms, 2 bytes
    pub const MOUSEKEY_WHEEL_MAX_SPEED: u16 = 16;  // Steps per movement, 2 bytes
    pub const MOUSEKEY_WHEEL_TIME_TO_MAX: u16 = 17;  // 2 bytes
    pub const TAP_CODE_DELAY: u16 = 18; // ms, 2 bytes
    pub const TAP_HOLD_CAPS_DELAY: u16 = 19; // ms, 2 bytes
    pub const TAPPING_TOGGLE: u16 = 20;  // 1 byte
    pub const MAGIC: u16 = 21; // 4 bytes
    pub const QUICK_TAP_TERM: u16 = 25; // ms, 2 bytes
    pub const FLOW_TAP_TERM: u16 = 27; // ms, 2 bytes
}

/// Settings storage. Values are unsigned little endian, of the width the GUI expects for the qsid.
pub trait QmkSettingsBackend {
    /// The supported qsids, ascending. The GUI only shows these.
    const QSIDS: &'static [u16];
    /// Writes the value of `qsid` to the start of `value`, which fits any setting.
    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error>;
    /// Sets `qsid` from the start of `value`, which holds at least its width.
    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error>;
    /// Restores every setting's default.
    fn reset(&mut self);
}

/// A host write, as reported by [`crate::OnChange`]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum QmkSettingsChange {
    Set(u16),
    Reset,
}

/// The QMK settings capability, over a [`QmkSettingsBackend`].
///
/// List it before [`crate::Vial`], which otherwise answers the query with "no settings".
pub struct QmkSettings<B: QmkSettingsBackend>(pub B);

/// Status byte of get / set responses
const OK: u8 = 0;
const FAILED: u8 = 0xFF;

impl<B: QmkSettingsBackend> Capability for QmkSettings<B> {
    fn process(&mut self, packet: &mut Packet) -> bool {
        let Ok(Command::Vial(command)) = Command::try_from(&*packet) else {
            return false;
        };
        let qsid = u16::from_le_bytes([packet[2], packet[3]]);
        match command {
            VialCommand::QmkSettingsQuery => {
                // the qsids above the given one, as many as fit, padded with 0xFFFF; the GUI
                // queries again from the largest until it reads 0xFFFF
                packet.fill(0xFF);
                let above = B::QSIDS.iter().filter(|&&id| id > qsid && id != 0xFFFF);
                for (slot, id) in packet.chunks_exact_mut(2).zip(above) {
                    slot.copy_from_slice(&id.to_le_bytes());
                }
            }
            VialCommand::QmkSettingsGet => {
                packet.fill(0);
                packet[0] = match self.0.get(qsid, &mut packet[1..]) {
                    Ok(()) => OK,
                    Err(Error) => FAILED,
                };
            }
            VialCommand::QmkSettingsSet => {
                // the response is the request, with the status in byte 0
                let mut value = [0; 28];
                value.copy_from_slice(&packet[4..]);
                packet[0] = match self.0.set(qsid, &value) {
                    Ok(()) => OK,
                    Err(Error) => FAILED,
                };
            }
            // no response is read
            VialCommand::QmkSettingsReset => self.0.reset(),
            _ => return false,
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::PacketHandler;

    #[derive(Default)]
    struct Two {
        timeout: u16,
        interval: u16,
    }

    impl QmkSettingsBackend for Two {
        const QSIDS: &'static [u16] = &[qsid::ONESHOT_TIMEOUT, qsid::MOUSEKEY_INTERVAL];

        fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
            let v = match qsid {
                qsid::ONESHOT_TIMEOUT => self.timeout,
                qsid::MOUSEKEY_INTERVAL => self.interval,
                _ => return Err(Error),
            };
            value[..2].copy_from_slice(&v.to_le_bytes());
            Ok(())
        }

        fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
            let v = u16::from_le_bytes([value[0], value[1]]);
            match qsid {
                qsid::ONESHOT_TIMEOUT => self.timeout = v,
                qsid::MOUSEKEY_INTERVAL => self.interval = v,
                _ => return Err(Error),
            }
            Ok(())
        }

        fn reset(&mut self) {
            *self = Self::default();
        }
    }

    fn run(settings: &mut QmkSettings<Two>, bytes: &[u8]) -> Packet {
        let mut packet = [0; 32];
        packet[..bytes.len()].copy_from_slice(bytes);
        assert!(settings.process(&mut packet), "{bytes:02x?}");
        packet
    }

    #[test]
    fn query_lists_qsids_above() {
        let mut settings = QmkSettings(Two::default());
        let from_0 = run(&mut settings, &[0xFE, 0x09, 0x00, 0x00]);
        assert_eq!(from_0[..6], [6, 0, 10, 0, 0xFF, 0xFF]);
        assert!(from_0[4..].iter().all(|&b| b == 0xFF));
        assert_eq!(
            run(&mut settings, &[0xFE, 0x09, 6, 0])[..4],
            [10, 0, 0xFF, 0xFF]
        );
        assert!(run(&mut settings, &[0xFE, 0x09, 10, 0])
            .iter()
            .all(|&b| b == 0xFF));
    }

    #[test]
    fn query_pages_past_16() {
        struct Many;
        impl QmkSettingsBackend for Many {
            const QSIDS: &'static [u16] = &[
                1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
            ];
            fn get(&self, _: u16, _: &mut [u8]) -> Result<(), Error> {
                Ok(())
            }
            fn set(&mut self, _: u16, _: &[u8]) -> Result<(), Error> {
                Ok(())
            }
            fn reset(&mut self) {}
        }
        let mut settings = QmkSettings(Many);
        let mut packet = [0; 32];
        packet[..4].copy_from_slice(&[0xFE, 0x09, 0, 0]);
        settings.process(&mut packet);
        assert_eq!(packet[30..], [17, 0]); // 16 qsids, no terminator
        packet = [0; 32];
        packet[..4].copy_from_slice(&[0xFE, 0x09, 17, 0]);
        settings.process(&mut packet);
        assert_eq!(packet[..6], [18, 0, 19, 0, 0xFF, 0xFF]);
    }

    #[test]
    fn get_set_reset() {
        let mut settings = QmkSettings(Two::default());
        let set = run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x34, 0x12]);
        assert_eq!(set[..6], [OK, 0x0B, 10, 0, 0x34, 0x12]);
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0A, 10, 0])[..4],
            [OK, 0x34, 0x12, 0]
        );
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 6, 0])[..3], [OK, 0, 0]);
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 7, 0])[0], FAILED);
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 7, 0, 1])[0], FAILED);
        run(&mut settings, &[0xFE, 0x0C]);
        assert_eq!(settings.0.interval, 0);
    }

    #[test]
    fn claims_the_query_before_vial() {
        let mut device = crate::ViaDevice::new(
            crate::Keymap::<1, 1, 1>::empty(),
            (QmkSettings(Two::default()), crate::Vial::new(&[], 0)),
        );
        let mut packet = [0; 32];
        packet[..4].copy_from_slice(&[0xFE, 0x09, 0, 0]);
        device.process(&mut packet);
        assert_eq!(packet[..2], [6, 0]);
    }
}
