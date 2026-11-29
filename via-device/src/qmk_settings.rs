//! Vial's QMK settings (`FE 09` .. `FE 0C`): numbered settings ("qsids") the GUI shows in its
//! QMK Settings tab, for the qsids the device lists.
//!
//! The GUI knows each qsid's title, tab and width from its own
//! [qmk_settings.json](https://github.com/vial-kb/vial-gui/blob/main/src/main/resources/base/qmk_settings.json).
//! Firmware side: [vial-qmk `qmk_settings.c`](https://github.com/vial-kb/vial-qmk/blob/vial/quantum/qmk_settings.c).
//!
//! A device defines its settings as a [`QmkSettingsContainer`]: a struct whose fields are the
//! qsids' [`Setting`]s, as named in [`qsid`]. Every container is a [`QmkSettingsBackend`], which
//! exchanges each value as a little endian u32: the GUI writes only its width's low bytes and zero
//! pads the rest, and reads only those. As in vial-qmk, values are not validated, besides fitting
//! their type: the device copes with any value where it uses it. Persisting the container is up to
//! the device; a [`Setting`] serializes as its value.

use core::ops::{Deref, DerefMut};

use crate::command::{Command, VialCommand};
use crate::{Capability, Error, Packet};

/// A `QSID` setting value with data type `T` and metadata (qsid) in the parameter.
/// Use instances of these as the settings value, and it derefs to `T``.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(transparent)
)]
#[cfg_attr(
    feature = "postcard",
    derive(postcard::experimental::max_size::MaxSize)
)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Setting<T, const QSID: u16>(pub T);

impl<T, const QSID: u16> Setting<T, QSID> {
    pub const QSID: u16 = QSID;
}

impl<T, const QSID: u16> Deref for Setting<T, QSID> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T, const QSID: u16> DerefMut for Setting<T, QSID> {
    fn deref_mut(&mut self) -> &mut T {
        &mut self.0
    }
}

/// Every qsid vial-qmk implements, as the [`Setting`] of its value's type.
pub mod qsid {
    use super::Setting;

    /// Grave Escape flags: always Escape with bit 0 Alt, 1 Control, 2 GUI, 3 Shift
    pub type GraveEscOverride = Setting<u8, 1>;
    /// ms
    pub type ComboTerm = Setting<u16, 2>;
    /// Auto Shift flags: bit 0 enable, 1 modifiers, 2 no special keys, 3 no numeric, 4 no alpha,
    /// 5 keyrepeat, 6 no keyrepeat past the timeout
    pub type AutoShift = Setting<u8, 3>;
    /// ms
    pub type AutoShiftTimeout = Setting<u16, 4>;
    /// taps
    pub type OneshotTapToggle = Setting<u8, 5>;
    /// ms, 0 for never
    pub type OneshotTimeout = Setting<u16, 6>;
    /// ms
    pub type TappingTerm = Setting<u16, 7>;
    /// ms
    pub type MousekeyDelay = Setting<u16, 9>;
    /// ms
    pub type MousekeyInterval = Setting<u16, 10>;
    /// steps
    pub type MousekeyMoveDelta = Setting<u16, 11>;
    /// steps
    pub type MousekeyMaxSpeed = Setting<u16, 12>;
    /// intervals
    pub type MousekeyTimeToMax = Setting<u16, 13>;
    /// ms
    pub type MousekeyWheelDelay = Setting<u16, 14>;
    /// ms
    pub type MousekeyWheelInterval = Setting<u16, 15>;
    /// steps per movement
    pub type MousekeyWheelMaxSpeed = Setting<u16, 16>;
    /// intervals
    pub type MousekeyWheelTimeToMax = Setting<u16, 17>;
    /// ms
    pub type TapCodeDelay = Setting<u16, 18>;
    /// ms
    pub type TapHoldCapsDelay = Setting<u16, 19>;
    /// taps
    pub type TappingToggle = Setting<u8, 20>;
    /// Magic keymap flags, bits 0-9: swap Control / Caps Lock, Caps Lock as Control, swap
    /// LAlt / LGui, swap RAlt / RGui, no GUI, swap Grave / Escape, swap Backslash / Backspace,
    /// NKRO, swap LCtrl / LGui, swap RCtrl / RGui
    pub type Magic = Setting<u32, 21>;
    pub type PermissiveHold = Setting<u8, 22>;
    pub type HoldOnOtherKeyPress = Setting<u8, 23>;
    pub type RetroTapping = Setting<u8, 24>;
    /// ms
    pub type QuickTapTerm = Setting<u16, 25>;
    pub type ChordalHold = Setting<u8, 26>;
    /// ms
    pub type FlowTapTerm = Setting<u16, 27>;
}

/// A setting, as the backend exchanges it
pub trait QmkField {
    const QSID: u16;
    fn get(&self) -> u32;
    /// Fails if `value` doesn't fit
    fn set(&mut self, value: u32) -> Result<(), Error>;
}

impl<T: Copy + Into<u32> + TryFrom<u32>, const QSID: u16> QmkField for Setting<T, QSID> {
    const QSID: u16 = QSID;

    fn get(&self) -> u32 {
        self.0.into()
    }

    fn set(&mut self, value: u32) -> Result<(), Error> {
        self.0 = T::try_from(value).map_err(|_| Error)?;
        Ok(())
    }
}

/// A container's settings: a tuple of `&mut` [`QmkField`]s, of up to 26
pub trait QmkFields {
    /// In tuple order
    const QSIDS: &'static [u16];
    fn get(&self, qsid: u16) -> Option<u32>;
    fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>>;
}

macro_rules! impl_fields {
    () => {};
    ($first:ident $($rest:ident)*) => {
        impl<'a, $first: QmkField, $($rest: QmkField),*> QmkFields for (&'a mut $first, $(&'a mut $rest,)*) {
            const QSIDS: &'static [u16] = &[$first::QSID, $($rest::QSID),*];

            #[allow(non_snake_case)]
            fn get(&self, qsid: u16) -> Option<u32> {
                let ($first, $($rest,)*) = self;
                if qsid == $first::QSID {
                    return Some($first.get());
                }
                $(if qsid == $rest::QSID {
                    return Some($rest.get());
                })*
                None
            }

            #[allow(non_snake_case)]
            fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>> {
                let ($first, $($rest,)*) = self;
                if qsid == $first::QSID {
                    return Some($first.set(value));
                }
                $(if qsid == $rest::QSID {
                    return Some($rest.set(value));
                })*
                None
            }
        }
        impl_fields!($($rest)*);
    };
}
impl_fields!(A B C D E F G H I J K L M N O P Q R S T U V W X Y Z);

/// A device's settings: a struct of [`Setting`]s, named by their [`qsid`] aliases. `Default` gives
/// the values reset restores.
///
/// [`Self::fields`] must be defined to list every field, this is checked for validity at compile time.
/// ```
/// # use via_device::{qsid, QmkFields, QmkSettingsContainer, Setting};
/// #[derive(Clone, Copy)]
/// struct MySettings {
///     oneshot_timeout_ms: qsid::OneshotTimeout,
///     interval_ms: qsid::MousekeyInterval,
/// }
///
/// impl Default for MySettings {
///     fn default() -> Self {
///         Self { oneshot_timeout_ms: Setting(5000), interval_ms: Setting(16) }
///     }
/// }
///
/// impl QmkSettingsContainer for MySettings {
///     fn fields(&mut self) -> impl QmkFields {
///         let Self { oneshot_timeout_ms, interval_ms } = self;
///         (oneshot_timeout_ms, interval_ms)
///     }
/// }
/// ```
/// 
/// A qsid not listed will fail to compile:
/// <TODO>?
/// 
/// A qsid listed twice will fail to compile:
/// ```compile_fail
/// # use via_device::{qsid, QmkFields, QmkSettingsBackend, QmkSettingsContainer};
/// #[derive(Clone, Copy, Default)]
/// struct Twice {
///     a: qsid::OneshotTimeout,
///     b: qsid::OneshotTimeout,
/// }
///
/// impl QmkSettingsContainer for Twice {
///     fn fields(&mut self) -> impl QmkFields {
///         let Self { a, b } = self;
///         (a, b)
///     }
/// }
///
/// Twice::default().get(6, &mut [0; 4]); // error: a QmkSettingsContainer lists a qsid twice
/// ```
pub trait QmkSettingsContainer: Default + Copy {
    /// Every setting, in any order
    fn fields(&mut self) -> impl QmkFields;
}

const fn unique(qsids: &[u16]) -> bool {
    let mut i = 0;
    while i < qsids.len() {
        let mut j = i + 1;
        while j < qsids.len() {
            if qsids[i] == qsids[j] {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// `fields`, checked at compile time to list each qsid once
fn checked<F: QmkFields>(fields: F) -> F {
    const {
        assert!(
            unique(F::QSIDS),
            "a QmkSettingsContainer lists a qsid twice"
        )
    };
    fields
}

/// Implementation-agnostic settings trait. Values are passed in wire format.
pub trait QmkSettingsBackend {
    /// The smallest supported qsid above `qsid`. The GUI only shows supported ones.
    fn next_above(&self, qsid: u16) -> Option<u16>;
    /// Writes the value of `qsid` to the start of `value` in wire format (little endian u32).
    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error>;
    /// Sets `qsid` from the start of `value` in wire format (little endian u32); fails if it doesn't fit.
    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error>;
    /// Restores every setting's default.
    fn reset(&mut self);
}

impl<C: QmkSettingsContainer> QmkSettingsBackend for C {
    fn next_above(&self, qsid: u16) -> Option<u16> {
        fn qsids<F: QmkFields>(_: &F) -> &'static [u16] {
            F::QSIDS
        }
        let mut copy = *self;
        let fields = checked(copy.fields());
        qsids(&fields).iter().copied().filter(|&id| id > qsid).min()
    }

    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        let mut copy = *self;
        let v = checked(copy.fields()).get(qsid).ok_or(Error)?;
        value
            .get_mut(..4)
            .ok_or(Error)?
            .copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        let bytes = value.get(..4).ok_or(Error)?;
        let v = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        checked(self.fields()).set(qsid, v).ok_or(Error)?
    }

    fn reset(&mut self) {
        *self = C::default();
    }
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
                let mut last = qsid;
                for slot in packet.chunks_exact_mut(2) {
                    match self.0.next_above(last) {
                        Some(id) if id != 0xFFFF => {
                            slot.copy_from_slice(&id.to_le_bytes());
                            last = id;
                        }
                        _ => break,
                    }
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

    /// Listed out of qsid order, with one value of each type
    #[derive(Clone, Copy, Debug, PartialEq)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    struct Mixed {
        interval: qsid::MousekeyInterval,
        timeout: qsid::OneshotTimeout,
        toggle: qsid::TappingToggle,
        magic: qsid::Magic,
    }

    impl Default for Mixed {
        fn default() -> Self {
            Self {
                interval: Setting(16),
                timeout: Setting(5000),
                toggle: Setting(5),
                magic: Setting(0),
            }
        }
    }

    impl QmkSettingsContainer for Mixed {
        fn fields(&mut self) -> impl QmkFields {
            let Self {
                interval,
                timeout,
                toggle,
                magic,
            } = self;
            (interval, timeout, toggle, magic)
        }
    }

    fn run<B: QmkSettingsBackend>(settings: &mut QmkSettings<B>, bytes: &[u8]) -> Packet {
        let mut packet = [0; 32];
        packet[..bytes.len()].copy_from_slice(bytes);
        assert!(settings.process(&mut packet), "{bytes:02x?}");
        packet
    }

    #[test]
    fn query_lists_qsids_ascending() {
        let mut settings = QmkSettings(Mixed::default());
        let from_0 = run(&mut settings, &[0xFE, 0x09, 0x00, 0x00]);
        assert_eq!(from_0[..8], [6, 0, 10, 0, 20, 0, 21, 0]);
        assert!(from_0[8..].iter().all(|&b| b == 0xFF));
        assert_eq!(
            run(&mut settings, &[0xFE, 0x09, 10, 0])[..6],
            [20, 0, 21, 0, 0xFF, 0xFF]
        );
        assert!(run(&mut settings, &[0xFE, 0x09, 21, 0])
            .iter()
            .all(|&b| b == 0xFF));
    }

    #[test]
    fn query_pages_past_16() {
        struct Many;
        impl QmkSettingsBackend for Many {
            fn next_above(&self, qsid: u16) -> Option<u16> {
                (qsid < 19).then_some(qsid + 1)
            }
            fn get(&self, _: u16, _: &mut [u8]) -> Result<(), Error> {
                Ok(())
            }
            fn set(&mut self, _: u16, _: &[u8]) -> Result<(), Error> {
                Ok(())
            }
            fn reset(&mut self) {}
        }
        let mut settings = QmkSettings(Many);
        let first = run(&mut settings, &[0xFE, 0x09, 0, 0]);
        assert_eq!(first[30..], [16, 0]); // 16 qsids, no terminator
        assert_eq!(
            run(&mut settings, &[0xFE, 0x09, 16, 0])[..8],
            [17, 0, 18, 0, 19, 0, 0xFF, 0xFF]
        );
    }

    #[test]
    fn values_of_each_type() {
        let mut settings = QmkSettings(Mixed::default());
        // u16
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0A, 6, 0])[..4],
            [OK, 0x88, 0x13, 0]
        );
        // u8, written as 1 byte and zero padded, as the GUI writes it
        let set = run(&mut settings, &[0xFE, 0x0B, 20, 0, 7]);
        assert_eq!(set[..6], [OK, 0x0B, 20, 0, 7, 0]);
        assert_eq!(*settings.0.toggle, 7);
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 20, 0])[..3], [OK, 7, 0]);
        // u32
        run(&mut settings, &[0xFE, 0x0B, 21, 0, 0x01, 0x02, 0x03, 0x04]);
        assert_eq!(*settings.0.magic, 0x0403_0201);
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0A, 21, 0])[..6],
            [OK, 1, 2, 3, 4, 0]
        );
    }

    #[test]
    fn unknown_qsids_and_values_that_dont_fit_fail() {
        let mut settings = QmkSettings(Mixed::default());
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 7, 0])[0], FAILED);
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 7, 0, 1])[0], FAILED);
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0B, 20, 0, 0x00, 0x01])[0],
            FAILED
        ); // 256 in a u8
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0B, 6, 0, 0x00, 0x00, 0x01])[0],
            FAILED
        );
        let mut mixed = Mixed::default();
        assert_eq!(mixed.set(21, &[1, 2, 3]), Err(Error));
        assert_eq!(mixed.get(21, &mut [0; 3]), Err(Error));
        assert_eq!(mixed, Mixed::default());
    }

    #[test]
    fn reset_restores_defaults() {
        let mut settings = QmkSettings(Mixed::default());
        run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x34, 0x12]);
        assert_eq!(*settings.0.interval, 0x1234);
        run(&mut settings, &[0xFE, 0x0C]);
        assert_eq!(settings.0, Mixed::default());
    }

    #[test]
    fn qsids_in_tuple_order() {
        let mut mixed = Mixed::default();
        fn qsids<F: QmkFields>(_: &F) -> &'static [u16] {
            F::QSIDS
        }
        assert_eq!(qsids(&mixed.fields()), [10, 6, 20, 21]);
        assert!(unique(&[1, 2, 3]));
        assert!(!unique(&[1, 2, 1]));
        assert_eq!(qsid::MousekeyInterval::QSID, 10);
    }

    #[cfg(feature = "serde")]
    #[test]
    fn serializes_as_plain_values() {
        #[derive(serde::Serialize)]
        struct Plain {
            interval: u16,
            timeout: u16,
            toggle: u8,
            magic: u32,
        }
        let mixed = Mixed {
            magic: Setting(0x0102_0304),
            ..Mixed::default()
        };
        let bytes = postcard::to_allocvec(&mixed).unwrap();
        let plain = Plain {
            interval: 16,
            timeout: 5000,
            toggle: 5,
            magic: 0x0102_0304,
        };
        assert_eq!(bytes, postcard::to_allocvec(&plain).unwrap());
        assert_eq!(postcard::from_bytes::<Mixed>(&bytes).unwrap(), mixed);
    }

    #[test]
    fn claims_the_query_before_vial() {
        let mut device = crate::ViaDevice::new(
            crate::Keymap::<1, 1, 1>::empty(),
            (QmkSettings(Mixed::default()), crate::Vial::new(&[], 0)),
        );
        let mut packet = [0; 32];
        packet[..4].copy_from_slice(&[0xFE, 0x09, 0, 0]);
        device.process(&mut packet);
        assert_eq!(packet[..2], [6, 0]);
    }
}
