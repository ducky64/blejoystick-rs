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

/// Settings, as the backend exchanges them: a [`Setting`], a `&mut` to one, or a tuple of them in
/// ascending qsid order (of up to 16, nested for more), as [`crate::Capability`] tuples are.
pub trait QmkField {
    /// The lowest qsid
    const FIRST: u16;
    /// The highest qsid
    const LAST: u16;
    /// The qsids are listed in strictly ascending order
    const ASCENDING: bool;
    /// The smallest qsid above `qsid`
    fn next_above(qsid: u16) -> Option<u16>;
    /// The value of `qsid`, if it is one of these
    fn get(&self, qsid: u16) -> Option<u32>;
    /// Sets `qsid`, if it is one of these; fails if `value` doesn't fit
    fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>>;
}

impl<T: Copy + Into<u32> + TryFrom<u32>, const QSID: u16> QmkField for Setting<T, QSID> {
    const FIRST: u16 = QSID;
    const LAST: u16 = QSID;
    const ASCENDING: bool = true;

    fn next_above(qsid: u16) -> Option<u16> {
        (QSID > qsid).then_some(QSID)
    }

    fn get(&self, qsid: u16) -> Option<u32> {
        (qsid == QSID).then(|| self.0.into())
    }

    fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>> {
        (qsid == QSID).then(|| {
            self.0 = T::try_from(value).map_err(|_| Error)?;
            Ok(())
        })
    }
}

impl<F: QmkField> QmkField for &mut F {
    const FIRST: u16 = F::FIRST;
    const LAST: u16 = F::LAST;
    const ASCENDING: bool = F::ASCENDING;

    fn next_above(qsid: u16) -> Option<u16> {
        F::next_above(qsid)
    }

    fn get(&self, qsid: u16) -> Option<u32> {
        (**self).get(qsid)
    }

    fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>> {
        (**self).set(qsid, value)
    }
}

impl<A: QmkField> QmkField for (A,) {
    const FIRST: u16 = A::FIRST;
    const LAST: u16 = A::LAST;
    const ASCENDING: bool = A::ASCENDING;

    fn next_above(qsid: u16) -> Option<u16> {
        A::next_above(qsid)
    }

    fn get(&self, qsid: u16) -> Option<u32> {
        self.0.get(qsid)
    }

    fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>> {
        self.0.set(qsid, value)
    }
}

/// The first, then the tuple of the rest: ascending if both are and the first ends below the rest.
/// With the qsids ascending, the first one above a qsid is the smallest.
macro_rules! impl_tuple {
    ($first:ident, $($rest:ident),+) => {
        impl<$first: QmkField, $($rest: QmkField),+> QmkField for ($first, $($rest,)+) {
            const FIRST: u16 = $first::FIRST;
            const LAST: u16 = <($($rest,)+)>::LAST;
            const ASCENDING: bool =
                $first::ASCENDING && <($($rest,)+)>::ASCENDING && $first::LAST < <($($rest,)+)>::FIRST;

            fn next_above(qsid: u16) -> Option<u16> {
                $first::next_above(qsid).or_else(|| <($($rest,)+)>::next_above(qsid))
            }

            fn get(&self, qsid: u16) -> Option<u32> {
                #[allow(non_snake_case)]
                let ($first, $($rest,)+) = self;
                $first.get(qsid)$(.or_else(|| $rest.get(qsid)))+
            }

            fn set(&mut self, qsid: u16, value: u32) -> Option<Result<(), Error>> {
                #[allow(non_snake_case)]
                let ($first, $($rest,)+) = self;
                $first.set(qsid, value)$(.or_else(|| $rest.set(qsid, value)))+
            }
        }
    };
}
impl_tuple!(A, B);
impl_tuple!(A, B, C);
impl_tuple!(A, B, C, D);
impl_tuple!(A, B, C, D, E);
impl_tuple!(A, B, C, D, E, F);
impl_tuple!(A, B, C, D, E, F, G);
impl_tuple!(A, B, C, D, E, F, G, H);
impl_tuple!(A, B, C, D, E, F, G, H, I);
impl_tuple!(A, B, C, D, E, F, G, H, I, J);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K, L);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K, L, M);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K, L, M, N);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K, L, M, N, O);
impl_tuple!(A, B, C, D, E, F, G, H, I, J, K, L, M, N, O, P);

/// A device's settings: a struct of [`Setting`]s, named by their [`qsid`] aliases. `Default` gives
/// the values reset restores.
///
/// [`Self::fields`] lists them as a tuple of `&mut`s, in ascending qsid order, which is checked at
/// compile time. A field it leaves out isn't shown; to make that a compile error too, list them
/// from an exhaustive destructure (`let Self { a, b } = self; (a, b)`).
/// ```
/// # use via_device::{qsid, QmkField, QmkSettingsContainer, Setting};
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
///     fn fields(&mut self) -> impl QmkField {
///         (&mut self.oneshot_timeout_ms, &mut self.interval_ms)
///     }
/// }
/// ```
pub trait QmkSettingsContainer: Default + Copy {
    /// Every setting, in ascending qsid order
    fn fields(&mut self) -> impl QmkField;
}

/// A container's fields, which only compile in ascending qsid order: listed out of order, or
/// twice, `Self::new` fails where the backend uses it.
struct Ascending<F>(F);

impl<F: QmkField> Ascending<F> {
    const CHECK: () = assert!(
        F::ASCENDING,
        "a QmkSettingsContainer must list its qsids in ascending order, each once"
    );

    fn new(fields: F) -> Self {
        let () = Self::CHECK;
        Self(fields)
    }

    fn next_above(&self, qsid: u16) -> Option<u16> {
        F::next_above(qsid)
    }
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
        let mut copy = *self;
        let fields = Ascending::new(copy.fields());
        fields.next_above(qsid)
    }

    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        let mut copy = *self;
        let v = Ascending::new(copy.fields()).0.get(qsid).ok_or(Error)?;
        value
            .get_mut(..4)
            .ok_or(Error)?
            .copy_from_slice(&v.to_le_bytes());
        Ok(())
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        let bytes = value.get(..4).ok_or(Error)?;
        let v = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        Ascending::new(self.fields()).0.set(qsid, v).ok_or(Error)?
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

impl<B: QmkSettingsBackend> QmkSettings<B> {
    /// Status byte of a get or set response
    pub const OK: u8 = 0;
    pub const FAILED: u8 = 0xFF;
}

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
                    Ok(()) => Self::OK,
                    Err(Error) => Self::FAILED,
                };
            }
            VialCommand::QmkSettingsSet => {
                // the response is the request, with the status in byte 0
                let mut value = [0; 28];
                value.copy_from_slice(&packet[4..]);
                packet[0] = match self.0.set(qsid, &value) {
                    Ok(()) => Self::OK,
                    Err(Error) => Self::FAILED,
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

    #[derive(Clone, Copy, Debug, PartialEq)]
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    struct TestSettings {
        interval_ms: qsid::MousekeyInterval,
        tapping_toggle: qsid::TappingToggle,
    }

    impl Default for TestSettings {
        fn default() -> Self {
            Self {
                interval_ms: Setting(16),
                tapping_toggle: Setting(5),
            }
        }
    }

    impl QmkSettingsContainer for TestSettings {
        fn fields(&mut self) -> impl QmkField {
            (&mut self.interval_ms, &mut self.tapping_toggle)
        }
    }

    const OK: u8 = QmkSettings::<TestSettings>::OK;
    const FAILED: u8 = QmkSettings::<TestSettings>::FAILED;

    fn run<B: QmkSettingsBackend>(settings: &mut QmkSettings<B>, bytes: &[u8]) -> Packet {
        let mut packet = [0; 32];
        packet[..bytes.len()].copy_from_slice(bytes);
        assert!(settings.process(&mut packet), "{bytes:02x?}");
        packet
    }

    #[test]
    fn query_lists_qsids_ascending() {
        let mut settings = QmkSettings(TestSettings::default());
        let from_0 = run(&mut settings, &[0xFE, 0x09, 0, 0]);
        assert_eq!(from_0[..4], [10, 0, 20, 0]);
        assert!(from_0[4..].iter().all(|&b| b == 0xFF));
        assert_eq!(
            run(&mut settings, &[0xFE, 0x09, 10, 0])[..4],
            [20, 0, 0xFF, 0xFF]
        );
        assert!(run(&mut settings, &[0xFE, 0x09, 20, 0])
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
    fn get_and_set() {
        let mut settings = QmkSettings(TestSettings::default());
        // u16
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0A, 10, 0])[..4],
            [OK, 16, 0, 0]
        );
        run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x34, 0x12]);
        assert_eq!(*settings.0.interval_ms, 0x1234);
        // u8, written as 1 byte and zero padded, as the GUI writes it
        let set = run(&mut settings, &[0xFE, 0x0B, 20, 0, 7]);
        assert_eq!(set[..6], [OK, 0x0B, 20, 0, 7, 0]);
        assert_eq!(*settings.0.tapping_toggle, 7);
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 20, 0])[..3], [OK, 7, 0]);
    }

    #[test]
    fn unknown_qsids_and_values_that_dont_fit_fail() {
        let mut settings = QmkSettings(TestSettings::default());
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 7, 0])[0], FAILED);
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 7, 0, 1])[0], FAILED);
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0B, 20, 0, 0x00, 0x01])[0],
            FAILED
        ); // 256 in a u8
        assert_eq!(
            run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x00, 0x00, 0x01])[0],
            FAILED
        );
        assert_eq!(settings.0, TestSettings::default());
        let mut test = TestSettings::default();
        assert_eq!(test.set(10, &[1, 2, 3]), Err(Error));
        assert_eq!(test.get(10, &mut [0; 3]), Err(Error));
    }

    #[test]
    fn reset_restores_defaults() {
        let mut settings = QmkSettings(TestSettings::default());
        run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x34, 0x12]);
        run(&mut settings, &[0xFE, 0x0C]);
        assert_eq!(settings.0, TestSettings::default());
    }

    #[test]
    fn ascending() {
        type One = qsid::OneshotTimeout;
        type Ten = qsid::MousekeyInterval;
        type Twenty = qsid::TappingToggle;
        assert!(<(One, Ten, Twenty)>::ASCENDING);
        assert!(<((One, Ten), Twenty)>::ASCENDING);
        assert!(!<(One, Twenty, Ten)>::ASCENDING);
        assert!(!<(Ten, Ten)>::ASCENDING);
        assert!(!<((One, Twenty), Ten)>::ASCENDING);
        assert_eq!(<(One, Ten, Twenty)>::next_above(6), Some(10));
        assert_eq!(<(One, Ten, Twenty)>::next_above(20), None);
    }

    #[cfg(feature = "serde")]
    #[test]
    fn serializes_as_plain_values() {
        #[derive(serde::Serialize)]
        struct Plain {
            interval_ms: u16,
            tapping_toggle: u8,
        }
        let test = TestSettings {
            interval_ms: Setting(0x1234),
            ..TestSettings::default()
        };
        let bytes = postcard::to_allocvec(&test).unwrap();
        let plain = Plain {
            interval_ms: 0x1234,
            tapping_toggle: 5,
        };
        assert_eq!(bytes, postcard::to_allocvec(&plain).unwrap());
        assert_eq!(postcard::from_bytes::<TestSettings>(&bytes).unwrap(), test);
    }

    #[test]
    fn claims_the_query_before_vial() {
        let mut device = crate::ViaDevice::new(
            crate::Keymap::<1, 1, 1>::empty(),
            (
                QmkSettings(TestSettings::default()),
                crate::Vial::new(&[], 0),
            ),
        );
        let mut packet = [0; 32];
        packet[..4].copy_from_slice(&[0xFE, 0x09, 0, 0]);
        device.process(&mut packet);
        assert_eq!(packet[..2], [10, 0]);
    }
}

/// Containers that must not compile, as doctests, kept out of the documentation.
///
/// Out of order:
/// ```compile_fail
/// # use via_device::{qsid, QmkField, QmkSettingsBackend, QmkSettingsContainer};
/// #[derive(Clone, Copy, Default)]
/// struct TestSettings {
///     interval_ms: qsid::MousekeyInterval,
///     tapping_toggle: qsid::TappingToggle,
/// }
///
/// impl QmkSettingsContainer for TestSettings {
///     fn fields(&mut self) -> impl QmkField {
///         (&mut self.tapping_toggle, &mut self.interval_ms)
///     }
/// }
///
/// TestSettings::default().get(10, &mut [0; 4]);
/// ```
/// Listed twice:
/// ```compile_fail
/// # use via_device::{qsid, QmkField, QmkSettingsBackend, QmkSettingsContainer};
/// #[derive(Clone, Copy, Default)]
/// struct TestSettings {
///     interval_ms: qsid::MousekeyInterval,
///     wheel_interval_ms: qsid::MousekeyInterval,
/// }
///
/// impl QmkSettingsContainer for TestSettings {
///     fn fields(&mut self) -> impl QmkField {
///         (&mut self.interval_ms, &mut self.wheel_interval_ms)
///     }
/// }
///
/// TestSettings::default().get(10, &mut [0; 4]);
/// ```
/// The same, in order, compiles:
/// ```
/// # use via_device::{qsid, QmkField, QmkSettingsBackend, QmkSettingsContainer};
/// #[derive(Clone, Copy, Default)]
/// struct TestSettings {
///     interval_ms: qsid::MousekeyInterval,
///     tapping_toggle: qsid::TappingToggle,
/// }
///
/// impl QmkSettingsContainer for TestSettings {
///     fn fields(&mut self) -> impl QmkField {
///         (&mut self.interval_ms, &mut self.tapping_toggle)
///     }
/// }
///
/// TestSettings::default().get(10, &mut [0; 4]).unwrap();
/// ```
#[cfg(doctest)]
pub struct CompileFailTests;
