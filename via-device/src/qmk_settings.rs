//! Vial's QMK settings (`FE 09` .. `FE 0C`): numbered settings ("qsids") the GUI shows in its
//! QMK Settings tab, for the qsids the device lists.
//!
//! The GUI knows each qsid's title, tab and width from its own
//! [qmk_settings.json](https://github.com/vial-kb/vial-gui/blob/main/src/main/resources/base/qmk_settings.json);
//! values are little endian of that width. Firmware side:
//! [vial-qmk `qmk_settings.c`](https://github.com/vial-kb/vial-qmk/blob/vial/quantum/qmk_settings.c).
//!
//! A device defines its settings as a [`QmkSettingsContainer`]: a plain struct of plain values,
//! which lists each one as a [`Field`] of its qsid in [`qsid`]. The backend exchanges every value
//! as a little endian u32: the GUI writes only its width's low bytes and zero pads the rest, and
//! reads only those. Every container is a [`QmkSettingsBackend`]. As in vial-qmk, values are not
//! validated, besides fitting their type: the device copes with any value where it uses it.
//! Persisting the container is up to the device.

use crate::command::{Command, VialCommand};
use crate::{Capability, Error, Packet};

/// A qsid, with the type of its value
pub trait Qsid {
    const ID: u16;
    /// Wide enough for the GUI's width for the qsid
    type Value: Copy + Into<u32> + TryFrom<u32>;
}

/// Every qsid vial-qmk implements, with the type of its value. Bitfield settings (1, 3, 21)
/// hold the flags the GUI shows as separate checkboxes; the on / off settings (22 - 24, 26) are
/// 0 or 1.
pub mod qsid {
    use super::Qsid;

    /// Grave Escape flags: always Escape with bit 0 Alt, 1 Control, 2 GUI, 3 Shift
    pub struct GraveEscOverride;
    impl Qsid for GraveEscOverride {
        const ID: u16 = 1;
        type Value = u8;
    }
    /// ms
    pub struct ComboTerm;
    impl Qsid for ComboTerm {
        const ID: u16 = 2;
        type Value = u16;
    }
    /// Auto Shift flags: bit 0 enable, 1 modifiers, 2 no special keys, 3 no numeric, 4 no alpha,
    /// 5 keyrepeat, 6 no keyrepeat past the timeout
    pub struct AutoShift;
    impl Qsid for AutoShift {
        const ID: u16 = 3;
        type Value = u8;
    }
    /// ms
    pub struct AutoShiftTimeout;
    impl Qsid for AutoShiftTimeout {
        const ID: u16 = 4;
        type Value = u16;
    }
    /// taps
    pub struct OneshotTapToggle;
    impl Qsid for OneshotTapToggle {
        const ID: u16 = 5;
        type Value = u8;
    }
    /// ms, 0 for never
    pub struct OneshotTimeout;
    impl Qsid for OneshotTimeout {
        const ID: u16 = 6;
        type Value = u16;
    }
    /// ms
    pub struct TappingTerm;
    impl Qsid for TappingTerm {
        const ID: u16 = 7;
        type Value = u16;
    }
    /// ms
    pub struct MousekeyDelay;
    impl Qsid for MousekeyDelay {
        const ID: u16 = 9;
        type Value = u16;
    }
    /// ms
    pub struct MousekeyInterval;
    impl Qsid for MousekeyInterval {
        const ID: u16 = 10;
        type Value = u16;
    }
    /// steps
    pub struct MousekeyMoveDelta;
    impl Qsid for MousekeyMoveDelta {
        const ID: u16 = 11;
        type Value = u16;
    }
    /// steps
    pub struct MousekeyMaxSpeed;
    impl Qsid for MousekeyMaxSpeed {
        const ID: u16 = 12;
        type Value = u16;
    }
    /// intervals
    pub struct MousekeyTimeToMax;
    impl Qsid for MousekeyTimeToMax {
        const ID: u16 = 13;
        type Value = u16;
    }
    /// ms
    pub struct MousekeyWheelDelay;
    impl Qsid for MousekeyWheelDelay {
        const ID: u16 = 14;
        type Value = u16;
    }
    /// ms
    pub struct MousekeyWheelInterval;
    impl Qsid for MousekeyWheelInterval {
        const ID: u16 = 15;
        type Value = u16;
    }
    /// steps per movement
    pub struct MousekeyWheelMaxSpeed;
    impl Qsid for MousekeyWheelMaxSpeed {
        const ID: u16 = 16;
        type Value = u16;
    }
    /// intervals
    pub struct MousekeyWheelTimeToMax;
    impl Qsid for MousekeyWheelTimeToMax {
        const ID: u16 = 17;
        type Value = u16;
    }
    /// ms
    pub struct TapCodeDelay;
    impl Qsid for TapCodeDelay {
        const ID: u16 = 18;
        type Value = u16;
    }
    /// ms
    pub struct TapHoldCapsDelay;
    impl Qsid for TapHoldCapsDelay {
        const ID: u16 = 19;
        type Value = u16;
    }
    /// taps
    pub struct TappingToggle;
    impl Qsid for TappingToggle {
        const ID: u16 = 20;
        type Value = u8;
    }
    /// Magic keymap flags, bits 0-9: swap Control / Caps Lock, Caps Lock as Control, swap
    /// LAlt / LGui, swap RAlt / RGui, no GUI, swap Grave / Escape, swap Backslash / Backspace,
    /// NKRO, swap LCtrl / LGui, swap RCtrl / RGui
    pub struct Magic;
    impl Qsid for Magic {
        const ID: u16 = 21;
        type Value = u32;
    }
    pub struct PermissiveHold;
    impl Qsid for PermissiveHold {
        const ID: u16 = 22;
        type Value = u8;
    }
    pub struct HoldOnOtherKeyPress;
    impl Qsid for HoldOnOtherKeyPress {
        const ID: u16 = 23;
        type Value = u8;
    }
    pub struct RetroTapping;
    impl Qsid for RetroTapping {
        const ID: u16 = 24;
        type Value = u8;
    }
    /// ms
    pub struct QuickTapTerm;
    impl Qsid for QuickTapTerm {
        const ID: u16 = 25;
        type Value = u16;
    }
    pub struct ChordalHold;
    impl Qsid for ChordalHold {
        const ID: u16 = 26;
        type Value = u8;
    }
    /// ms
    pub struct FlowTapTerm;
    impl Qsid for FlowTapTerm {
        const ID: u16 = 27;
        type Value = u16;
    }
}

/// A value, as the backend exchanges it
trait Value {
    fn get(&self) -> u32;
    /// Fails if `value` doesn't fit
    fn set(&mut self, value: u32) -> Result<(), Error>;
}

impl<T: Copy + Into<u32> + TryFrom<u32>> Value for T {
    fn get(&self) -> u32 {
        (*self).into()
    }

    fn set(&mut self, value: u32) -> Result<(), Error> {
        *self = T::try_from(value).map_err(|_| Error)?;
        Ok(())
    }
}

/// A container's field, as the value of its qsid
pub struct Field<'a> {
    qsid: u16,
    value: &'a mut dyn Value,
}

impl<'a> Field<'a> {
    /// `value` is the value of `Q`, of its type
    pub fn new<Q: Qsid>(value: &'a mut Q::Value) -> Self {
        Self { qsid: Q::ID, value }
    }

    pub fn qsid(&self) -> u16 {
        self.qsid
    }
}

/// A device's settings: a struct of values, each listed as the value of its qsid by
/// [`Self::fields`]. `Default` gives the values reset restores.
///
/// List the fields with an exhaustive destructure, so a field added to the struct but not listed
/// fails to compile:
/// ```
/// # use via_device::{qsid, Field, QmkSettingsContainer};
/// #[derive(Clone, Copy, Default)]
/// struct MySettings {
///     oneshot_timeout_ms: u16,
///     interval_ms: u16,
/// }
///
/// impl QmkSettingsContainer for MySettings {
///     fn fields(&mut self) -> impl IntoIterator<Item = Field<'_>> {
///         let Self { oneshot_timeout_ms, interval_ms } = self;
///         [Field::new::<qsid::OneshotTimeout>(oneshot_timeout_ms), Field::new::<qsid::MousekeyInterval>(interval_ms)]
///     }
/// }
/// ```
pub trait QmkSettingsContainer: Default + Copy {
    /// Every setting, in any order, each qsid once (see [`assert_unique`])
    fn fields(&mut self) -> impl IntoIterator<Item = Field<'_>>;
}

/// Panics if `C` lists a qsid twice. For a test of each container.
pub fn assert_unique<C: QmkSettingsContainer>() {
    let mut container = C::default();
    for (i, field) in container.fields().into_iter().enumerate() {
        let id = field.qsid();
        let mut other = C::default();
        let count = other.fields().into_iter().filter(|f| f.qsid() == id).count();
        assert!(count == 1, "qsid {} is listed {} times (field {})", id, count, i);
    }
}

/// Settings storage, for the protocol. Every [`QmkSettingsContainer`] is one; [`crate::OnChange`]
/// and `Shared` wrap one.
pub trait QmkSettingsBackend {
    /// The smallest supported qsid above `qsid`. The GUI only shows supported ones.
    fn next_above(&self, qsid: u16) -> Option<u16>;
    /// Writes the value of `qsid` to the start of `value`, as a little endian u32.
    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error>;
    /// Sets `qsid` from the start of `value`, a little endian u32; fails if it doesn't fit.
    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error>;
    /// Restores every setting's default.
    fn reset(&mut self);
}

impl<C: QmkSettingsContainer> QmkSettingsBackend for C {
    fn next_above(&self, qsid: u16) -> Option<u16> {
        let mut copy = *self;
        copy.fields().into_iter().map(|f| f.qsid).filter(|&id| id > qsid).min()
    }

    fn get(&self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        let mut copy = *self;
        let field = copy.fields().into_iter().find(|f| f.qsid == qsid).ok_or(Error)?;
        value.get_mut(..4).ok_or(Error)?.copy_from_slice(&field.value.get().to_le_bytes());
        Ok(())
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        let bytes = value.get(..4).ok_or(Error)?;
        let field = self.fields().into_iter().find(|f| f.qsid == qsid).ok_or(Error)?;
        field.value.set(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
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
    struct Mixed {
        interval: u16,
        timeout: u16,
        toggle: u8,
        magic: u32,
    }

    impl Default for Mixed {
        fn default() -> Self {
            Self { interval: 16, timeout: 5000, toggle: 5, magic: 0 }
        }
    }

    impl QmkSettingsContainer for Mixed {
        fn fields(&mut self) -> impl IntoIterator<Item = Field<'_>> {
            let Self { interval, timeout, toggle, magic } = self;
            [
                Field::new::<qsid::MousekeyInterval>(interval),
                Field::new::<qsid::OneshotTimeout>(timeout),
                Field::new::<qsid::TappingToggle>(toggle),
                Field::new::<qsid::Magic>(magic),
            ]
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
        assert_eq!(run(&mut settings, &[0xFE, 0x09, 10, 0])[..6], [20, 0, 21, 0, 0xFF, 0xFF]);
        assert!(run(&mut settings, &[0xFE, 0x09, 21, 0]).iter().all(|&b| b == 0xFF));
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
        assert_eq!(run(&mut settings, &[0xFE, 0x09, 16, 0])[..8], [17, 0, 18, 0, 19, 0, 0xFF, 0xFF]);
    }

    #[test]
    fn values_of_each_type() {
        let mut settings = QmkSettings(Mixed::default());
        // u16
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 6, 0])[..4], [OK, 0x88, 0x13, 0]);
        // u8, written as 1 byte and zero padded, as the GUI writes it
        let set = run(&mut settings, &[0xFE, 0x0B, 20, 0, 7]);
        assert_eq!(set[..6], [OK, 0x0B, 20, 0, 7, 0]);
        assert_eq!(settings.0.toggle, 7);
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 20, 0])[..3], [OK, 7, 0]);
        // u32
        run(&mut settings, &[0xFE, 0x0B, 21, 0, 0x01, 0x02, 0x03, 0x04]);
        assert_eq!(settings.0.magic, 0x0403_0201);
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 21, 0])[..6], [OK, 1, 2, 3, 4, 0]);
    }

    #[test]
    fn unknown_qsids_and_values_that_dont_fit_fail() {
        let mut settings = QmkSettings(Mixed::default());
        assert_eq!(run(&mut settings, &[0xFE, 0x0A, 7, 0])[0], FAILED);
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 7, 0, 1])[0], FAILED);
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 20, 0, 0x00, 0x01])[0], FAILED); // 256 in a u8
        assert_eq!(run(&mut settings, &[0xFE, 0x0B, 6, 0, 0x00, 0x00, 0x01])[0], FAILED);
        let mut mixed = Mixed::default();
        assert_eq!(mixed.set(21, &[1, 2, 3]), Err(Error));
        assert_eq!(mixed.get(21, &mut [0; 3]), Err(Error));
        assert_eq!(mixed, Mixed::default());
    }

    #[test]
    fn reset_restores_defaults() {
        let mut settings = QmkSettings(Mixed::default());
        run(&mut settings, &[0xFE, 0x0B, 10, 0, 0x34, 0x12]);
        assert_eq!(settings.0.interval, 0x1234);
        run(&mut settings, &[0xFE, 0x0C]);
        assert_eq!(settings.0, Mixed::default());
    }

    #[test]
    fn unique() {
        assert_unique::<Mixed>();
    }

    #[test]
    #[should_panic(expected = "qsid 6 is listed 2 times")]
    fn duplicates_are_caught() {
        #[derive(Clone, Copy, Default)]
        struct Twice {
            a: u16,
            b: u16,
        }
        impl QmkSettingsContainer for Twice {
            fn fields(&mut self) -> impl IntoIterator<Item = Field<'_>> {
                let Self { a, b } = self;
                [Field::new::<qsid::OneshotTimeout>(a), Field::new::<qsid::OneshotTimeout>(b)]
            }
        }
        assert_unique::<Twice>();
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
