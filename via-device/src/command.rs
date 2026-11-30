//! Request decoding. The IDs, from QMK `quantum/via.h` and vial-qmk `quantum/vial.h`, appear only
//! in [`Command`]'s `TryFrom`; only those this crate handles are listed.

use crate::{Error, Packet};

pub mod version {
    /// The only VIA protocol version the Vial GUI accepts
    pub const VIA: u16 = 9;
    pub const VIAL: u32 = 6;
}

/// Response byte 0 for any request that isn't handled (`id_unhandled`)
pub const UNHANDLED: u8 = 0xFF;

/// A decoded request
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Command {
    Via(ViaCommand),
    /// Behind VIA's `0xFE` prefix
    Vial(VialCommand),
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ViaCommand {
    GetProtocolVersion,
    DynamicKeymapGetKeycode,
    DynamicKeymapSetKeycode,
    DynamicKeymapMacroGetCount,
    DynamicKeymapMacroGetBufferSize,
    DynamicKeymapGetLayerCount,
    DynamicKeymapGetBuffer,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VialCommand {
    GetKeyboardId,
    GetSize,
    GetDefinition,
    GetEncoder,
    SetEncoder,
    GetUnlockStatus,
    QmkSettingsQuery,
    QmkSettingsGet,
    QmkSettingsSet,
    QmkSettingsReset,
    /// `DynamicEntryOp` with `DynamicVialGetNumberOfEntries`
    DynamicEntryCount,
}

impl TryFrom<&Packet> for Command {
    type Error = Error;

    fn try_from(packet: &Packet) -> Result<Self, Error> {
        use {Command::*, VialCommand as Vl, ViaCommand as Va};
        Ok(match (packet[0], packet[1], packet[2]) {
            (0x01, ..) => Via(Va::GetProtocolVersion),
            (0x04, ..) => Via(Va::DynamicKeymapGetKeycode),
            (0x05, ..) => Via(Va::DynamicKeymapSetKeycode),
            (0x0C, ..) => Via(Va::DynamicKeymapMacroGetCount),
            (0x0D, ..) => Via(Va::DynamicKeymapMacroGetBufferSize),
            (0x11, ..) => Via(Va::DynamicKeymapGetLayerCount),
            (0x12, ..) => Via(Va::DynamicKeymapGetBuffer),
            (0xFE, 0x00, _) => Vial(Vl::GetKeyboardId),
            (0xFE, 0x01, _) => Vial(Vl::GetSize),
            (0xFE, 0x02, _) => Vial(Vl::GetDefinition),
            (0xFE, 0x03, _) => Vial(Vl::GetEncoder),
            (0xFE, 0x04, _) => Vial(Vl::SetEncoder),
            (0xFE, 0x05, _) => Vial(Vl::GetUnlockStatus),
            (0xFE, 0x09, _) => Vial(Vl::QmkSettingsQuery),
            (0xFE, 0x0A, _) => Vial(Vl::QmkSettingsGet),
            (0xFE, 0x0B, _) => Vial(Vl::QmkSettingsSet),
            (0xFE, 0x0C, _) => Vial(Vl::QmkSettingsReset),
            (0xFE, 0x0D, 0x00) => Vial(Vl::DynamicEntryCount),
            _ => return Err(Error),
        })
    }
}

/// Marks a request as unhandled: VIA's only error response
pub fn unhandled(packet: &mut Packet) {
    packet[0] = UNHANDLED;
}
