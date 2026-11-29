//! Command IDs, from QMK `quantum/via.h` and vial-qmk `quantum/vial.h`. Only those this crate
//! handles are listed; any other ID is unhandled.

use crate::{Error, Packet};

pub mod version {
    /// The only VIA protocol version the Vial GUI accepts
    pub const VIA: u16 = 9;
    pub const VIAL: u32 = 6;
}

/// Byte 0 of a request
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ViaCommand {
    GetProtocolVersion = 0x01,
    DynamicKeymapGetKeycode = 0x04,
    DynamicKeymapSetKeycode = 0x05,
    DynamicKeymapMacroGetCount = 0x0C,
    DynamicKeymapMacroGetBufferSize = 0x0D,
    DynamicKeymapGetLayerCount = 0x11,
    DynamicKeymapGetBuffer = 0x12,
    Vial = 0xFE,
    /// Not a request: the response to any request that isn't handled
    Unhandled = 0xFF,
}

impl TryFrom<u8> for ViaCommand {
    type Error = Error;

    fn try_from(id: u8) -> Result<Self, Error> {
        Ok(match id {
            0x01 => Self::GetProtocolVersion,
            0x04 => Self::DynamicKeymapGetKeycode,
            0x05 => Self::DynamicKeymapSetKeycode,
            0x0C => Self::DynamicKeymapMacroGetCount,
            0x0D => Self::DynamicKeymapMacroGetBufferSize,
            0x11 => Self::DynamicKeymapGetLayerCount,
            0x12 => Self::DynamicKeymapGetBuffer,
            0xFE => Self::Vial,
            0xFF => Self::Unhandled,
            _ => return Err(Error),
        })
    }
}

/// Byte 1 of a [`ViaCommand::Vial`] request
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum VialCommand {
    GetKeyboardId = 0x00,
    GetSize = 0x01,
    GetDefinition = 0x02,
    GetEncoder = 0x03,
    SetEncoder = 0x04,
    GetUnlockStatus = 0x05,
    QmkSettingsQuery = 0x09,
    DynamicEntryOp = 0x0D,
}

impl TryFrom<u8> for VialCommand {
    type Error = Error;

    fn try_from(id: u8) -> Result<Self, Error> {
        Ok(match id {
            0x00 => Self::GetKeyboardId,
            0x01 => Self::GetSize,
            0x02 => Self::GetDefinition,
            0x03 => Self::GetEncoder,
            0x04 => Self::SetEncoder,
            0x05 => Self::GetUnlockStatus,
            0x09 => Self::QmkSettingsQuery,
            0x0D => Self::DynamicEntryOp,
            _ => return Err(Error),
        })
    }
}

/// Byte 2 of a [`VialCommand::DynamicEntryOp`] request
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DynamicEntryOp {
    GetNumberOfEntries = 0x00,
}

impl TryFrom<u8> for DynamicEntryOp {
    type Error = Error;

    fn try_from(id: u8) -> Result<Self, Error> {
        match id {
            0x00 => Ok(Self::GetNumberOfEntries),
            _ => Err(Error),
        }
    }
}

/// The Vial subcommand of a request, if it is one
pub fn vial_command(packet: &Packet) -> Option<VialCommand> {
    (packet[0] == ViaCommand::Vial as u8).then(|| VialCommand::try_from(packet[1]).ok())?
}

/// Marks a request as unhandled: VIA's only error response
pub fn unhandled(packet: &mut Packet) {
    packet[0] = ViaCommand::Unhandled as u8;
}
