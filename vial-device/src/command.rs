//! Command IDs, from QMK `quantum/via.h` and vial-qmk `quantum/vial.h`. Only those this crate
//! handles are listed; any other ID is unhandled.

pub mod version {
    /// The only VIA protocol version the Vial GUI accepts
    pub const VIA: u16 = 9;
    pub const VIAL: u32 = 6;
}

macro_rules! command_enum {
    ($(#[$meta:meta])* $name:ident { $($(#[$vmeta:meta])* $variant:ident = $value:literal,)* }) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, Debug)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        #[repr(u8)]
        pub enum $name {
            $($(#[$vmeta])* $variant = $value,)*
        }

        impl TryFrom<u8> for $name {
            type Error = crate::Error;
            fn try_from(id: u8) -> Result<Self, crate::Error> {
                match id {
                    $($value => Ok(Self::$variant),)*
                    _ => Err(crate::Error),
                }
            }
        }
    };
}

command_enum!(
    /// Byte 0 of a request
    ViaCommand {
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
);

command_enum!(
    /// Byte 1 of a [`ViaCommand::Vial`] request
    VialCommand {
        GetKeyboardId = 0x00,
        GetSize = 0x01,
        GetDefinition = 0x02,
        GetEncoder = 0x03,
        SetEncoder = 0x04,
        GetUnlockStatus = 0x05,
        QmkSettingsQuery = 0x09,
        DynamicEntryOp = 0x0D,
    }
);

command_enum!(
    /// Byte 2 of a [`VialCommand::DynamicEntryOp`] request
    DynamicEntryOp {
        GetNumberOfEntries = 0x00,
    }
);

/// The Vial subcommand of a request, if it is one
pub fn vial_command(packet: &crate::Packet) -> Option<VialCommand> {
    (packet[0] == ViaCommand::Vial as u8).then(|| VialCommand::try_from(packet[1]).ok())?
}
