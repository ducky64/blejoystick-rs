//! Command IDs and versions, from QMK `quantum/via.h` and vial-qmk `quantum/vial.h`.

/// The only version the Vial GUI accepts
pub const VIA_PROTOCOL_VERSION: u16 = 9;
pub const VIAL_PROTOCOL_VERSION: u32 = 6;

pub const VIA_GET_PROTOCOL_VERSION: u8 = 0x01;
pub const VIA_DYNAMIC_KEYMAP_GET_KEYCODE: u8 = 0x04;
pub const VIA_DYNAMIC_KEYMAP_SET_KEYCODE: u8 = 0x05;
pub const VIA_DYNAMIC_KEYMAP_MACRO_GET_COUNT: u8 = 0x0C;
pub const VIA_DYNAMIC_KEYMAP_MACRO_GET_BUFFER_SIZE: u8 = 0x0D;
pub const VIA_DYNAMIC_KEYMAP_GET_LAYER_COUNT: u8 = 0x11;
pub const VIA_DYNAMIC_KEYMAP_GET_BUFFER: u8 = 0x12;
pub const VIA_VIAL_PREFIX: u8 = 0xFE;
pub const VIA_UNHANDLED: u8 = 0xFF;

/// Subcommands, in byte 1 after [`VIA_VIAL_PREFIX`]
pub const VIAL_GET_KEYBOARD_ID: u8 = 0x00;
pub const VIAL_GET_SIZE: u8 = 0x01;
pub const VIAL_GET_DEFINITION: u8 = 0x02;
pub const VIAL_GET_ENCODER: u8 = 0x03;
pub const VIAL_SET_ENCODER: u8 = 0x04;
pub const VIAL_GET_UNLOCK_STATUS: u8 = 0x05;
pub const VIAL_QMK_SETTINGS_QUERY: u8 = 0x09;
pub const VIAL_DYNAMIC_ENTRY_OP: u8 = 0x0D;
/// Dynamic entry op, in byte 2
pub const VIAL_DYNAMIC_GET_NUMBER_OF_ENTRIES: u8 = 0x00;

/// Largest buffer read payload: a packet minus the command, offset and size bytes
pub const BUFFER_CHUNK: usize = 28;
