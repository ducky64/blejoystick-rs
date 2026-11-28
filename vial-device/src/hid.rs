//! Raw HID interface definitions VIA and Vial look for, transport independent.

use crate::PACKET_SIZE;

pub const USAGE_PAGE: u16 = 0xFF60;
pub const USAGE: u8 = 0x61;

/// QMK's raw HID report descriptor, byte for byte: one 32-byte input and one 32-byte output report,
/// no report IDs. From `RawReport` in [tmk_core/protocol/usb_descriptor.c](https://github.com/qmk/qmk_firmware/blob/5734360a8699c8b7f77de0a8c62c9170861127fa/tmk_core/protocol/usb_descriptor.c#L459-L479).
#[rustfmt::skip]
pub const REPORT_DESCRIPTOR: &[u8] = &[
    0x06, USAGE_PAGE as u8, (USAGE_PAGE >> 8) as u8, // Usage Page (vendor)
    0x09, USAGE,              // Usage
    0xA1, 0x01,               // Collection (Application)
    0x09, 0x62,               //   Usage (data to host)
    0x15, 0x00,               //   Logical Minimum (0)
    0x26, 0xFF, 0x00,         //   Logical Maximum (255)
    0x95, PACKET_SIZE as u8,  //   Report Count
    0x75, 0x08,               //   Report Size (8)
    0x81, 0x02,               //   Input (Data, Var, Abs)
    0x09, 0x63,               //   Usage (data from host)
    0x15, 0x00,               //   Logical Minimum (0)
    0x26, 0xFF, 0x00,         //   Logical Maximum (255)
    0x95, PACKET_SIZE as u8,  //   Report Count
    0x75, 0x08,               //   Report Size (8)
    0x91, 0x82,               //   Output (Data, Var, Abs, Non-volatile)
    0xC0,                     // End Collection
];

/// Start of the USB serial number string that has the Vial GUI treat a device as a Vial keyboard.
/// Anything may follow, eg a unique chip ID.
pub const VIAL_SERIAL_MARKER: &str = "vial:f64c2b3c";
