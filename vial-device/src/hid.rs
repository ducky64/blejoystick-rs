//! Raw HID definitions VIA and Vial look for, transport independent.

#[cfg(feature = "usbd-hid")]
use usbd_hid::descriptor::generator_prelude::*;

/// Start of the USB serial number string that has the Vial GUI treat a device as a Vial keyboard.
/// Anything may follow, eg a unique chip ID.
pub const VIAL_SERIAL_MARKER: &str = "vial:f64c2b3c";

/// QMK's raw HID report, `RawReport` in
/// [tmk_core/protocol/usb_descriptor.c](https://github.com/qmk/qmk_firmware/blob/5734360a8699c8b7f77de0a8c62c9170861127fa/tmk_core/protocol/usb_descriptor.c#L459-L479):
/// one 32-byte report each way, no report IDs. `ViaReport::desc()` is the report descriptor.
/// It is equivalent to QMK's, though not byte-identical: usbd-hid leaves out repeated global items.
///
/// Only the descriptor is used: transports move the raw [`crate::Packet`] bytes, which are the
/// whole report. (Going through `AsInputReport` costs ~0.5 KiB of flash.)
#[cfg(feature = "usbd-hid")]
#[gen_hid_descriptor(
    (collection = APPLICATION, usage_page = 0xFF60, usage = 0x61) = {
        (usage = 0x62, logical_min = 0x00) = {
            #[item_settings(data,variable,absolute)] data_to_host=input;
        };
        (usage = 0x63, logical_min = 0x00) = {
            #[item_settings(data,variable,absolute)] data_from_host=output;
        };
    }
)]
#[allow(dead_code)]
pub struct ViaReport {
    // the macro needs literal array types; 32 is crate::PACKET_SIZE
    data_to_host: [u8; 32],
    data_from_host: [u8; 32],
}
