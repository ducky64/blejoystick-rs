use crate::command::{version, Command, VialCommand};
use crate::{Capability, Packet};

/// Vial: identifies the device to the Vial GUI, which then loads the layout from it (the
/// definition download). Without it, the device is VIA-only and its definition must be sideloaded.
///
/// Vial features this crate doesn't implement are reported absent, and the device always
/// unlocked.
pub struct Vial<'a> {
    data: &'a [u8],
    keyboard_id: [u8; 8],
}

impl<'a> Vial<'a> {
    /// Start of the USB serial number string that has the Vial GUI treat a device as a Vial
    /// keyboard. Anything may follow, eg a unique chip ID.
    pub const SERIAL_MARKER: &'static str = "vial:f64c2b3c";

    /// `data`: LZMA-compressed vial.json, see `build::compress_definition_file`.
    ///
    /// `keyboard_id` identifies the keyboard type to Vial, which caches definitions by it:
    /// arbitrary but fixed. It is the number vial-gui reads; vial-qmk's `VIAL_KEYBOARD_UID` bytes
    /// are its little-endian encoding.
    pub const fn new(data: &'a [u8], keyboard_id: u64) -> Self {
        Self {
            data,
            keyboard_id: keyboard_id.to_le_bytes(),
        }
    }
}

impl Capability for Vial<'_> {
    fn process(&mut self, packet: &mut Packet) -> bool {
        match Command::try_from(&*packet) {
            Ok(Command::Vial(VialCommand::GetKeyboardId)) => {
                // zeroed: vial-qmk reports feature flags (VialRGB) from byte 12 on
                packet.fill(0);
                packet[0..4].copy_from_slice(&version::VIAL.to_le_bytes());
                packet[4..12].copy_from_slice(&self.keyboard_id);
                true
            }
            Ok(Command::Vial(VialCommand::GetSize)) => {
                packet[0..4].copy_from_slice(&(self.data.len() as u32).to_le_bytes());
                true
            }
            Ok(Command::Vial(VialCommand::GetDefinition)) => {
                let page = u32::from_le_bytes([packet[2], packet[3], packet[4], packet[5]]) as usize;
                packet.fill(0);
                if let Some(chunk) = page.checked_mul(packet.len()).and_then(|start| self.data.get(start..)) {
                    let n = chunk.len().min(packet.len());
                    packet[..n].copy_from_slice(&chunk[..n]);
                }
                true
            }
            // insecure: always unlocked, no unlock keys
            Ok(Command::Vial(VialCommand::GetUnlockStatus)) => {
                packet.fill(0xFF);
                packet[0] = 1;
                packet[1] = 0;
                true
            }
            // no QMK settings: an empty qsid list
            Ok(Command::Vial(VialCommand::QmkSettingsQuery)) => {
                packet.fill(0xFF);
                true
            }
            // no tap dance, combos, key overrides, alt repeat keys, or feature flags
            Ok(Command::Vial(VialCommand::DynamicEntryCount)) => {
                packet.fill(0);
                true
            }
            _ => false,
        }
    }
}
