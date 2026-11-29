use crate::command::{version, vial_command, VialCommand};
use crate::{Capability, Packet};

/// The Vial definition download, so Vial loads the layout from the device. Without it, the device
/// is VIA-only and its definition must be sideloaded.
pub struct Definition<'a> {
    /// LZMA-compressed vial.json, see `build::compress_definition_file`
    pub data: &'a [u8],
    /// Identifies the keyboard type to Vial, which caches definitions by it. Arbitrary but fixed.
    pub keyboard_id: [u8; 8],
}

impl Capability for Definition<'_> {
    fn process(&mut self, packet: &mut Packet) -> bool {
        match vial_command(packet) {
            Some(VialCommand::GetKeyboardId) => {
                // zeroed: vial-qmk reports feature flags (VialRGB) from byte 12 on
                packet.fill(0);
                packet[0..4].copy_from_slice(&version::VIAL.to_le_bytes());
                packet[4..12].copy_from_slice(&self.keyboard_id);
                true
            }
            Some(VialCommand::GetSize) => {
                packet[0..4].copy_from_slice(&(self.data.len() as u32).to_le_bytes());
                true
            }
            Some(VialCommand::GetDefinition) => {
                let page = u32::from_le_bytes([packet[2], packet[3], packet[4], packet[5]]) as usize;
                packet.fill(0);
                if let Some(chunk) = page.checked_mul(packet.len()).and_then(|start| self.data.get(start..)) {
                    let n = chunk.len().min(packet.len());
                    packet[..n].copy_from_slice(&chunk[..n]);
                }
                true
            }
            _ => false,
        }
    }
}
