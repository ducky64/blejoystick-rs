use crate::capability::Capability;
use crate::command::{unhandled, version, Command, ViaCommand};
use crate::{Error, KeyPos, Keycode, KeymapBackend, MatrixPos, Packet, PacketHandler};

/// Largest buffer read payload: a packet minus the command, offset and size bytes
const BUFFER_CHUNK: usize = 28;

/// The protocol engine: the base VIA protocol (dynamic keymap) against `K`, and optional features,
/// including Vial, from the capabilities `C`.
pub struct ViaDevice<K: KeymapBackend, C: Capability = ()> {
    keymap: K,
    capabilities: C,
}

impl<K: KeymapBackend, C: Capability> ViaDevice<K, C> {
    /// `capabilities`: one, a tuple of up to 8, or `()` for none
    pub const fn new(keymap: K, capabilities: C) -> Self {
        Self { keymap, capabilities }
    }

    fn key_pos(layer: u8, row: u8, col: u8) -> Result<KeyPos, Error> {
        (layer < K::LAYERS && row < K::ROWS && col < K::COLS)
            .then_some(KeyPos {
                layer,
                key: MatrixPos { row, col },
            })
            .ok_or(Error)
    }

    /// Key at a flat index, in the dynamic keymap's layer, row, col order
    fn key_at(index: usize) -> Result<KeyPos, Error> {
        let (rows, cols) = (K::ROWS as usize, K::COLS as usize);
        let layer = u8::try_from(index / (rows * cols)).map_err(|_| Error)?;
        Self::key_pos(layer, ((index / cols) % rows) as u8, (index % cols) as u8)
    }

    fn process_via(&mut self, packet: &mut Packet) -> Result<(), Error> {
        match Command::try_from(&*packet)? {
            Command::Via(ViaCommand::GetProtocolVersion) => packet[1..3].copy_from_slice(&version::VIA.to_be_bytes()),
            Command::Via(ViaCommand::DynamicKeymapGetLayerCount) => packet[1] = K::LAYERS,
            Command::Via(ViaCommand::DynamicKeymapGetKeycode) => {
                let keycode = self.keymap.keycode(Self::key_pos(packet[1], packet[2], packet[3])?)?;
                packet[4..6].copy_from_slice(&keycode.0.to_be_bytes());
            }
            Command::Via(ViaCommand::DynamicKeymapSetKeycode) => {
                let pos = Self::key_pos(packet[1], packet[2], packet[3])?;
                self.keymap
                    .set_keycode(pos, Keycode(u16::from_be_bytes([packet[4], packet[5]])))?;
            }
            Command::Via(ViaCommand::DynamicKeymapGetBuffer) => {
                // byte-addressed: big endian keycodes, so offsets may split a keycode
                let offset = u16::from_be_bytes([packet[1], packet[2]]) as usize;
                let size = packet[3] as usize;
                if size > BUFFER_CHUNK {
                    return Err(Error);
                }
                for i in 0..size {
                    let byte = offset + i;
                    let keycode = self.keymap.keycode(Self::key_at(byte / 2)?)?;
                    packet[4 + i] = keycode.0.to_be_bytes()[byte % 2];
                }
            }
            // no macros
            Command::Via(ViaCommand::DynamicKeymapMacroGetCount) => packet[1] = 0,
            Command::Via(ViaCommand::DynamicKeymapMacroGetBufferSize) => packet[1..3].fill(0),
            // Vial only, from capabilities
            Command::Vial(_) => return Err(Error),
        }
        Ok(())
    }
}

impl<K: KeymapBackend, C: Capability> PacketHandler for ViaDevice<K, C> {
    fn process(&mut self, packet: &mut Packet) {
        if !self.capabilities.process(packet) && self.process_via(packet).is_err() {
            unhandled(packet);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Keymap;

    #[test]
    fn unhandled() {
        let mut device = ViaDevice::new(Keymap::<1, 2, 2>::default(), ());
        for bytes in [
            &[0x42][..],                  // unknown command
            &[0x05, 0, 2, 0, 0x00, 0x04], // row out of range
            &[0x04, 1, 0, 0],             // layer out of range
            &[0x12, 0x00, 0x07, 2],       // buffer past the end (8 bytes)
            &[0x12, 0x00, 0x00, 29],      // buffer read larger than a packet
            &[0xFE, 0x42],                // unknown Vial command
            &[0xFE, 0x05],                // Vial unlock status, without the Vial capability
        ] {
            let mut packet = [0; 32];
            packet[..bytes.len()].copy_from_slice(bytes);
            device.process(&mut packet);
            assert_eq!(packet[0], crate::command::UNHANDLED, "{bytes:02x?}");
        }
    }
}
