use crate::command::{unhandled, Command, VialCommand};
use crate::{Capability, Error, Keycode, Packet};

/// Vial's encoder direction index: 0 is counter-clockwise, 1 clockwise
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Direction {
    Ccw = 0,
    Cw = 1,
}

impl Direction {
    pub const fn from_index(index: u8) -> Option<Self> {
        match index {
            0 => Some(Direction::Ccw),
            1 => Some(Direction::Cw),
            _ => None,
        }
    }

    pub const fn reversed(self) -> Self {
        match self {
            Direction::Ccw => Direction::Cw,
            Direction::Cw => Direction::Ccw,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EncoderPos {
    pub layer: u8,
    pub index: u8,
    pub dir: Direction,
}

impl EncoderPos {
    /// The other direction of the same encoder
    pub const fn reversed(self) -> Self {
        Self { dir: self.dir.reversed(), ..self }
    }
}

/// Encoder keycode storage. `LAYERS` must match the keymap's; `COUNT` the encoders in vial.json.
/// Positions passed in are always in range.
pub trait EncoderBackend {
    const LAYERS: u8;
    const COUNT: u8;
    fn keycode(&self, pos: EncoderPos) -> Result<Keycode, Error>;
    fn set_keycode(&mut self, pos: EncoderPos, keycode: Keycode) -> Result<(), Error>;
}

/// Keycodes for `N` encoders by 2 directions, on `L` layers. Serialized like [`crate::Keymap`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "postcard", derive(postcard::experimental::max_size::MaxSize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EncoderMap<const L: usize, const N: usize> {
    #[cfg_attr(feature = "serde", serde(with = "serde_with::As::<[[[serde_with::Same; 2]; N]; L]>"))]
    keys: [[[Keycode; 2]; N]; L],
}

impl<const L: usize, const N: usize> EncoderMap<L, N> {
    const DIMENSIONS_FIT: () = assert!(L <= 255 && N <= 255);

    /// `keys[layer][index]` is `[ccw, cw]`
    pub const fn new(keys: [[[Keycode; 2]; N]; L]) -> Self {
        let () = Self::DIMENSIONS_FIT;
        Self { keys }
    }

    /// All `KC_NO`
    pub const fn empty() -> Self {
        Self::new([[[Keycode::NO; 2]; N]; L])
    }

    pub fn get(&self, layer: usize, index: usize, dir: Direction) -> Result<Keycode, Error> {
        self.keys.get(layer).and_then(|l| l.get(index)).map(|e| e[dir as usize]).ok_or(Error)
    }

    pub fn set(&mut self, layer: usize, index: usize, dir: Direction, keycode: Keycode) -> Result<(), Error> {
        let encoder = self.keys.get_mut(layer).and_then(|l| l.get_mut(index));
        encoder.ok_or(Error)?[dir as usize] = keycode;
        Ok(())
    }

    pub const fn keys(&self) -> &[[[Keycode; 2]; N]; L] {
        &self.keys
    }

    pub fn keys_mut(&mut self) -> &mut [[[Keycode; 2]; N]; L] {
        &mut self.keys
    }
}

impl<const L: usize, const N: usize> Default for EncoderMap<L, N> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<const L: usize, const N: usize> EncoderBackend for EncoderMap<L, N> {
    const LAYERS: u8 = L as u8;
    const COUNT: u8 = N as u8;

    fn keycode(&self, pos: EncoderPos) -> Result<Keycode, Error> {
        self.get(pos.layer as usize, pos.index as usize, pos.dir)
    }

    fn set_keycode(&mut self, pos: EncoderPos, keycode: Keycode) -> Result<(), Error> {
        self.set(pos.layer as usize, pos.index as usize, pos.dir, keycode)
    }
}

/// Vial encoder keymaps (`FE 03` / `FE 04`). The backend's `LAYERS` should match the keymap's.
pub struct Encoders<E: EncoderBackend>(pub E);

impl<E: EncoderBackend> Encoders<E> {
    fn pos(layer: u8, index: u8, dir: u8) -> Result<EncoderPos, Error> {
        let dir = Direction::from_index(dir).ok_or(Error)?;
        (layer < E::LAYERS && index < E::COUNT).then_some(EncoderPos { layer, index, dir }).ok_or(Error)
    }
}

impl<E: EncoderBackend> Capability for Encoders<E> {
    fn process(&mut self, packet: &mut Packet) -> bool {
        match Command::try_from(&*packet) {
            Ok(Command::Vial(VialCommand::GetEncoder)) => {
                let keycodes = Self::pos(packet[2], packet[3], Direction::Ccw as u8)
                    .and_then(|ccw| Ok([self.0.keycode(ccw)?, self.0.keycode(ccw.reversed())?]));
                match keycodes {
                    Ok([ccw, cw]) => {
                        packet.fill(0);
                        packet[0..2].copy_from_slice(&ccw.0.to_be_bytes());
                        packet[2..4].copy_from_slice(&cw.0.to_be_bytes());
                    }
                    Err(Error) => unhandled(packet),
                }
                true
            }
            Ok(Command::Vial(VialCommand::SetEncoder)) => {
                // vial-qmk: layer, index, direction, then a big endian keycode; the response
                // echoes the request
                let keycode = Keycode(u16::from_be_bytes([packet[5], packet[6]]));
                if Self::pos(packet[2], packet[3], packet[4]).and_then(|pos| self.0.set_keycode(pos, keycode)).is_err() {
                    unhandled(packet);
                }
                true
            }
            _ => false,
        }
    }
}
