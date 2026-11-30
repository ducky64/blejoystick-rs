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
        Self {
            dir: self.dir.reversed(),
            ..self
        }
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

/// Keycodes for `N` encoders by 2 directions, on `L` layers. Serialized like [`crate::Keymap`], so
/// it also decodes one of other dimensions.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EncoderMap<const L: usize, const N: usize> {
    keys: [[[Keycode; 2]; N]; L],
}

impl<const L: usize, const N: usize> EncoderMap<L, N> {
    const DIMENSIONS_FIT: () = assert!(L <= 255 && N <= 255);

    /// `keys[layer][index]` is `[ccw, cw]`
    pub const fn new(keys: [[[Keycode; 2]; N]; L]) -> Self {
        let () = Self::DIMENSIONS_FIT;
        Self { keys }
    }

    /// `KC_NO` on layer 0 and `KC_TRNS` above, as [`crate::Keymap::empty`]
    pub const fn empty() -> Self {
        let mut keys = [[[Keycode::TRANSPARENT; 2]; N]; L];
        if L > 0 {
            keys[0] = [[Keycode::NO; 2]; N];
        }
        Self::new(keys)
    }

    pub fn get(&self, layer: usize, index: usize, dir: Direction) -> Result<Keycode, Error> {
        self.keys
            .get(layer)
            .and_then(|l| l.get(index))
            .map(|e| e[dir as usize])
            .ok_or(Error)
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

#[cfg(feature = "serde")]
impl<const L: usize, const N: usize> serde::Serialize for EncoderMap<L, N> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        crate::flat::serialize([L, N, 2], self.keys.as_flattened().as_flattened(), serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, const L: usize, const N: usize> serde::Deserialize<'de> for EncoderMap<L, N> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut map = Self::empty();
        crate::flat::deserialize([L, N, 2], map.keys.as_flattened_mut().as_flattened_mut(), deserializer)?;
        Ok(map)
    }
}

#[cfg(feature = "postcard")]
impl<const L: usize, const N: usize> postcard::experimental::max_size::MaxSize for EncoderMap<L, N> {
    const POSTCARD_MAX_SIZE: usize = crate::flat::max_size(L * N * 2);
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
pub struct VialEncoder<E: EncoderBackend>(pub E);

impl<E: EncoderBackend> VialEncoder<E> {
    fn pos(layer: u8, index: u8, dir: u8) -> Result<EncoderPos, Error> {
        let dir = Direction::from_index(dir).ok_or(Error)?;
        (layer < E::LAYERS && index < E::COUNT)
            .then_some(EncoderPos { layer, index, dir })
            .ok_or(Error)
    }
}

impl<E: EncoderBackend> Capability for VialEncoder<E> {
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
                if Self::pos(packet[2], packet[3], packet[4])
                    .and_then(|pos| self.0.set_keycode(pos, keycode))
                    .is_err()
                {
                    unhandled(packet);
                }
                true
            }
            _ => false,
        }
    }
}

#[cfg(all(test, feature = "postcard"))]
mod tests {
    use super::*;
    use postcard::experimental::max_size::MaxSize;

    #[test]
    fn postcard_round_trip_within_max_size() {
        let map = EncoderMap::<2, 3>::new([[[Keycode(0xFFFF); 2]; 3]; 2]);
        let mut buf = [0u8; EncoderMap::<2, 3>::POSTCARD_MAX_SIZE];
        let used = postcard::to_slice(&map, &mut buf).unwrap().len();
        assert_eq!(used, buf.len());
        assert_eq!(postcard::from_bytes::<EncoderMap<2, 3>>(&buf).unwrap(), map);
    }

    #[test]
    fn decodes_other_counts_by_position() {
        let a = [Keycode(1), Keycode(2)];
        let b = [Keycode(3), Keycode(4)];
        let stored = postcard::to_allocvec(&EncoderMap::<1, 2>::new([[a, b]])).unwrap();
        assert_eq!(
            postcard::from_bytes::<EncoderMap<1, 1>>(&stored).unwrap(),
            EncoderMap::new([[a]])
        );
        let (none, trns) = ([Keycode::NO; 2], [Keycode::TRANSPARENT; 2]);
        assert_eq!(
            postcard::from_bytes::<EncoderMap<2, 3>>(&stored).unwrap(),
            EncoderMap::new([[a, b, none], [trns; 3]])
        );
    }
}
