use crate::array3;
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

/// Keymap for `N` encoders by 2 directions, on `L` layers.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(transparent))]
#[cfg_attr(feature = "postcard", derive(postcard::experimental::max_size::MaxSize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EncoderMap<const L: usize, const N: usize> {
    #[cfg_attr(feature = "serde", serde(with = "array3::plain"))]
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

    /// Copies the keycodes of `src`, of any dimensions, as [`crate::Keymap::copy_overlap_from`]
    pub fn copy_overlap_from<const L2: usize, const N2: usize>(&mut self, src: &EncoderMap<L2, N2>) {
        array3::copy_overlap(&mut self.keys, &src.keys);
    }
}

impl<const L: usize, const N: usize> Default for EncoderMap<L, N> {
    fn default() -> Self {
        Self::empty()
    }
}

#[cfg(feature = "serde")]
impl<const L: usize, const N: usize> serde::Serialize for crate::Resizable<EncoderMap<L, N>> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        array3::serialize_tagged(&self.0.keys, serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, const L: usize, const N: usize> serde::Deserialize<'de> for crate::Resizable<EncoderMap<L, N>> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut map = EncoderMap::empty();
        array3::deserialize_tagged(&mut map.keys, deserializer)?;
        Ok(Self(map))
    }
}

#[cfg(feature = "serde")]
impl<const L: usize, const N: usize> From<crate::Resizable<Self>> for EncoderMap<L, N> {
    fn from(r: crate::Resizable<Self>) -> Self {
        r.0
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

#[cfg(test)]
mod tests {
    use super::*;

    const A: [Keycode; 2] = [Keycode(1), Keycode(2)];
    const B: [Keycode; 2] = [Keycode(3), Keycode(4)];
    const NONE: [Keycode; 2] = [Keycode::NO; 2];
    const TRNS: [Keycode; 2] = [Keycode::TRANSPARENT; 2];

    /// `src` copied onto an empty map
    fn resized<const L: usize, const N: usize, const L2: usize, const N2: usize>(
        src: &EncoderMap<L2, N2>,
    ) -> EncoderMap<L, N> {
        let mut map = EncoderMap::empty();
        map.copy_overlap_from(src);
        map
    }

    #[test]
    fn copy_overlap_from_keeps_positions() {
        let map = EncoderMap::<1, 2>::new([[A, B]]);
        assert_eq!(resized::<1, 1, _, _>(&map), EncoderMap::new([[A]]));
        assert_eq!(resized::<2, 3, _, _>(&map), EncoderMap::new([[A, B, NONE], [TRNS; 3]]));
    }

    #[cfg(feature = "postcard")]
    mod postcard {
        use super::*;
        use crate::Resizable;
        use ::postcard::experimental::max_size::MaxSize;
        use ::postcard::{from_bytes, to_allocvec, to_slice};

        #[test]
        fn round_trip_within_max_size() {
            let map = EncoderMap::<2, 3>::new([[[Keycode(0xFFFF); 2]; 3]; 2]);
            let mut buf = [0u8; EncoderMap::<2, 3>::POSTCARD_MAX_SIZE];
            assert_eq!(to_slice(&map, &mut buf).unwrap().len(), buf.len());
            assert_eq!(from_bytes::<EncoderMap<2, 3>>(&buf).unwrap(), map);

            let mut buf = [0u8; Resizable::<EncoderMap<2, 3>>::POSTCARD_MAX_SIZE];
            assert_eq!(to_slice(&Resizable(map), &mut buf).unwrap().len(), buf.len());
            assert_eq!(from_bytes::<Resizable<EncoderMap<2, 3>>>(&buf).unwrap().0, map);
        }

        #[test]
        fn resizable_decodes_other_counts_by_position() {
            let map = EncoderMap::<1, 2>::new([[A, B]]);
            let stored = to_allocvec(&Resizable(map)).unwrap();
            assert_eq!(stored[..3], [1, 2, 2]);
            assert_eq!(stored[3..], to_allocvec(&map).unwrap()[..]);
            assert_eq!(
                from_bytes::<Resizable<EncoderMap<1, 1>>>(&stored).unwrap().0,
                resized(&map)
            );
            assert_eq!(
                from_bytes::<Resizable<EncoderMap<2, 3>>>(&stored).unwrap().0,
                resized(&map)
            );
        }
    }
}
