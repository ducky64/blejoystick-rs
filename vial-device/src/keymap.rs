use crate::{Error, Keycode};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeyPos {
    pub layer: u8,
    pub row: u8,
    pub col: u8,
}

/// Keymap storage, as VIA's dynamic keymap sees it. The backend defines the dimensions, which must
/// match vial.json `matrix`. Positions passed in are always in range.
pub trait KeymapBackend {
    const LAYERS: u8;
    const ROWS: u8;
    const COLS: u8;
    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error>;
    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error>;
}

/// A keymap of `L` layers by `R` rows by `C` cols. serde encodes it as a tuple, so postcard writes
/// no length.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "postcard", derive(postcard::experimental::max_size::MaxSize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Keymap<const L: usize, const R: usize, const C: usize> {
    // serde_with: serde has no array impls for const generic lengths
    #[cfg_attr(feature = "serde", serde(with = "serde_with::As::<[[[serde_with::Same; C]; R]; L]>"))]
    keys: [[[Keycode; C]; R]; L],
}

impl<const L: usize, const R: usize, const C: usize> Keymap<L, R, C> {
    // the wire format addresses the keymap with u8 indices and a u16 byte offset
    const DIMENSIONS_FIT: () = assert!(L <= 255 && R <= 255 && C <= 255 && L * R * C * 2 <= 0x10000);

    pub const fn new(keys: [[[Keycode; C]; R]; L]) -> Self {
        let () = Self::DIMENSIONS_FIT;
        Self { keys }
    }

    /// All `KC_NO`
    pub const fn empty() -> Self {
        Self::new([[[Keycode::NO; C]; R]; L])
    }

    pub fn get(&self, layer: usize, row: usize, col: usize) -> Result<Keycode, Error> {
        self.keys.get(layer).and_then(|l| l.get(row)).and_then(|r| r.get(col)).copied().ok_or(Error)
    }

    pub fn set(&mut self, layer: usize, row: usize, col: usize, keycode: Keycode) -> Result<(), Error> {
        let key = self.keys.get_mut(layer).and_then(|l| l.get_mut(row)).and_then(|r| r.get_mut(col));
        *key.ok_or(Error)? = keycode;
        Ok(())
    }

    pub const fn keys(&self) -> &[[[Keycode; C]; R]; L] {
        &self.keys
    }

    pub fn keys_mut(&mut self) -> &mut [[[Keycode; C]; R]; L] {
        &mut self.keys
    }
}

impl<const L: usize, const R: usize, const C: usize> Default for Keymap<L, R, C> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<const L: usize, const R: usize, const C: usize> KeymapBackend for Keymap<L, R, C> {
    const LAYERS: u8 = L as u8;
    const ROWS: u8 = R as u8;
    const COLS: u8 = C as u8;

    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error> {
        self.get(pos.layer as usize, pos.row as usize, pos.col as usize)
    }

    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error> {
        self.set(pos.layer as usize, pos.row as usize, pos.col as usize, keycode)
    }
}

#[cfg(all(test, feature = "serde", feature = "postcard"))]
mod tests {
    use super::*;
    use postcard::experimental::max_size::MaxSize;

    #[test]
    fn postcard_round_trip_within_max_size() {
        let mut keymap = Keymap::<2, 2, 3>::new([[[Keycode(0xFFFF); 3]; 2]; 2]); // largest varint per key
        keymap.set(1, 1, 2, Keycode(0x04)).unwrap();
        let mut buf = [0u8; Keymap::<2, 2, 3>::POSTCARD_MAX_SIZE];
        let used = postcard::to_slice(&keymap, &mut buf).unwrap().len();
        assert_eq!(used, Keymap::<2, 2, 3>::POSTCARD_MAX_SIZE - 2); // 0x04 is a 1-byte varint
        assert_eq!(postcard::from_bytes::<Keymap<2, 2, 3>>(&buf[..used]).unwrap(), keymap);
    }
}
