use crate::{Error, Keycode};

/// A physical key's position in the matrix, as QMK's `keypos_t`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MatrixPos {
    pub row: u8,
    pub col: u8,
}

/// `(row, col)`
impl From<(u8, u8)> for MatrixPos {
    fn from((row, col): (u8, u8)) -> Self {
        Self { row, col }
    }
}

/// A key on a layer
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeyPos {
    pub layer: u8,
    pub key: MatrixPos,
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

/// A keymap of `L` layers by `R` rows by `C` cols. serde encodes its dimensions, then its keys,
/// and decodes one of any dimensions: each key keeps its position, those out of range are dropped, and
/// those not stored are as in [`Self::empty`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Keymap<const L: usize, const R: usize, const C: usize> {
    keys: [[[Keycode; C]; R]; L],
}

impl<const L: usize, const R: usize, const C: usize> Keymap<L, R, C> {
    // the wire format addresses the keymap with u8 indices and a u16 byte offset
    const DIMENSIONS_FIT: () = assert!(L <= 255 && R <= 255 && C <= 255 && L * R * C * 2 <= 0x10000);

    pub const fn new(keys: [[[Keycode; C]; R]; L]) -> Self {
        let () = Self::DIMENSIONS_FIT;
        Self { keys }
    }

    /// `KC_NO` on layer 0 and `KC_TRNS` above, so an upper layer only changes the keys set on it.
    /// Consistent with QMK behavior.
    pub const fn empty() -> Self {
        let mut keys = [[[Keycode::TRANSPARENT; C]; R]; L];
        if L > 0 {
            keys[0] = [[Keycode::NO; C]; R];
        }
        Self::new(keys)
    }

    pub fn get(&self, layer: u8, key: impl Into<MatrixPos>) -> Result<Keycode, Error> {
        let MatrixPos { row, col } = key.into();
        let keys = self.keys.get(layer as usize).and_then(|l| l.get(row as usize));
        keys.and_then(|r| r.get(col as usize)).copied().ok_or(Error)
    }

    pub fn set(&mut self, layer: u8, key: impl Into<MatrixPos>, keycode: Keycode) -> Result<(), Error> {
        let MatrixPos { row, col } = key.into();
        let keys = self.keys.get_mut(layer as usize).and_then(|l| l.get_mut(row as usize));
        *keys.and_then(|r| r.get_mut(col as usize)).ok_or(Error)? = keycode;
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

#[cfg(feature = "serde")]
impl<const L: usize, const R: usize, const C: usize> serde::Serialize for Keymap<L, R, C> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        crate::flat::serialize([L, R, C], self.keys.as_flattened().as_flattened(), serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, const L: usize, const R: usize, const C: usize> serde::Deserialize<'de> for Keymap<L, R, C> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut keymap = Self::empty();
        crate::flat::deserialize(
            [L, R, C],
            keymap.keys.as_flattened_mut().as_flattened_mut(),
            deserializer,
        )?;
        Ok(keymap)
    }
}

#[cfg(feature = "postcard")]
impl<const L: usize, const R: usize, const C: usize> postcard::experimental::max_size::MaxSize for Keymap<L, R, C> {
    const POSTCARD_MAX_SIZE: usize = crate::flat::max_size(L * R * C);
}

impl<const L: usize, const R: usize, const C: usize> KeymapBackend for Keymap<L, R, C> {
    const LAYERS: u8 = L as u8;
    const ROWS: u8 = R as u8;
    const COLS: u8 = C as u8;

    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error> {
        self.get(pos.layer, pos.key)
    }

    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error> {
        self.set(pos.layer, pos.key, keycode)
    }
}

#[cfg(all(test, feature = "postcard"))]
mod tests {
    use super::*;
    use postcard::experimental::max_size::MaxSize;

    fn numbered<const L: usize, const R: usize, const C: usize>() -> Keymap<L, R, C> {
        let mut keymap = Keymap::empty();
        for (l, layer) in keymap.keys_mut().iter_mut().enumerate() {
            for (r, row) in layer.iter_mut().enumerate() {
                for (c, key) in row.iter_mut().enumerate() {
                    *key = Keycode((l * 0x100 + r * 0x10 + c + 1) as u16);
                }
            }
        }
        keymap
    }

    #[test]
    fn postcard_round_trip_within_max_size() {
        let mut keymap = Keymap::<2, 2, 3>::new([[[Keycode(0xFFFF); 3]; 2]; 2]); // largest varint per key
        let mut buf = [0u8; Keymap::<2, 2, 3>::POSTCARD_MAX_SIZE];
        assert_eq!(postcard::to_slice(&keymap, &mut buf).unwrap().len(), buf.len());
        keymap.set(1, (1, 2), Keycode(0x04)).unwrap();
        let used = postcard::to_slice(&keymap, &mut buf).unwrap().len();
        assert_eq!(postcard::from_bytes::<Keymap<2, 2, 3>>(&buf[..used]).unwrap(), keymap);
    }

    #[test]
    fn decodes_other_dimensions_by_position() {
        let stored = postcard::to_allocvec(&numbered::<2, 2, 3>()).unwrap();

        // every dimension shrunk: keys out of range are dropped
        let smaller: Keymap<1, 1, 2> = postcard::from_bytes(&stored).unwrap();
        assert_eq!(smaller, numbered());

        // every dimension grown: new positions are KC_NO on layer 0, KC_TRNS above
        let larger: Keymap<3, 3, 4> = postcard::from_bytes(&stored).unwrap();
        for l in 0..3 {
            for r in 0..3 {
                for c in 0..4 {
                    let expected = match (l < 2 && r < 2 && c < 3, l) {
                        (true, _) => numbered::<3, 3, 4>().get(l, (r, c)),
                        (false, 0) => Ok(Keycode::NO),
                        (false, _) => Ok(Keycode::TRANSPARENT),
                    };
                    assert_eq!(larger.get(l, (r, c)), expected, "({l}, {r}, {c})");
                }
            }
        }

        // a stored dimension of 0
        let none = postcard::to_allocvec(&Keymap::<1, 0, 3>::empty()).unwrap();
        assert_eq!(postcard::from_bytes::<Keymap<2, 2, 3>>(&none).unwrap(), Keymap::empty());

        // mixed
        let mixed: Keymap<1, 3, 2> = postcard::from_bytes(&stored).unwrap();
        assert_eq!(
            mixed.keys(),
            &[[
                [Keycode(0x01), Keycode(0x02)],
                [Keycode(0x11), Keycode(0x12)],
                [Keycode::NO; 2]
            ]]
        );
    }

    #[test]
    fn truncated_is_an_error() {
        let stored = postcard::to_allocvec(&numbered::<2, 2, 3>()).unwrap();
        for len in 0..stored.len() {
            assert!(
                postcard::from_bytes::<Keymap<2, 2, 3>>(&stored[..len]).is_err(),
                "{len} bytes"
            );
        }
    }
}
