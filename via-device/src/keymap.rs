use crate::array3;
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

/// Keymap for `L` layers by `R` rows by `C` cols.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(transparent))]
#[cfg_attr(feature = "postcard", derive(postcard::experimental::max_size::MaxSize))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Keymap<const L: usize, const R: usize, const C: usize> {
    #[cfg_attr(feature = "serde", serde(with = "array3::plain"))]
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

    /// Copies the keys of `src`, of any dimensions, at the positions both have.
    /// `src` keys out of range are dropped are dropped, and positions not in `src` are unchanged.
    /// Useful for migrating a stored keymap to different dimensions.
    pub fn copy_overlap_from<const L2: usize, const R2: usize, const C2: usize>(&mut self, src: &Keymap<L2, R2, C2>) {
        array3::copy_overlap(&mut self.keys, &src.keys);
    }
}

impl<const L: usize, const R: usize, const C: usize> Default for Keymap<L, R, C> {
    fn default() -> Self {
        Self::empty()
    }
}

#[cfg(feature = "serde")]
impl<const L: usize, const R: usize, const C: usize> serde::Serialize for crate::Resizable<Keymap<L, R, C>> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        array3::serialize_tagged(&self.0.keys, serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, const L: usize, const R: usize, const C: usize> serde::Deserialize<'de>
    for crate::Resizable<Keymap<L, R, C>>
{
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut keymap = Keymap::empty();
        array3::deserialize_tagged(&mut keymap.keys, deserializer)?;
        Ok(Self(keymap))
    }
}

#[cfg(feature = "serde")]
impl<const L: usize, const R: usize, const C: usize> From<crate::Resizable<Self>> for Keymap<L, R, C> {
    fn from(r: crate::Resizable<Self>) -> Self {
        r.0
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn numbered<const L: usize, const R: usize, const C: usize>() -> Keymap<L, R, C> {
        let mut keymap = Keymap::empty();
        for (l, layer) in keymap.keys.iter_mut().enumerate() {
            for (r, row) in layer.iter_mut().enumerate() {
                for (c, key) in row.iter_mut().enumerate() {
                    *key = Keycode((l * 0x100 + r * 0x10 + c + 1) as u16);
                }
            }
        }
        keymap
    }

    /// `src` copied onto an empty keymap
    pub(crate) fn resized<
        const L: usize,
        const R: usize,
        const C: usize,
        const L2: usize,
        const R2: usize,
        const C2: usize,
    >(
        src: &Keymap<L2, R2, C2>,
    ) -> Keymap<L, R, C> {
        let mut keymap = Keymap::empty();
        keymap.copy_overlap_from(src);
        keymap
    }

    /// Checks `resized` against `numbered::<2, 2, 3>()` resized by position
    pub(crate) fn assert_resized_from_numbered<const L: usize, const R: usize, const C: usize>(
        resized: &Keymap<L, R, C>,
    ) {
        for l in 0..L as u8 {
            for r in 0..R as u8 {
                for c in 0..C as u8 {
                    let expected = match (l < 2 && r < 2 && c < 3, l) {
                        (true, _) => numbered::<2, 2, 3>().get(l, (r, c)),
                        (false, 0) => Ok(Keycode::NO),
                        (false, _) => Ok(Keycode::TRANSPARENT),
                    };
                    assert_eq!(resized.get(l, (r, c)), expected, "({l}, {r}, {c})");
                }
            }
        }
    }

    #[test]
    fn copy_overlap_from_keeps_positions() {
        let keymap = numbered::<2, 2, 3>();
        assert_eq!(resized::<2, 2, 3, _, _, _>(&keymap), keymap);
        assert_eq!(resized::<1, 1, 2, _, _, _>(&keymap), numbered()); // shrunk: out of range dropped
        assert_resized_from_numbered(&resized::<3, 3, 4, _, _, _>(&keymap)); // grown: as empty()
        assert_resized_from_numbered(&resized::<1, 3, 2, _, _, _>(&keymap)); // mixed
        assert_eq!(
            resized::<2, 2, 3, _, _, _>(&Keymap::<1, 0, 3>::empty()),
            Keymap::empty()
        );
    }
}

#[cfg(all(test, feature = "postcard"))]
mod postcard_tests {
    use super::tests::{assert_resized_from_numbered, numbered, resized};
    use super::*;
    use crate::Resizable;
    use postcard::experimental::max_size::MaxSize;

    #[test]
    fn plain_round_trip_within_max_size() {
        let mut keymap = Keymap::<2, 2, 3>::new([[[Keycode(0xFFFF); 3]; 2]; 2]); // largest varint per key
        let mut buf = [0u8; Keymap::<2, 2, 3>::POSTCARD_MAX_SIZE];
        assert_eq!(postcard::to_slice(&keymap, &mut buf).unwrap().len(), buf.len());
        keymap.set(1, (1, 2), Keycode(0x04)).unwrap();
        let used = postcard::to_slice(&keymap, &mut buf).unwrap().len();
        assert_eq!(postcard::from_bytes::<Keymap<2, 2, 3>>(&buf[..used]).unwrap(), keymap);
    }

    #[test]
    fn resizable_round_trip_within_max_size() {
        let keymap = Resizable(Keymap::<2, 2, 3>::new([[[Keycode(0xFFFF); 3]; 2]; 2]));
        let mut buf = [0u8; Resizable::<Keymap<2, 2, 3>>::POSTCARD_MAX_SIZE];
        assert_eq!(postcard::to_slice(&keymap, &mut buf).unwrap().len(), buf.len());
        assert_eq!(
            postcard::from_bytes::<Resizable<Keymap<2, 2, 3>>>(&buf).unwrap(),
            keymap
        );
    }

    #[test]
    fn resizable_decodes_other_dimensions_by_position() {
        let stored = postcard::to_allocvec(&Resizable(numbered::<2, 2, 3>())).unwrap();
        let decode = |bytes: &[u8]| postcard::from_bytes::<Resizable<Keymap<3, 3, 4>>>(bytes).unwrap().0;
        assert_resized_from_numbered(&decode(&stored));
        assert_eq!(
            postcard::from_bytes::<Resizable<Keymap<1, 3, 2>>>(&stored).unwrap().0,
            resized(&numbered::<2, 2, 3>())
        );
        let none = postcard::to_allocvec(&Resizable(Keymap::<1, 0, 3>::empty())).unwrap();
        assert_eq!(decode(&none), Keymap::empty());
    }

    #[test]
    fn truncated_is_an_error() {
        let plain = postcard::to_allocvec(&numbered::<2, 2, 3>()).unwrap();
        for len in 0..plain.len() {
            assert!(
                postcard::from_bytes::<Keymap<2, 2, 3>>(&plain[..len]).is_err(),
                "plain {len} bytes"
            );
        }
        let tagged = postcard::to_allocvec(&Resizable(numbered::<2, 2, 3>())).unwrap();
        for len in 0..tagged.len() {
            assert!(
                postcard::from_bytes::<Resizable<Keymap<2, 2, 3>>>(&tagged[..len]).is_err(),
                "resizable {len} bytes"
            );
        }
    }

    /// Migration pattern for a non-resizable keymap, decode the old type and convert to new
    #[test]
    fn plain_migrates_by_decoding_the_old_type() {
        let stored = postcard::to_allocvec(&numbered::<2, 2, 3>()).unwrap();
        let old: Keymap<2, 2, 3> = postcard::from_bytes(&stored).unwrap();
        assert_resized_from_numbered(&resized::<3, 3, 4, _, _, _>(&old));
    }
}
