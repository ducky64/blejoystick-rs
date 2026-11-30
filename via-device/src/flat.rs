//! Serde for a 3-dimensional keycode array, as one tuple: its dimensions, then its keycodes in
//! order. Decoding tolerates stored dimensions that differ from the type's: keycodes keep their
//! position, those out of range are dropped, and positions not stored keep their prior value.

use core::fmt;

use serde::de::{self, Deserialize, Deserializer, SeqAccess, Visitor};
use serde::ser::{SerializeTuple, Serializer};

use crate::Keycode;

/// `keys` is the flattened array of `dims`, each at most 255
pub(crate) fn serialize<S: Serializer>(dims: [usize; 3], keys: &[Keycode], serializer: S) -> Result<S::Ok, S::Error> {
    let mut tuple = serializer.serialize_tuple(3 + keys.len())?;
    for dim in dims {
        tuple.serialize_element(&(dim as u8))?;
    }
    for keycode in keys {
        tuple.serialize_element(keycode)?;
    }
    tuple.end()
}

pub(crate) fn deserialize<'de, D: Deserializer<'de>>(
    dims: [usize; 3],
    keys: &mut [Keycode],
    deserializer: D,
) -> Result<(), D::Error> {
    // The length is only known once the dimensions are read. postcard ignores it and reads
    // elements as asked, so it doesn't need to be exact.
    deserializer.deserialize_tuple(usize::MAX, Flat { dims, keys })
}

#[cfg(feature = "postcard")]
pub(crate) const fn max_size(len: usize) -> usize {
    3 + len * <Keycode as postcard::experimental::max_size::MaxSize>::POSTCARD_MAX_SIZE
}

struct Flat<'a> {
    dims: [usize; 3],        // target dimensions
    keys: &'a mut [Keycode], // target buffer
}

impl<'de> Visitor<'de> for Flat<'_> {
    type Value = ();

    fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("dimensions, then keycodes")
    }

    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
        let [layers, rows, cols] = [next(&mut seq)?, next(&mut seq)?, next(&mut seq)?].map(|dim: u8| dim as usize);
        let [l, r, c] = self.dims;
        for layer in 0..layers {
            for row in 0..rows {
                for col in 0..cols {
                    let keycode: Keycode = next(&mut seq)?;
                    if layer < l && row < r && col < c {
                        self.keys[(layer * r + row) * c + col] = keycode;
                    }
                }
            }
        }
        Ok(())
    }
}

fn next<'de, T: Deserialize<'de>, A: SeqAccess<'de>>(seq: &mut A) -> Result<T, A::Error> {
    seq.next_element()?.ok_or_else(|| de::Error::custom("truncated"))
}
