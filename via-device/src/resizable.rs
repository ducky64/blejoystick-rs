use crate::array3;
use crate::encoder::EncoderMap;
use crate::keymap::Keymap;

/// A [`crate::Keymap`] or [`crate::EncoderMap`] serialized with its dimensions, so it decodes one
/// of any dimensions. Behavior matches `copy_overlap_from` onto `empty()`: each keycode keeps its
/// position, those out of range are dropped, and positions not stored are as in `empty()`.
///
/// Use it to persist a map whose dimensions may change between firmware versions. It's plain data:
/// convert to and from the map with `From` / `Into`, or `.0`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Resizable<T>(pub T);

impl<T> From<T> for Resizable<T> {
    fn from(map: T) -> Self {
        Self(map)
    }
}

impl<T> Resizable<T> {
    pub fn into_inner(self) -> T {
        self.0
    }
}

impl<const L: usize, const R: usize, const C: usize> From<Resizable<Self>> for Keymap<L, R, C> {
    fn from(r: Resizable<Self>) -> Self {
        r.0
    }
}

impl<const L: usize, const N: usize> From<Resizable<Self>> for EncoderMap<L, N> {
    fn from(r: Resizable<Self>) -> Self {
        r.0
    }
}

/// The dimensions (3 bytes), then the plain encoding
#[cfg(feature = "postcard")]
impl<T: postcard::experimental::max_size::MaxSize> postcard::experimental::max_size::MaxSize for Resizable<T>
where
    Self: serde::Serialize,
{
    const POSTCARD_MAX_SIZE: usize = 3 + T::POSTCARD_MAX_SIZE;
}

impl<const L: usize, const R: usize, const C: usize> serde::Serialize for Resizable<Keymap<L, R, C>> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        array3::serialize_tagged(&self.0.keys, serializer)
    }
}

impl<'de, const L: usize, const R: usize, const C: usize> serde::Deserialize<'de> for Resizable<Keymap<L, R, C>> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut keymap = Keymap::empty();
        array3::deserialize_tagged(&mut keymap.keys, deserializer)?;
        Ok(Self(keymap))
    }
}

impl<const L: usize, const N: usize> serde::Serialize for Resizable<EncoderMap<L, N>> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        array3::serialize_tagged(&self.0.keys, serializer)
    }
}

impl<'de, const L: usize, const N: usize> serde::Deserialize<'de> for Resizable<EncoderMap<L, N>> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut map = EncoderMap::empty();
        array3::deserialize_tagged(&mut map.keys, deserializer)?;
        Ok(Self(map))
    }
}

#[cfg(all(test, feature = "postcard"))]
mod postcard_tests {
    use super::*;
    use crate::keymap::tests::{assert_resized_from_numbered, numbered, resized};
    use crate::Keycode;
    use postcard::experimental::max_size::MaxSize;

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

    /// The stored format, byte for byte: settings already in flash must keep decoding. The plain
    /// encoding is the keycodes as postcard varints; tagged is the dimensions, then plain.
    #[test]
    fn format_is_stable() {
        let keymap = Keymap::<1, 1, 2>::new([[[Keycode(0x04), Keycode(0x1234)]]]);
        let plain = [0x04, 0xB4, 0x24];
        let tagged = [1, 1, 2, 0x04, 0xB4, 0x24];
        assert_eq!(postcard::to_allocvec(&keymap).unwrap(), plain);
        assert_eq!(postcard::to_allocvec(&Resizable(keymap)).unwrap(), tagged);
        assert_eq!(postcard::from_bytes::<Keymap<1, 1, 2>>(&plain).unwrap(), keymap);
        assert_eq!(
            postcard::from_bytes::<Resizable<Keymap<1, 1, 2>>>(&tagged).unwrap().0,
            keymap
        );

        let encoders = EncoderMap::<1, 1>::new([[[Keycode(0x04), Keycode(0x1234)]]]);
        assert_eq!(postcard::to_allocvec(&encoders).unwrap(), plain);
        assert_eq!(postcard::to_allocvec(&Resizable(encoders)).unwrap(), tagged);
    }

    #[test]
    fn encoder_map_decodes_other_counts_by_position() {
        let (a, b) = ([Keycode(1), Keycode(2)], [Keycode(3), Keycode(4)]);
        let map = EncoderMap::<1, 2>::new([[a, b]]);
        let stored = postcard::to_allocvec(&Resizable(map)).unwrap();
        let (none, trns) = ([Keycode::NO; 2], [Keycode::TRANSPARENT; 2]);
        assert_eq!(
            postcard::from_bytes::<Resizable<EncoderMap<1, 1>>>(&stored).unwrap().0,
            EncoderMap::new([[a]])
        );
        assert_eq!(
            postcard::from_bytes::<Resizable<EncoderMap<2, 3>>>(&stored).unwrap().0,
            EncoderMap::new([[a, b, none], [trns; 3]])
        );
    }

    #[test]
    fn truncated_is_an_error() {
        let tagged = postcard::to_allocvec(&Resizable(numbered::<2, 2, 3>())).unwrap();
        for len in 0..tagged.len() {
            assert!(
                postcard::from_bytes::<Resizable<Keymap<2, 2, 3>>>(&tagged[..len]).is_err(),
                "resizable {len} bytes"
            );
        }
    }
}
