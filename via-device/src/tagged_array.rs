//! [`TaggedArray`] and [`TaggedArray3`]: arrays serialized with their dimensions,
//! allowing the overlap to deserialize to another TaggedArray with different dimensions.
//! Defined for rank-1 and rank-3 (keymaps).

use core::fmt;
use core::marker::PhantomData;

use serde::de::{self, Deserialize, Deserializer, SeqAccess, Visitor};
use serde::ser::{Serialize, SerializeTuple, Serializer};

/// `[T; N]` serialized as its length, then its elements.
///
/// Deserializes from bytes serialized with a different length.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TaggedArray<T, const N: usize> {
    pub array: [T; N],
    stored: [usize; 1],
}

/// `[[[T; C]; B]; A]` serialized as its dimensions `A`, `B`, `C`, then its elements..
///
/// Deserializes from bytes serialized with a different length.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TaggedArray3<T, const A: usize, const B: usize, const C: usize> {
    pub array: [[[T; C]; B]; A],
    stored: [usize; 3],
}

impl<T, const N: usize> TaggedArray<T, N> {
    pub const fn new(array: [T; N]) -> Self {
        Self { array, stored: [N] }
    }

    pub fn into_array(self) -> [T; N] {
        self.array
    }

    /// Occupied dimensions of the array.
    pub const fn stored_dims(&self) -> [usize; 1] {
        self.stored
    }

    /// Copies the elements that were stored onto `dst`. Does not modify `dst` outside stored dimensions.
    pub fn copy_stored_onto(&self, dst: &mut [T; N])
    where
        T: Copy,
    {
        let n = self.stored[0].min(N);
        dst[..n].copy_from_slice(&self.array[..n]);
    }
}

impl<T, const A: usize, const B: usize, const C: usize> TaggedArray3<T, A, B, C> {
    pub const fn new(array: [[[T; C]; B]; A]) -> Self {
        Self {
            array,
            stored: [A, B, C],
        }
    }

    pub fn into_array(self) -> [[[T; C]; B]; A] {
        self.array
    }

    /// Occupied dimensions of the array.
    pub const fn stored_dims(&self) -> [usize; 3] {
        self.stored
    }

    /// Copies the elements that were stored onto `dst`. Does not modify `dst` outside stored dimensions.
    pub fn copy_stored_onto(&self, dst: &mut [[[T; C]; B]; A])
    where
        T: Copy,
    {
        let [a, b, c] = self.stored;
        for (dst, src) in dst.iter_mut().zip(&self.array).take(a) {
            for (dst, src) in dst.iter_mut().zip(src).take(b) {
                let c = c.min(C);
                dst[..c].copy_from_slice(&src[..c]);
            }
        }
    }
}

impl<T, const N: usize> From<[T; N]> for TaggedArray<T, N> {
    fn from(array: [T; N]) -> Self {
        Self::new(array)
    }
}

impl<T, const N: usize> From<TaggedArray<T, N>> for [T; N] {
    fn from(tagged: TaggedArray<T, N>) -> Self {
        tagged.array
    }
}

impl<T, const A: usize, const B: usize, const C: usize> From<[[[T; C]; B]; A]> for TaggedArray3<T, A, B, C> {
    fn from(array: [[[T; C]; B]; A]) -> Self {
        Self::new(array)
    }
}

impl<T, const A: usize, const B: usize, const C: usize> From<TaggedArray3<T, A, B, C>> for [[[T; C]; B]; A] {
    fn from(tagged: TaggedArray3<T, A, B, C>) -> Self {
        tagged.array
    }
}

#[cfg(feature = "postcard")]
impl<T: postcard::experimental::max_size::MaxSize, const N: usize> postcard::experimental::max_size::MaxSize
    for TaggedArray<T, N>
{
    const POSTCARD_MAX_SIZE: usize = usize::POSTCARD_MAX_SIZE + N * T::POSTCARD_MAX_SIZE;
}

#[cfg(feature = "postcard")]
impl<T: postcard::experimental::max_size::MaxSize, const A: usize, const B: usize, const C: usize>
    postcard::experimental::max_size::MaxSize for TaggedArray3<T, A, B, C>
{
    const POSTCARD_MAX_SIZE: usize = 3 * usize::POSTCARD_MAX_SIZE + A * B * C * T::POSTCARD_MAX_SIZE;
}

impl<T: Serialize, const N: usize> Serialize for TaggedArray<T, N> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serialize_dims_then(&[N], &self.array, serializer)
    }
}

impl<'de, T: Deserialize<'de> + Default, const N: usize> Deserialize<'de> for TaggedArray<T, N> {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut array = core::array::from_fn(|_| T::default());
        let stored = deserialize_tagged(deserializer, |[i], element| set(array.get_mut(i), element))?;
        Ok(Self { array, stored })
    }
}

impl<T: Serialize, const A: usize, const B: usize, const C: usize> Serialize for TaggedArray3<T, A, B, C> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serialize_dims_then(&[A, B, C], self.array.as_flattened().as_flattened(), serializer)
    }
}

impl<'de, T: Deserialize<'de> + Default, const A: usize, const B: usize, const C: usize> Deserialize<'de>
    for TaggedArray3<T, A, B, C>
{
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut array: [[[T; C]; B]; A] =
            core::array::from_fn(|_| core::array::from_fn(|_| core::array::from_fn(|_| T::default())));
        let stored = deserialize_tagged(deserializer, |[i, j, k], element| {
            set(
                array.get_mut(i).and_then(|x| x.get_mut(j)).and_then(|x| x.get_mut(k)),
                element,
            )
        })?;
        Ok(Self { array, stored })
    }
}

/// One tuple of the `dims`, then the `flat` elements in order
fn serialize_dims_then<S: Serializer, T: Serialize>(
    dims: &[usize],
    flat: &[T],
    serializer: S,
) -> Result<S::Ok, S::Error> {
    let mut tuple = serializer.serialize_tuple(dims.len() + flat.len())?;
    for dim in dims {
        tuple.serialize_element(dim)?;
    }
    for element in flat {
        tuple.serialize_element(element)?;
    }
    tuple.end()
}

/// Reads `RANK` dimensions, then the elements of an array of those dimensions in order, passing
/// each with its index to `store` (see [`copy_overlap`]). Returns the dimensions read.
fn deserialize_tagged<'de, T, D, const RANK: usize>(
    deserializer: D,
    store: impl FnMut([usize; RANK], T),
) -> Result<[usize; RANK], D::Error>
where
    T: Deserialize<'de>,
    D: Deserializer<'de>,
{
    // The length is only known once the dimensions are read. postcard ignores it and reads
    // elements as asked, so it doesn't need to be exact.
    deserializer.deserialize_tuple(usize::MAX, Tagged::<T, _, RANK>(store, PhantomData))
}

struct Tagged<T, F, const RANK: usize>(F, PhantomData<T>);

impl<'de, T, F, const RANK: usize> Visitor<'de> for Tagged<T, F, RANK>
where
    T: Deserialize<'de>,
    F: FnMut([usize; RANK], T),
{
    type Value = [usize; RANK];

    fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str("dimensions, then elements")
    }

    fn visit_seq<S: SeqAccess<'de>>(self, mut seq: S) -> Result<Self::Value, S::Error> {
        let mut dims = [0; RANK];
        for dim in &mut dims {
            *dim = next(&mut seq)?;
        }
        copy_overlap(&mut seq, dims, self.0)?;
        Ok(dims)
    }
}

/// Reads the elements of an array of the stored `dims`, in order (the last index fastest), passing
/// each with its index to `store`, which keeps those that are in range of its own array.
fn copy_overlap<'de, T: Deserialize<'de>, S: SeqAccess<'de>, const RANK: usize>(
    seq: &mut S,
    dims: [usize; RANK],
    mut store: impl FnMut([usize; RANK], T),
) -> Result<(), S::Error> {
    if dims.contains(&0) {
        return Ok(());
    }
    let mut index = [0; RANK];
    loop {
        store(index, next(seq)?);
        // advance like an odometer; done once every digit wraps
        let mut d = RANK;
        loop {
            if d == 0 {
                return Ok(());
            }
            d -= 1;
            index[d] += 1;
            if index[d] < dims[d] {
                break;
            }
            index[d] = 0;
        }
    }
}

/// Stores `value` at `dst`, if in range
fn set<T>(dst: Option<&mut T>, value: T) {
    if let Some(dst) = dst {
        *dst = value;
    }
}

fn next<'de, T: Deserialize<'de>, S: SeqAccess<'de>>(seq: &mut S) -> Result<T, S::Error> {
    seq.next_element()?.ok_or_else(|| de::Error::custom("truncated"))
}

#[cfg(all(test, feature = "postcard"))]
mod postcard_tests {
    use super::*;
    use crate::keymap::tests::{assert_resized_from_numbered, numbered, resized};
    use crate::{EncoderMap, Keycode, Keymap};
    use postcard::experimental::max_size::MaxSize;

    type Tagged223 = TaggedArray3<Keycode, 2, 2, 3>;

    #[test]
    fn rank3_round_trip_within_max_size() {
        // largest varint per key; dims are 1 byte each here, so 3 * (5 - 1) bytes unused
        let tagged = Tagged223::new([[[Keycode(0xFFFF); 3]; 2]; 2]);
        let mut buf = [0u8; Tagged223::POSTCARD_MAX_SIZE];
        let used = postcard::to_slice(&tagged, &mut buf).unwrap().len();
        assert_eq!(used, buf.len() - 3 * (usize::POSTCARD_MAX_SIZE - 1));
        assert_eq!(postcard::from_bytes::<Tagged223>(&buf[..used]).unwrap(), tagged);
    }

    #[test]
    fn keymap_decodes_other_dimensions_by_position() {
        let stored = postcard::to_allocvec(&Tagged223::from(numbered::<2, 2, 3>())).unwrap();
        let decode = |bytes: &[u8]| {
            Keymap::<3, 3, 4>::from(postcard::from_bytes::<TaggedArray3<Keycode, 3, 3, 4>>(bytes).unwrap())
        };
        assert_resized_from_numbered(&decode(&stored));
        assert_eq!(
            Keymap::from(postcard::from_bytes::<TaggedArray3<Keycode, 1, 3, 2>>(&stored).unwrap()),
            resized(&numbered::<2, 2, 3>())
        );
        let none = postcard::to_allocvec(&TaggedArray3::from(Keymap::<1, 0, 3>::empty())).unwrap();
        assert_eq!(decode(&none), Keymap::empty());
    }

    #[test]
    fn stored_dims_are_kept() {
        let stored = postcard::to_allocvec(&Tagged223::from(numbered::<2, 2, 3>())).unwrap();
        let tagged = postcard::from_bytes::<TaggedArray3<Keycode, 3, 1, 4>>(&stored).unwrap();
        assert_eq!(tagged.stored_dims(), [2, 2, 3]);
        assert_eq!(Tagged223::new([[[Keycode(1); 3]; 2]; 2]).stored_dims(), [2, 2, 3]);
    }

    #[test]
    fn copy_stored_onto_keeps_unstored_cells() {
        let stored = postcard::to_allocvec(&TaggedArray3::new([[[1u8, 2]]])).unwrap();
        let tagged = postcard::from_bytes::<TaggedArray3<u8, 2, 2, 3>>(&stored).unwrap();
        let mut dst = [[[9u8; 3]; 2]; 2];
        tagged.copy_stored_onto(&mut dst);
        assert_eq!(dst, [[[1, 2, 9], [9; 3]], [[9; 3]; 2]]);

        let tagged = postcard::from_bytes::<TaggedArray<u8, 4>>(&postcard::to_allocvec(&[1u8, 2][..]).unwrap());
        let mut dst = [9u8; 4];
        tagged.unwrap().copy_stored_onto(&mut dst);
        assert_eq!(dst, [1, 2, 9, 9]);
    }

    /// The stored format, byte for byte: settings already in flash must keep decoding. The plain
    /// encoding is the keycodes as postcard varints; tagged is the dimensions, then plain.
    #[test]
    fn format_is_stable() {
        let keymap = Keymap::<1, 1, 2>::new([[[Keycode(0x04), Keycode(0x1234)]]]);
        let plain = [0x04, 0xB4, 0x24];
        let tagged = [1, 1, 2, 0x04, 0xB4, 0x24];
        assert_eq!(postcard::to_allocvec(&keymap).unwrap(), plain);
        assert_eq!(postcard::to_allocvec(&TaggedArray3::from(keymap)).unwrap(), tagged);
        assert_eq!(postcard::from_bytes::<Keymap<1, 1, 2>>(&plain).unwrap(), keymap);
        assert_eq!(
            Keymap::from(postcard::from_bytes::<TaggedArray3<Keycode, 1, 1, 2>>(&tagged).unwrap()),
            keymap
        );

        let encoders = EncoderMap::<1, 1>::new([[[Keycode(0x04), Keycode(0x1234)]]]);
        assert_eq!(postcard::to_allocvec(&encoders).unwrap(), plain);
        assert_eq!(postcard::to_allocvec(&TaggedArray3::from(encoders)).unwrap(), tagged);
        assert_eq!(
            EncoderMap::from(postcard::from_bytes::<TaggedArray3<Keycode, 1, 1, 2>>(&tagged).unwrap()),
            encoders
        );
    }

    #[test]
    fn encoder_map_decodes_other_counts_by_position() {
        let (a, b) = ([Keycode(1), Keycode(2)], [Keycode(3), Keycode(4)]);
        let map = EncoderMap::<1, 2>::new([[a, b]]);
        let stored = postcard::to_allocvec(&TaggedArray3::from(map)).unwrap();
        let (none, trns) = ([Keycode::NO; 2], [Keycode::TRANSPARENT; 2]);
        assert_eq!(
            EncoderMap::from(postcard::from_bytes::<TaggedArray3<Keycode, 1, 1, 2>>(&stored).unwrap()),
            EncoderMap::new([[a]])
        );
        assert_eq!(
            EncoderMap::from(postcard::from_bytes::<TaggedArray3<Keycode, 2, 3, 2>>(&stored).unwrap()),
            EncoderMap::new([[a, b, none], [trns; 3]])
        );
    }

    #[test]
    fn array_round_trip_within_max_size() {
        let array = TaggedArray::new([Some(0xFFFF_FFFFu32), None, Some(7)]);
        let mut buf = [0u8; TaggedArray::<Option<u32>, 3>::POSTCARD_MAX_SIZE];
        let used = postcard::to_slice(&array, &mut buf).unwrap().len();
        assert_eq!(
            postcard::from_bytes::<TaggedArray<Option<u32>, 3>>(&buf[..used]).unwrap(),
            array
        );
    }

    #[test]
    fn array_decodes_other_lengths_by_position() {
        let stored = postcard::to_allocvec(&TaggedArray::new([1u16, 2, 3])).unwrap();
        assert_eq!(
            postcard::from_bytes::<TaggedArray<u16, 2>>(&stored).unwrap().array,
            [1, 2]
        );
        assert_eq!(
            postcard::from_bytes::<TaggedArray<u16, 5>>(&stored).unwrap().array,
            [1, 2, 3, 0, 0]
        );
        assert_eq!(postcard::from_bytes::<TaggedArray<u16, 0>>(&stored).unwrap().array, []);
    }

    /// Byte for byte, and the same as a postcard seq (eg `heapless::Vec`), so either decodes the other
    #[test]
    fn array_format_is_stable() {
        let tagged = [2, 0x04, 0xB4, 0x24];
        assert_eq!(
            postcard::to_allocvec(&TaggedArray::new([0x04u16, 0x1234])).unwrap(),
            tagged
        );
        assert_eq!(postcard::to_allocvec(&[0x04u16, 0x1234][..]).unwrap(), tagged);
        // a 2-byte varint length
        let long: [u8; 200] = core::array::from_fn(|i| i as u8);
        assert_eq!(
            postcard::to_allocvec(&TaggedArray::new(long)).unwrap(),
            postcard::to_allocvec(&long[..]).unwrap()
        );
        assert_eq!(
            postcard::from_bytes::<TaggedArray<u8, 200>>(&postcard::to_allocvec(&long[..]).unwrap())
                .unwrap()
                .array,
            long
        );
        assert_eq!(
            postcard::from_bytes::<TaggedArray<u16, 2>>(&tagged).unwrap().array,
            [0x04, 0x1234]
        );
    }

    #[test]
    fn array_truncated_is_an_error() {
        let tagged = postcard::to_allocvec(&TaggedArray::new([0x1234u16, 0x5678])).unwrap();
        for len in 0..tagged.len() {
            assert!(
                postcard::from_bytes::<TaggedArray<u16, 2>>(&tagged[..len]).is_err(),
                "array {len} bytes"
            );
        }
    }

    #[test]
    fn rank3_truncated_is_an_error() {
        let tagged = postcard::to_allocvec(&Tagged223::from(numbered::<2, 2, 3>())).unwrap();
        for len in 0..tagged.len() {
            assert!(
                postcard::from_bytes::<Tagged223>(&tagged[..len]).is_err(),
                "rank 3 {len} bytes"
            );
        }
    }
}
