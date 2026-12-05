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
    array: [T; N],
    stored: [usize; 1],
}

/// `[[[T; C]; B]; A]` serialized as its dimensions `A`, `B`, `C`, then its elements..
///
/// Deserializes from bytes serialized with a different length.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TaggedArray3<T, const A: usize, const B: usize, const C: usize> {
    array: [[[T; C]; B]; A],
    stored: [usize; 3],
}

impl<T, const N: usize> TaggedArray<T, N> {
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
        Self { array, stored: [N] }
    }
}

impl<T, const A: usize, const B: usize, const C: usize> From<[[[T; C]; B]; A]> for TaggedArray3<T, A, B, C> {
    fn from(array: [[[T; C]; B]; A]) -> Self {
        Self {
            array,
            stored: [A, B, C],
        }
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
        let stored = deserialize_tagged(deserializer, |[i], element| {
            if i < N {
                array[i] = element;
            }
        })?;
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
            if i < A && j < B && k < C {
                array[i][j][k] = element;
            }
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
/// each with its index to `store`, which keeps those in range of its own array. Returns the
/// dimensions read.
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

    fn visit_seq<S: SeqAccess<'de>>(mut self, mut seq: S) -> Result<Self::Value, S::Error> {
        let mut dims = [0; RANK];
        for dim in &mut dims {
            *dim = next(&mut seq)?;
        }
        // 0 if any dimension is 0. No array that serializes overflows it, so overflow is corrupt input.
        let count = dims.iter().try_fold(1usize, |n, &d| n.checked_mul(d));
        let count = count.ok_or_else(|| de::Error::custom("too many elements"))?;
        // the elements in order: advance the index like an odometer, the last index fastest
        let mut index = [0; RANK];
        for _ in 0..count {
            (self.0)(index, next(&mut seq)?);
            for d in (0..RANK).rev() {
                index[d] += 1;
                if index[d] < dims[d] {
                    break;
                }
                index[d] = 0;
            }
        }
        Ok(dims)
    }
}

fn next<'de, T: Deserialize<'de>, S: SeqAccess<'de>>(seq: &mut S) -> Result<T, S::Error> {
    seq.next_element()?.ok_or_else(|| de::Error::custom("truncated"))
}

#[cfg(all(test, feature = "postcard"))]
mod postcard_tests {
    use super::*;
    use postcard::experimental::max_size::MaxSize;
    use postcard::{from_bytes, to_allocvec, to_slice};

    /// Element left in place by `copy_stored_onto`
    const UNSTORED: u8 = 0xFF;

    /// `[1, 2, ..]`
    fn numbered<const N: usize>() -> [u8; N] {
        core::array::from_fn(|i| i as u8 + 1)
    }

    /// `[[[1, 2, 3], [4, 5, 6]], [[7, 8, 9], [10, 11, 12]]]` for 2, 2, 3
    fn numbered3<const A: usize, const B: usize, const C: usize>() -> [[[u8; C]; B]; A] {
        core::array::from_fn(|i| core::array::from_fn(|j| core::array::from_fn(|k| ((i * B + j) * C + k) as u8 + 1)))
    }

    fn decode<const N: usize>(bytes: &[u8]) -> [u8; N] {
        let mut array = [UNSTORED; N];
        from_bytes::<TaggedArray<u8, N>>(bytes)
            .unwrap()
            .copy_stored_onto(&mut array);
        array
    }

    fn decode3<const A: usize, const B: usize, const C: usize>(bytes: &[u8]) -> [[[u8; C]; B]; A] {
        let mut array = [[[UNSTORED; C]; B]; A];
        from_bytes::<TaggedArray3<u8, A, B, C>>(bytes)
            .unwrap()
            .copy_stored_onto(&mut array);
        array
    }

    /// Test aagainst golden bytevector for stability
    #[test]
    fn format_is_stable() {
        let bytes = [2, 4, 5];
        assert_eq!(to_allocvec(&TaggedArray::from([4u8, 5])).unwrap(), bytes);
        assert_eq!(decode::<2>(&bytes), [4, 5]);
    }

    /// Test aagainst golden bytevector for stability
    #[test]
    fn format3_is_stable() {
        let bytes = [1, 2, 3, 1, 2, 3, 4, 5, 6];
        assert_eq!(to_allocvec(&TaggedArray3::from(numbered3::<1, 2, 3>())).unwrap(), bytes);
        assert_eq!(decode3::<1, 2, 3>(&bytes), numbered3());
    }

    #[test]
    fn round_trip_within_max_size() {
        let mut buf = [0u8; TaggedArray::<u8, 3>::POSTCARD_MAX_SIZE];
        let tagged = TaggedArray::from([u8::MAX; 3]);
        let used = to_slice(&tagged, &mut buf).unwrap().len();
        assert_eq!(from_bytes::<TaggedArray<u8, 3>>(&buf[..used]).unwrap(), tagged);

        let mut buf = [0u8; TaggedArray3::<u8, 2, 2, 3>::POSTCARD_MAX_SIZE];
        let tagged = TaggedArray3::from([[[u8::MAX; 3]; 2]; 2]);
        let used = to_slice(&tagged, &mut buf).unwrap().len();
        assert_eq!(from_bytes::<TaggedArray3<u8, 2, 2, 3>>(&buf[..used]).unwrap(), tagged);
    }

    #[test]
    fn decodes_other_lengths_by_position() {
        let stored = to_allocvec(&TaggedArray::from(numbered::<3>())).unwrap();
        assert_eq!(decode::<2>(&stored), [1, 2]); // shrunk: out of range dropped
        assert_eq!(decode::<5>(&stored), [1, 2, 3, UNSTORED, UNSTORED]); // grown: unstored untouched
        assert_eq!(decode::<0>(&stored), []);
        assert_eq!(
            decode::<2>(&to_allocvec(&TaggedArray::<u8, 0>::from([])).unwrap()),
            [UNSTORED; 2]
        );
    }

    #[test]
    fn decodes_other_dimensions_by_position() {
        const X: u8 = UNSTORED;
        let stored = to_allocvec(&TaggedArray3::from(numbered3::<2, 2, 3>())).unwrap();
        assert_eq!(decode3::<2, 2, 3>(&stored), numbered3());
        assert_eq!(decode3::<1, 1, 2>(&stored), [[[1, 2]]]); // shrunk
        assert_eq!(
            decode3::<3, 2, 4>(&stored), // grown
            [
                [[1, 2, 3, X], [4, 5, 6, X]],
                [[7, 8, 9, X], [10, 11, 12, X]],
                [[X; 4]; 2]
            ]
        );
        assert_eq!(
            decode3::<1, 3, 2>(&stored), // mixed
            [[[1, 2], [4, 5], [X, X]]]
        );
    }

    /// Any 0 dimension: no elements, whatever the others
    #[test]
    fn decodes_zero_dimensions() {
        let stored = to_allocvec(&TaggedArray3::<u8, 1, 0, 3>::from([[]])).unwrap();
        assert_eq!(stored, [1, 0, 3]);
        assert_eq!(decode3::<2, 2, 2>(&stored), [[[UNSTORED; 2]; 2]; 2]);
        assert_eq!(decode3::<2, 2, 2>(&[0, 0xC8, 0x01, 1]), [[[UNSTORED; 2]; 2]; 2]);
        // 0, 200, 1
    }

    #[test]
    fn stored_dims_are_kept() {
        let stored = to_allocvec(&TaggedArray3::from(numbered3::<2, 2, 3>())).unwrap();
        assert_eq!(
            from_bytes::<TaggedArray3<u8, 3, 1, 4>>(&stored).unwrap().stored,
            [2, 2, 3]
        );
        assert_eq!(TaggedArray3::from(numbered3::<2, 2, 3>()).stored, [2, 2, 3]);
        let stored = to_allocvec(&TaggedArray::from(numbered::<3>())).unwrap();
        assert_eq!(from_bytes::<TaggedArray<u8, 5>>(&stored).unwrap().stored, [3]);
    }

    #[test]
    fn truncated_is_an_error() {
        let stored = to_allocvec(&TaggedArray::from(numbered::<3>())).unwrap();
        for len in 0..stored.len() {
            assert!(from_bytes::<TaggedArray<u8, 3>>(&stored[..len]).is_err(), "{len} bytes");
        }
        let stored = to_allocvec(&TaggedArray3::from(numbered3::<2, 2, 3>())).unwrap();
        for len in 0..stored.len() {
            assert!(
                from_bytes::<TaggedArray3<u8, 2, 2, 3>>(&stored[..len]).is_err(),
                "rank 3 {len} bytes"
            );
        }
    }

    #[test]
    fn overflowing_dimensions_are_an_error() {
        let max = to_allocvec(&usize::MAX).unwrap();
        let bytes = [&max[..], &[2], &[1]].concat();
        assert!(from_bytes::<TaggedArray3<u8, 1, 1, 1>>(&bytes).is_err());
    }
}
