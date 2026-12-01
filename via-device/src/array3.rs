//! 3-dimensional arrays `[[[T; C]; B]; A]`, the storage of [`crate::Keymap`] and
//! [`crate::EncoderMap`]: copying between dimensions, and serde.
//!
//! Serde, as one tuple:
//! - [`plain`]: the elements in order. Decoding expects exactly the array's dimensions.
//! - tagged ([`crate::Resizable`]): the dimensions as 3 `u8`s, then the elements in order.
//!   Decoding accepts any stored dimensions, as [`copy_overlap`].

/// Copies the positions `dst` and `src` have in common; the rest of `dst` is unchanged
pub(crate) fn copy_overlap<
    T: Copy,
    const A: usize,
    const B: usize,
    const C: usize,
    const A2: usize,
    const B2: usize,
    const C2: usize,
>(
    dst: &mut [[[T; C]; B]; A],
    src: &[[[T; C2]; B2]; A2],
) {
    for (dst, src) in dst.iter_mut().zip(src) {
        for (dst, src) in dst.iter_mut().zip(src) {
            for (dst, src) in dst.iter_mut().zip(src) {
                *dst = *src;
            }
        }
    }
}

#[cfg(feature = "serde")]
pub(crate) use self::serde_impl::*;

#[cfg(feature = "serde")]
mod serde_impl {
    use core::fmt;
    use core::marker::PhantomData;

    use serde::de::{self, Deserialize, Deserializer, SeqAccess, Visitor};
    use serde::ser::{Serialize, SerializeTuple, Serializer};

    /// For `#[serde(with = "array3::plain")]`
    pub(crate) mod plain {
        use super::*;

        pub(crate) fn serialize<S: Serializer, T: Serialize, const A: usize, const B: usize, const C: usize>(
            array: &[[[T; C]; B]; A],
            serializer: S,
        ) -> Result<S::Ok, S::Error> {
            let flat = array.as_flattened().as_flattened();
            let mut tuple = serializer.serialize_tuple(flat.len())?;
            for element in flat {
                tuple.serialize_element(element)?;
            }
            tuple.end()
        }

        pub(crate) fn deserialize<
            'de,
            D: Deserializer<'de>,
            T: Deserialize<'de> + Copy + Default,
            const A: usize,
            const B: usize,
            const C: usize,
        >(
            deserializer: D,
        ) -> Result<[[[T; C]; B]; A], D::Error> {
            let mut array = [[[T::default(); C]; B]; A];
            let flat = array.as_flattened_mut().as_flattened_mut();
            deserializer.deserialize_tuple(flat.len(), Plain(flat, PhantomData))?;
            Ok(array)
        }
    }

    /// Dimensions must each be at most 255, which the map types check on construction
    pub(crate) fn serialize_tagged<S: Serializer, T: Serialize, const A: usize, const B: usize, const C: usize>(
        array: &[[[T; C]; B]; A],
        serializer: S,
    ) -> Result<S::Ok, S::Error> {
        let flat = array.as_flattened().as_flattened();
        let mut tuple = serializer.serialize_tuple(3 + flat.len())?;
        for dim in [A, B, C] {
            tuple.serialize_element(&(dim as u8))?;
        }
        for element in flat {
            tuple.serialize_element(element)?;
        }
        tuple.end()
    }

    /// Positions not stored keep their value in `array`
    pub(crate) fn deserialize_tagged<
        'de,
        D: Deserializer<'de>,
        T: Deserialize<'de>,
        const A: usize,
        const B: usize,
        const C: usize,
    >(
        array: &mut [[[T; C]; B]; A],
        deserializer: D,
    ) -> Result<(), D::Error> {
        // The length is only known once the dimensions are read. postcard ignores it and reads
        // elements as asked, so it doesn't need to be exact.
        deserializer.deserialize_tuple(usize::MAX, Tagged(array, PhantomData))
    }

    struct Plain<'a, 'de, T>(&'a mut [T], PhantomData<&'de ()>);

    impl<'de, T: Deserialize<'de>> Visitor<'de> for Plain<'_, 'de, T> {
        type Value = ();

        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            write!(f, "{} elements", self.0.len())
        }

        fn visit_seq<S: SeqAccess<'de>>(self, mut seq: S) -> Result<(), S::Error> {
            for element in self.0.iter_mut() {
                *element = next(&mut seq)?;
            }
            Ok(())
        }
    }

    struct Tagged<'a, 'de, T, const A: usize, const B: usize, const C: usize>(
        &'a mut [[[T; C]; B]; A],
        PhantomData<&'de ()>,
    );

    impl<'de, T: Deserialize<'de>, const A: usize, const B: usize, const C: usize> Visitor<'de>
        for Tagged<'_, 'de, T, A, B, C>
    {
        type Value = ();

        fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
            f.write_str("dimensions, then elements")
        }

        fn visit_seq<S: SeqAccess<'de>>(self, mut seq: S) -> Result<(), S::Error> {
            let [a, b, c]: [u8; 3] = [next(&mut seq)?, next(&mut seq)?, next(&mut seq)?];
            for i in 0..a as usize {
                for j in 0..b as usize {
                    for k in 0..c as usize {
                        let element: T = next(&mut seq)?;
                        if let Some(dst) = self.0.get_mut(i).and_then(|x| x.get_mut(j)).and_then(|x| x.get_mut(k)) {
                            *dst = element;
                        }
                    }
                }
            }
            Ok(())
        }
    }

    fn next<'de, T: Deserialize<'de>, S: SeqAccess<'de>>(seq: &mut S) -> Result<T, S::Error> {
        seq.next_element()?.ok_or_else(|| de::Error::custom("truncated"))
    }
}
