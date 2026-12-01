//! 3-dimensional arrays `[[[T; C]; B]; A]`, the storage of [`crate::Keymap`] and
//! [`crate::EncoderMap`]: copying between dimensions.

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
