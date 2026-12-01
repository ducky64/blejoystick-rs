/// A [`crate::Keymap`] or [`crate::EncoderMap`] serialized with its dimensions, so it decodes one
/// of any dimensions, as `copy_overlap_from` onto `empty()`: each keycode keeps its position, those
/// out of range are dropped, and positions not stored are as in `empty()`. The dimensions cost
/// 3 bytes.
///
/// Use it to persist a map whose dimensions may change between firmware versions without a format
/// version bump. It's plain data: convert to and from the map with `From` / `.0`.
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

/// The dimensions (3 bytes), then the plain encoding
#[cfg(feature = "postcard")]
impl<T: postcard::experimental::max_size::MaxSize> postcard::experimental::max_size::MaxSize for Resizable<T>
where
    Self: serde::Serialize,
{
    const POSTCARD_MAX_SIZE: usize = 3 + T::POSTCARD_MAX_SIZE;
}
