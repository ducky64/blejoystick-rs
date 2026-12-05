use core::cell::RefCell;

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::blocking_mutex::Mutex;

use crate::{
    EncoderBackend, EncoderMap, EncoderPos, Error, KeyPos, Keycode, Keymap, KeymapBackend, QmkSettingsBackend,
};

/// A backend shared between the engine (writer, through `&Shared`, which is itself a backend) and
/// other tasks (readers). Every access is one short critical section of `M`.
pub struct Shared<M: RawMutex, T> {
    inner: Mutex<M, RefCell<T>>,
}

pub type SharedKeymap<M, const L: usize, const R: usize, const C: usize> = Shared<M, Keymap<L, R, C>>;
pub type SharedEncoderMap<M, const L: usize, const N: usize> = Shared<M, EncoderMap<L, N>>;

impl<M: RawMutex, T> Shared<M, T> {
    pub const fn new(value: T) -> Self {
        Self {
            inner: Mutex::new(RefCell::new(value)),
        }
    }

    /// Reads under one lock, eg a whole scan's worth of lookups against a consistent state.
    pub fn lock<U>(&self, f: impl FnOnce(&T) -> U) -> U {
        self.inner.lock(|cell| f(&cell.borrow()))
    }

    pub fn lock_mut<U>(&self, f: impl FnOnce(&mut T) -> U) -> U {
        self.inner.lock(|cell| f(&mut cell.borrow_mut()))
    }

    pub fn snapshot(&self) -> T
    where
        T: Copy,
    {
        self.lock(|value| *value)
    }

    pub fn replace(&self, value: T) -> T {
        self.inner.lock(|cell| cell.replace(value))
    }
}

#[cfg(feature = "serde")]
impl<M: RawMutex, T: Copy, E, const A: usize, const B: usize, const C: usize> From<&Shared<M, T>>
    for crate::TaggedArray3<E, A, B, C>
where
    Self: From<T>,
{
    fn from(shared: &Shared<M, T>) -> Self {
        shared.snapshot().into()
    }
}

#[cfg(feature = "serde")]
impl<M: RawMutex, T, E, const A: usize, const B: usize, const C: usize> From<crate::TaggedArray3<E, A, B, C>>
    for Shared<M, T>
where
    T: From<crate::TaggedArray3<E, A, B, C>>,
{
    fn from(tagged: crate::TaggedArray3<E, A, B, C>) -> Self {
        Self::new(tagged.into())
    }
}

#[cfg(all(test, feature = "serde"))]
mod tagged_tests {
    use embassy_sync::blocking_mutex::raw::NoopRawMutex;

    use super::*;
    use crate::TaggedArray3;

    #[test]
    fn round_trips_through_tagged() {
        let keymap = Keymap::<1, 1, 2>::new([[[Keycode(4), Keycode(5)]]]);
        let shared = SharedKeymap::<NoopRawMutex, 1, 1, 2>::new(keymap);
        let tagged = TaggedArray3::from(&shared);
        assert_eq!(tagged.array, [[[Keycode(4), Keycode(5)]]]);
        let back: SharedKeymap<NoopRawMutex, 1, 1, 2> = tagged.into();
        assert_eq!(back.snapshot(), keymap);

        let encoders = SharedEncoderMap::<NoopRawMutex, 1, 1>::new(EncoderMap::empty());
        encoders.replace(TaggedArray3::from(&encoders).into());
        assert_eq!(encoders.snapshot(), EncoderMap::empty());
    }
}

impl<M: RawMutex, T: KeymapBackend> KeymapBackend for &Shared<M, T> {
    const LAYERS: u8 = T::LAYERS;
    const ROWS: u8 = T::ROWS;
    const COLS: u8 = T::COLS;

    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error> {
        self.lock(|t| t.keycode(pos))
    }

    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error> {
        self.lock_mut(|t| t.set_keycode(pos, keycode))
    }
}

impl<M: RawMutex, T: EncoderBackend> EncoderBackend for &Shared<M, T> {
    const LAYERS: u8 = T::LAYERS;
    const COUNT: u8 = T::COUNT;

    fn keycode(&self, pos: EncoderPos) -> Result<Keycode, Error> {
        self.lock(|t| t.keycode(pos))
    }

    fn set_keycode(&mut self, pos: EncoderPos, keycode: Keycode) -> Result<(), Error> {
        self.lock_mut(|t| t.set_keycode(pos, keycode))
    }
}

impl<M: RawMutex, T: QmkSettingsBackend> QmkSettingsBackend for &Shared<M, T> {
    fn next_above(&mut self, qsid: u16) -> Option<u16> {
        self.lock_mut(|t| t.next_above(qsid))
    }

    fn get(&mut self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        self.lock_mut(|t| t.get(qsid, value))
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        self.lock_mut(|t| t.set(qsid, value))
    }

    fn reset(&mut self) {
        self.lock_mut(|t| t.reset())
    }
}
