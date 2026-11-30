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
