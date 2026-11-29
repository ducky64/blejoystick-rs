use crate::{EncoderBackend, EncoderPos, Error, KeyPos, Keycode, KeymapBackend};

/// Wraps a backend to call `on_change` after each successful write from the host, eg to schedule
/// saving it.
pub struct OnChange<B, F> {
    backend: B,
    on_change: F,
}

impl<B, F> OnChange<B, F> {
    pub const fn new(backend: B, on_change: F) -> Self {
        Self { backend, on_change }
    }

    pub fn backend(&self) -> &B {
        &self.backend
    }

    pub fn backend_mut(&mut self) -> &mut B {
        &mut self.backend
    }
}

impl<B: KeymapBackend, F: FnMut(KeyPos)> KeymapBackend for OnChange<B, F> {
    const LAYERS: u8 = B::LAYERS;
    const ROWS: u8 = B::ROWS;
    const COLS: u8 = B::COLS;

    fn keycode(&self, pos: KeyPos) -> Result<Keycode, Error> {
        self.backend.keycode(pos)
    }

    fn set_keycode(&mut self, pos: KeyPos, keycode: Keycode) -> Result<(), Error> {
        self.backend.set_keycode(pos, keycode)?;
        (self.on_change)(pos);
        Ok(())
    }
}

impl<B: EncoderBackend, F: FnMut(EncoderPos)> EncoderBackend for OnChange<B, F> {
    const LAYERS: u8 = B::LAYERS;
    const COUNT: u8 = B::COUNT;

    fn keycode(&self, pos: EncoderPos) -> Result<Keycode, Error> {
        self.backend.keycode(pos)
    }

    fn set_keycode(&mut self, pos: EncoderPos, keycode: Keycode) -> Result<(), Error> {
        self.backend.set_keycode(pos, keycode)?;
        (self.on_change)(pos);
        Ok(())
    }
}
