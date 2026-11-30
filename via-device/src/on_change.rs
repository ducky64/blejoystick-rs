use crate::{
    EncoderBackend, EncoderPos, Error, KeyPos, Keycode, KeymapBackend, QmkSettingsBackend, QmkSettingsChange,
};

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

impl<B: QmkSettingsBackend, F: FnMut(QmkSettingsChange)> QmkSettingsBackend for OnChange<B, F> {
    fn next_above(&mut self, qsid: u16) -> Option<u16> {
        self.backend.next_above(qsid)
    }

    fn get(&mut self, qsid: u16, value: &mut [u8]) -> Result<(), Error> {
        self.backend.get(qsid, value)
    }

    fn set(&mut self, qsid: u16, value: &[u8]) -> Result<(), Error> {
        self.backend.set(qsid, value)?;
        (self.on_change)(QmkSettingsChange::Set(qsid));
        Ok(())
    }

    fn reset(&mut self) {
        self.backend.reset();
        (self.on_change)(QmkSettingsChange::Reset);
    }
}
