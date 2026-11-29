//! Layer state, for the timing-free layer keys: `MO`, `TG`, `TO`, `DF` and `OSL`. Other layer keys
//! act as plain keys.
//!
//! [`LayerState`] is the state alone: which layers are active, and what each held key resolved to.
//! [`LayerState::resolver`] binds it to a keymap as a [`Resolver`], which drives it: time passing,
//! and key presses and releases. The keymap is then looked up (or locked) once per batch of
//! updates, not passed to every call.

use core::marker::PhantomData;

use via_device::{Keycode, LayerAction};

/// A key,eg a matrix position or encoder index. typically as the device addresses its keymap.
pub trait LayerKey: Copy {
    /// The key's slot in the layer engine, distinct for each key and below its `KEYS`
    fn key_id(self) -> KeyId;
}

/// A key's slot in the layer engine, where its held keycode is kept
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct KeyId(pub u8);

impl KeyId {
    const fn index(self) -> usize {
        self.0 as usize
    }
}

/// The most layers the bitmask holds: QMK's layer keycodes address 32
pub const MAX_LAYERS: usize = 32;

/// A one-shot layer (`OSL`), active until the next key after it is released
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct OneShot {
    layer: u8,
    /// the OSL key is still held: it then acts as `MO` for the keys pressed meanwhile
    held: bool,
    /// a key was pressed on it, so it ends once that key, and the OSL key, are released
    used: bool,
    /// time since the OSL key was released, while unused, for the timeout
    idle_ms: u64,
}

/// Tracks active layer state given held keys.
///
/// A key keeps the keycode it resolved to on press until it is released, as QMK's source layer
/// cache does: a layer change while it is held doesn't change what it does, or what its release
/// does.
///
/// Note: making `KEYS` a constant on [`LayerKey`] requires unstable `generic_const_exprs`.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LayerState<K, const KEYS: usize, const LAYERS: usize> {
    default: u8,
    /// layer bitmask, besides the default layer
    active: u32,
    oneshot: Option<OneShot>,
    held: [Option<Keycode>; KEYS],
    key: PhantomData<fn(K)>,
}

impl<K: LayerKey, const KEYS: usize, const LAYERS: usize> Default for LayerState<K, KEYS, LAYERS> {
    fn default() -> Self {
        Self::new()
    }
}

/// The layer action of `keycode`, if it is one of the supported ones
fn action(keycode: Keycode) -> Option<LayerAction> {
    use LayerAction::*;
    LayerAction::try_from(keycode).ok().filter(|a| {
        matches!(
            a,
            Momentary(_) | Toggle(_) | To(_) | Default(_) | OneShot(_)
        )
    })
}

const fn bit(layer: u8) -> u32 {
    1u32 << (layer & 0x1F)
}

impl<K: LayerKey, const KEYS: usize, const LAYERS: usize> LayerState<K, KEYS, LAYERS> {
    pub const fn new() -> Self {
        const {
            assert!(LAYERS >= 1 && LAYERS <= MAX_LAYERS, "1 to 32 layers");
            assert!(KEYS <= u8::MAX as usize + 1, "KeyId is a u8");
        }
        Self {
            default: 0,
            active: 0,
            oneshot: None,
            held: [None; KEYS],
            key: PhantomData,
        }
    }

    /// Bitmask of the active layers, including the default and one-shot layers
    pub fn state(&self) -> u32 {
        self.active | bit(self.default) | self.oneshot.map_or(0, |o| bit(o.layer))
    }

    pub fn default_layer(&self) -> u8 {
        self.default
    }

    /// The keycode `key` is held with, if it is
    pub fn held(&self, key: K) -> Option<Keycode> {
        self.held.get(key.key_id().index()).copied().flatten()
    }

    /// Binds the state to a keymap: `lookup(key, layer)` gives `key`'s keycode on `layer`, `None`
    /// counting as `KC_TRNS`. It is only called for layers `0..LAYERS`.
    pub fn resolver<F>(&mut self, lookup: F) -> Resolver<'_, K, KEYS, LAYERS, F>
    where
        F: Fn(K, u8) -> Option<Keycode>,
    {
        Resolver {
            state: self,
            lookup,
        }
    }
}

/// A [`LayerState`] bound to a keymap, which drives it
pub struct Resolver<'a, K, const KEYS: usize, const LAYERS: usize, F> {
    state: &'a mut LayerState<K, KEYS, LAYERS>,
    lookup: F,
}

impl<K: LayerKey, const KEYS: usize, const LAYERS: usize, F> Resolver<'_, K, KEYS, LAYERS, F>
where
    F: Fn(K, u8) -> Option<Keycode>,
{
    pub fn state(&self) -> &LayerState<K, KEYS, LAYERS> {
        self.state
    }

    /// Lets `dt_ms` pass: ends a one-shot layer left unused for `oneshot_timeout_ms` after its
    /// release (0 is no timeout). Call it before the updates for this time, so they see the
    /// one-shot layer only if it was still on.
    pub fn advance(&mut self, dt_ms: u64, oneshot_timeout_ms: u16) {
        if let Some(o) = &mut self.state.oneshot {
            if !o.held && !o.used {
                o.idle_ms = o.idle_ms.saturating_add(dt_ms);
                if oneshot_timeout_ms != 0 && o.idle_ms >= u64::from(oneshot_timeout_ms) {
                    self.state.oneshot = None;
                }
            }
        }
    }

    /// Updates `key`'s state: a press resolves it and applies its layer action, a release applies
    /// the release of what it was pressed as. Repeated states and unknown keys do nothing.
    pub fn update(&mut self, key: K, pressed: bool) {
        let id = key.key_id().index();
        let Some(&held) = self.state.held.get(id) else {
            return;
        };
        match (pressed, held) {
            (true, None) => {
                let keycode = self.resolve(key);
                self.state.held[id] = Some(keycode);
                self.press(keycode);
            }
            (false, Some(keycode)) => {
                self.state.held[id] = None;
                self.release(keycode);
            }
            _ => {}
        }
    }

    /// The keycode `key` resolves to now, as QMK's `layer_switch_get_layer`: that of the highest
    /// active layer where it is not `KC_TRNS`, else `KC_NO`
    fn resolve(&self, key: K) -> Keycode {
        let state = self.state.state();
        (0..LAYERS as u8)
            .rev()
            .filter(|&layer| state & bit(layer) != 0)
            .filter_map(|layer| (self.lookup)(key, layer))
            .find(|&keycode| keycode != Keycode::TRANSPARENT)
            .unwrap_or(Keycode::NO)
    }

    fn press(&mut self, keycode: Keycode) {
        let state = &mut *self.state;
        match action(keycode) {
            // as in RMK, actions on layers past the last are ignored; QMK would turn them on and
            // resolve every key to KC_NO there
            Some(
                LayerAction::Momentary(l)
                | LayerAction::Toggle(l)
                | LayerAction::To(l)
                | LayerAction::Default(l)
                | LayerAction::OneShot(l),
            ) if usize::from(l) >= LAYERS => {}
            Some(LayerAction::Momentary(layer)) => state.active |= bit(layer),
            Some(LayerAction::Toggle(layer)) => state.active ^= bit(layer),
            Some(LayerAction::To(layer)) => {
                state.active = bit(layer);
                state.oneshot = None;
            }
            Some(LayerAction::Default(layer)) => state.default = layer,
            Some(LayerAction::OneShot(layer)) => {
                state.oneshot = Some(OneShot {
                    layer,
                    held: true,
                    used: false,
                    idle_ms: 0,
                })
            }
            Some(_) => {}
            None if keycode != Keycode::NO => {
                if let Some(o) = &mut state.oneshot {
                    o.used = true;
                }
            }
            None => {}
        }
    }

    fn release(&mut self, keycode: Keycode) {
        match action(keycode) {
            Some(LayerAction::Momentary(layer)) => self.state.active &= !bit(layer),
            Some(LayerAction::OneShot(layer)) => {
                if let Some(o) = &mut self.state.oneshot {
                    if o.layer == layer {
                        o.held = false;
                        o.idle_ms = 0;
                    }
                }
                self.end_used_oneshot();
            }
            Some(_) => {}
            None => self.end_used_oneshot(),
        }
    }

    /// Ends the one-shot layer once it was used and neither the OSL key nor a key pressed on it is
    /// still held
    fn end_used_oneshot(&mut self) {
        let state = &mut *self.state;
        if let Some(o) = state.oneshot {
            let pressed_on_it = state
                .held
                .iter()
                .flatten()
                .any(|k| action(*k).is_none() && *k != Keycode::NO);
            if o.used && !o.held && !pressed_on_it {
                state.oneshot = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: Keycode = Keycode(0x04);
    const B: Keycode = Keycode(0x05);
    const C: Keycode = Keycode(0x06);
    const TRNS: Keycode = Keycode::TRANSPARENT;
    const fn to(l: u16) -> Keycode {
        Keycode(0x5200 + l)
    }
    const fn mo(l: u16) -> Keycode {
        Keycode(0x5220 + l)
    }
    const fn df(l: u16) -> Keycode {
        Keycode(0x5240 + l)
    }
    const fn tg(l: u16) -> Keycode {
        Keycode(0x5260 + l)
    }
    const fn osl(l: u16) -> Keycode {
        Keycode(0x5280 + l)
    }

    /// A device's key: the keymap column
    #[derive(Clone, Copy)]
    struct Key(u8);

    impl LayerKey for Key {
        fn key_id(self) -> KeyId {
            KeyId(self.0)
        }
    }

    /// keymap[layer][key], 3 keys on 3 layers
    struct Fixture {
        keymap: [[Keycode; 3]; 3],
        layers: LayerState<Key, 3, 3>,
    }

    impl Fixture {
        fn new(keymap: [[Keycode; 3]; 3]) -> Self {
            Self {
                keymap,
                layers: LayerState::new(),
            }
        }

        fn resolver(&mut self) -> Resolver<'_, Key, 3, 3, impl Fn(Key, u8) -> Option<Keycode>> {
            let keymap = self.keymap;
            self.layers.resolver(move |key: Key, layer| {
                keymap
                    .get(layer as usize)
                    .and_then(|l| l.get(usize::from(key.0)).copied())
            })
        }

        fn set(&mut self, key: u8, pressed: bool) {
            let mut layers = self.resolver();
            layers.advance(10, 0);
            layers.update(Key(key), pressed);
        }

        fn advance(&mut self, dt_ms: u64, oneshot_timeout_ms: u16) {
            self.resolver().advance(dt_ms, oneshot_timeout_ms);
        }

        fn held(&self, key: u8) -> Option<Keycode> {
            self.layers.held(Key(key))
        }

        fn tap(&mut self, key: u8) -> Keycode {
            self.set(key, true);
            let keycode = self.held(key).unwrap();
            self.set(key, false);
            keycode
        }
    }

    #[test]
    fn momentary_and_transparency() {
        let mut f = Fixture::new([[mo(1), A, B], [TRNS, C, TRNS], [A; 3]]);
        assert_eq!(f.tap(1), A);
        f.set(0, true);
        assert_eq!(f.layers.state(), 0b011);
        assert_eq!(f.tap(1), C);
        assert_eq!(f.tap(2), B); // falls through to layer 0
        f.set(0, false);
        assert_eq!(f.layers.state(), 0b001);
        assert_eq!(f.tap(1), A);
    }

    #[test]
    fn highest_active_layer_wins() {
        let mut f = Fixture::new([[mo(1), mo(2), A], [TRNS, TRNS, B], [TRNS, TRNS, C]]);
        f.set(1, true);
        f.set(0, true); // layer 1 turned on after layer 2: still lower
        assert_eq!(f.tap(2), C);
        f.set(1, false);
        assert_eq!(f.tap(2), B);
    }

    #[test]
    fn held_key_keeps_its_keycode_across_layer_changes() {
        let mut f = Fixture::new([[mo(1), A, B], [TRNS, C, TRNS], [A; 3]]);
        f.set(0, true);
        f.set(1, true);
        assert_eq!(f.held(1), Some(C));
        f.set(0, false);
        assert_eq!(f.held(1), Some(C));
        f.set(1, false);
        assert_eq!(f.held(1), None);

        // the MO key itself is released as MO even if its layer-0 keycode changed meanwhile
        f.set(0, true);
        f.keymap[0][0] = A;
        f.set(0, false);
        assert_eq!(f.layers.state(), 0b001);
    }

    #[test]
    fn toggle_to_and_default() {
        let mut f = Fixture::new([[tg(1), A, df(2)], [to(2), B, TRNS], [to(0), C, df(0)]]);
        f.tap(0);
        assert_eq!(f.layers.state(), 0b011);
        assert_eq!(f.tap(1), B);
        f.tap(0); // TO(2) on layer 1
        assert_eq!(f.layers.state(), 0b101);
        assert_eq!(f.tap(1), C);
        f.tap(0); // TO(0)
        assert_eq!(f.layers.state(), 0b001);
        f.tap(2); // DF(2)
        assert_eq!(f.layers.default_layer(), 2);
        assert_eq!(f.layers.state(), 0b101); // as in QMK, TO(0) left layer 0 on, besides the default
        assert_eq!(f.tap(1), C);
        f.tap(2); // DF(0)
        assert_eq!(f.tap(1), A);
    }

    #[test]
    fn oneshot_applies_to_the_next_key() {
        let mut f = Fixture::new([[osl(1), A, B], [TRNS, C, TRNS], [A; 3]]);
        f.tap(0);
        assert_eq!(f.layers.state(), 0b011);
        f.set(1, true);
        assert_eq!(f.held(1), Some(C));
        assert_eq!(f.layers.state(), 0b011); // still on while the key is held
        f.set(1, false);
        assert_eq!(f.layers.state(), 0b001);
        assert_eq!(f.tap(1), A);
    }

    #[test]
    fn oneshot_held_acts_as_momentary() {
        let mut f = Fixture::new([[osl(1), A, B], [TRNS, C, TRNS], [A; 3]]);
        f.set(0, true);
        assert_eq!(f.tap(1), C);
        assert_eq!(f.tap(1), C);
        f.set(0, false);
        assert_eq!(f.layers.state(), 0b001);
    }

    #[test]
    fn oneshot_times_out() {
        let mut f = Fixture::new([[osl(1), A, B], [TRNS, C, TRNS], [A; 3]]);
        f.tap(0);
        f.advance(99, 100);
        assert_eq!(f.layers.state(), 0b011);
        f.advance(1, 100);
        assert_eq!(f.layers.state(), 0b001);

        f.tap(0);
        f.advance(u64::MAX, 0); // no timeout
        assert_eq!(f.layers.state(), 0b011);
    }

    #[test]
    fn layers_past_the_last_and_trns_everywhere() {
        let mut f = Fixture::new([[mo(5), TRNS, A], [TRNS; 3], [TRNS; 3]]);
        f.set(0, true); // layer 5 doesn't exist: ignored
        assert_eq!(f.layers.state(), 0b001);
        assert_eq!(f.tap(2), A);
        assert_eq!(f.tap(1), Keycode::NO);
        f.set(0, false);
        assert_eq!(f.layers.state(), 0b001);
    }

    #[test]
    fn repeated_states_and_unknown_keys_do_nothing() {
        let mut f = Fixture::new([[tg(1), A, B], [TRNS; 3], [TRNS; 3]]);
        f.set(0, true);
        f.set(0, true);
        assert_eq!(f.layers.state(), 0b011);
        f.set(0, false);
        f.set(0, false);
        assert_eq!(f.layers.state(), 0b011);
        f.layers.resolver(|_, _| Some(tg(1))).update(Key(7), true);
        assert_eq!(f.layers.state(), 0b011);
    }
}
