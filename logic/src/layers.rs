//! Layer state, for the timing-free layer keys: `MO`, `TG`, `TO`, `DF` and `OSL`. Other layer keys
//! act as plain keys.
//!
//! [`LayerState`] is the state alone: which layers are active, and what each held key resolved to.
//! [`LayerState::resolver`] binds it to a keymap as a [`Resolver`], which drives it: time passing,
//! and key presses and releases. The keymap is then looked up (or locked) once per batch of
//! updates, not passed to every call.

use core::marker::PhantomData;

use via_device::{KeyAction, Keycode, LayerAction};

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

/// A one-shot layer (`OSL`): on for the next key pressed after it, as QMK's
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct OneShot {
    layer: u8,
    phase: OneShotPhase,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum OneShotPhase {
    /// The OSL key is held: the layer acts as `MO`. `used`: a key was pressed on it, so the layer
    /// ends with the OSL key's release, else it waits for the next key.
    Held { used: bool },
    /// Released unused, waiting for the next key until `expires_ms` (`None`: no timeout)
    Waiting { expires_ms: Option<u64> },
}

impl OneShot {
    /// The OSL key for `layer` was pressed
    fn new(layer: u8) -> Self {
        Self {
            layer,
            phase: OneShotPhase::Held { used: false },
        }
    }

    /// After another key is pressed as `keycode`, `None` if that ends the layer, or the updated OneShot.
    fn after_press(self, keycode: Keycode) -> Option<Self> {
        let modifier = (0xE0..=0xE7).contains(&keycode.0);
        if keycode == Keycode::NO || modifier || layer_action(keycode).is_some() {
            return Some(self);
        }
        match self.phase {
            OneShotPhase::Held { .. } => Some(Self {
                phase: OneShotPhase::Held { used: true },
                ..self
            }),
            OneShotPhase::Waiting { .. } => return None,
        }
    }

    /// After the OSL key for `layer` is released, `None` if that ends the layer, or the updated OneShot.
    fn after_release(self, layer: u8, expires_ms: Option<u64>) -> Option<Self> {
        if layer != self.layer {
            return Some(self);
        }
        match self.phase {
            OneShotPhase::Held { used: true } => None,
            OneShotPhase::Held { used: false } => Some(Self {
                phase: OneShotPhase::Waiting { expires_ms },
                ..self
            }),
            OneShotPhase::Waiting { .. } => Some(self),
        }
    }

    fn expired(self, now_ms: u64) -> bool {
        matches!(self.phase, OneShotPhase::Waiting { expires_ms: Some(t) } if now_ms >= t)
    }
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
fn layer_action(keycode: Keycode) -> Option<LayerAction> {
    use LayerAction::*;
    LayerAction::try_from(keycode)
        .ok()
        .filter(|a| matches!(a, Momentary(_) | Toggle(_) | To(_) | Default(_) | OneShot(_)))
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
    pub fn held_keycode(&self, key: K) -> Option<Keycode> {
        self.held.get(key.key_id().index()).copied().flatten()
    }

    /// These keycodes do not register as held and instead the caller should resolve those each action
    /// This exempts analog axes and analog actions from the thresholding in press
    pub(crate) fn keycode_is_unholdable(&self, keycode: Keycode) -> bool {
        use rmk_types::keycode::HidKeyCode::*;
        keycode == KeyAction::Mouse(MouseUp as u8).encode()
            || keycode == KeyAction::Mouse(MouseDown as u8).encode()
            || keycode == KeyAction::Mouse(MouseLeft as u8).encode()
            || keycode == KeyAction::Mouse(MouseRight as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelUp as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelDown as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelLeft as u8).encode()
            || keycode == KeyAction::Mouse(MouseWheelRight as u8).encode()
    }

    /// Binds the state to a keymap at time `now_ms`, first ending a one-shot layer that expired
    /// by then.
    ///
    /// `lookup(key, layer)` gives `key`'s keycode on `layer`, `None` counting as `KC_TRNS`; it is
    /// only called for layers `0..LAYERS`. `oneshot_timeout_ms` is how long a one-shot layer
    /// released through this resolver waits for its key, 0 for no timeout.
    pub fn resolver<F>(&mut self, now_ms: u64, oneshot_timeout_ms: u16, lookup: F) -> Resolver<'_, K, KEYS, LAYERS, F>
    where
        F: Fn(K, u8) -> Option<Keycode>,
    {
        self.oneshot = self.oneshot.filter(|o| !o.expired(now_ms));
        Resolver {
            state: self,
            lookup,
            now_ms,
            oneshot_timeout_ms,
        }
    }
}

/// A [`LayerState`] bound to a keymap at a point in time, which drives it
pub struct Resolver<'a, K, const KEYS: usize, const LAYERS: usize, F> {
    state: &'a mut LayerState<K, KEYS, LAYERS>,
    lookup: F,
    now_ms: u64,
    oneshot_timeout_ms: u16,
}

impl<K: LayerKey, const KEYS: usize, const LAYERS: usize, F> Resolver<'_, K, KEYS, LAYERS, F>
where
    F: Fn(K, u8) -> Option<Keycode>,
{
    pub fn state(&self) -> &LayerState<K, KEYS, LAYERS> {
        self.state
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
                if !self.state.keycode_is_unholdable(keycode) {
                    self.state.held[id] = Some(keycode);
                    self.press(keycode);
                }
            }
            (false, Some(keycode)) => {
                self.state.held[id] = None;
                self.release(keycode);
            }
            _ => {}
        }
    }

    pub fn held_keycode(&self, key: K) -> Option<Keycode> {
        self.state.held_keycode(key)
    }

    /// The keycode `key` resolves to now, as QMK's `layer_switch_get_layer`: that of the highest
    /// active layer where it is not `KC_TRNS`, else `KC_NO`
    pub fn resolve(&self, key: K) -> Keycode {
        let state = self.state.state();
        (0..LAYERS as u8)
            .rev()
            .filter(|&layer| state & bit(layer) != 0)
            .filter_map(|layer| (self.lookup)(key, layer))
            .find(|&keycode| keycode != Keycode::TRANSPARENT)
            .unwrap_or(Keycode::NO)
    }

    /// Applies the press of `keycode`. It is already resolved, so a one-shot layer it uses up
    /// applied to it.
    fn press(&mut self, keycode: Keycode) {
        let state = &mut *self.state;
        state.oneshot = state.oneshot.and_then(|o| o.after_press(keycode));
        match layer_action(keycode) {
            // as in RMK, actions on layers past the last are ignored. QMK turns them on, and then
            // resolves every key to KC_NO there, so a DF past the last layer bricks the keyboard.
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
            Some(LayerAction::OneShot(layer)) => state.oneshot = Some(OneShot::new(layer)),
            _ => {}
        }
    }

    fn release(&mut self, keycode: Keycode) {
        let state = &mut *self.state;
        match layer_action(keycode) {
            Some(LayerAction::Momentary(layer)) => state.active &= !bit(layer),
            Some(LayerAction::OneShot(layer)) => {
                let timeout = u64::from(self.oneshot_timeout_ms);
                let expires_ms = (timeout != 0).then(|| self.now_ms.saturating_add(timeout));
                state.oneshot = state.oneshot.and_then(|o| o.after_release(layer, expires_ms));
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use rmk_types::keycode::HidKeyCode;
    use via_device::{HidUsage, KeyAction};

    const A: Keycode = KeyAction::Hid(HidUsage(HidKeyCode::A as u8)).encode();
    const B: Keycode = KeyAction::Hid(HidUsage(HidKeyCode::B as u8)).encode();
    const C: Keycode = KeyAction::Hid(HidUsage(HidKeyCode::C as u8)).encode();
    const TRNS: Keycode = Keycode::TRANSPARENT;
    const fn to(l: u8) -> Keycode {
        LayerAction::To(l).encode()
    }
    const fn mo(l: u8) -> Keycode {
        LayerAction::Momentary(l).encode()
    }
    const fn df(l: u8) -> Keycode {
        LayerAction::Default(l).encode()
    }
    const fn tg(l: u8) -> Keycode {
        LayerAction::Toggle(l).encode()
    }
    const fn osl(l: u8) -> Keycode {
        LayerAction::OneShot(l).encode()
    }

    /// A device's key: the keymap column
    #[derive(Clone, Copy)]
    struct Key(u8);

    impl LayerKey for Key {
        fn key_id(self) -> KeyId {
            KeyId(self.0)
        }
    }

    const LCTL: Keycode = KeyAction::Hid(HidUsage(HidKeyCode::LCtrl as u8)).encode();

    /// keymap[layer][key], 3 keys on 3 layers
    struct Fixture {
        keymap: [[Keycode; 3]; 3],
        layers: LayerState<Key, 3, 3>,
        now_ms: u64,
        oneshot_timeout_ms: u16,
    }

    impl Fixture {
        fn new(keymap: [[Keycode; 3]; 3]) -> Self {
            Self {
                keymap,
                layers: LayerState::new(),
                now_ms: 0,
                oneshot_timeout_ms: 0,
            }
        }

        fn resolver(&mut self) -> Resolver<'_, Key, 3, 3, impl Fn(Key, u8) -> Option<Keycode>> {
            let keymap = self.keymap;
            let lookup = move |key: Key, layer: u8| {
                keymap
                    .get(layer as usize)
                    .and_then(|l| l.get(usize::from(key.0)).copied())
            };
            self.layers.resolver(self.now_ms, self.oneshot_timeout_ms, lookup)
        }

        fn set(&mut self, key: u8, pressed: bool) {
            self.now_ms += 10;
            self.resolver().update(Key(key), pressed);
        }

        /// Lets time pass, with no key changes
        fn advance(&mut self, dt_ms: u64) {
            self.now_ms = self.now_ms.saturating_add(dt_ms);
            self.resolver();
        }

        fn held(&self, key: u8) -> Option<Keycode> {
            self.layers.held_keycode(Key(key))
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
        assert_eq!(f.layers.state(), 0b001); // as in QMK, used up by the press
        f.set(2, true); // so a key rolled after it is off the layer
        assert_eq!(f.held(2), Some(B));
        f.set(1, false);
        f.set(2, false);
        assert_eq!(f.tap(1), A);
    }

    #[test]
    fn oneshot_isnt_used_up_by_modifiers() {
        let mut f = Fixture::new([[osl(1), LCTL, B], [TRNS, TRNS, C], [A; 3]]);
        f.tap(0);
        assert_eq!(f.tap(1), LCTL);
        assert_eq!(f.layers.state(), 0b011);
        assert_eq!(f.tap(2), C);
        assert_eq!(f.layers.state(), 0b001);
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
        f.oneshot_timeout_ms = 100;
        f.tap(0);
        f.advance(99);
        assert_eq!(f.layers.state(), 0b011);
        f.advance(1);
        assert_eq!(f.layers.state(), 0b001);

        f.oneshot_timeout_ms = 0;
        f.tap(0);
        f.advance(u64::MAX); // no timeout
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
        f.layers.resolver(0, 0, |_, _| Some(tg(1))).update(Key(7), true);
        assert_eq!(f.layers.state(), 0b011);
    }
}
