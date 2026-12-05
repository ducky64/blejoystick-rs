# via-device
Device-side [VIA](https://caniusevia.com/) / [Vial](https://get.vial.today/) configuration protocol, for keyboards and custom HID devices: anything that wants its keymap edited by the Vial GUI.

Implements VIA protocol 9 and Vial protocol 6, with QMK >= 0.19 keycodes: the versions the Vial GUI accepts.

This does not implement keyboard logic (eg, layer engines), that is the responsibility of an upper layer.

## Structure
- **`ViaDevice<K, C>`**, the protocol engine, has no dependencies. It answers one 32-byte `Packet` in place (`PacketHandler::process`), translating requests into calls on its backends and their `Result`s back into responses.
- **Backends** hold the data, behind traits that mirror the protocol's operations: `KeymapBackend` (per-key get / set) and `EncoderBackend` (per-encoder, per-direction get / set). The backend's `LAYERS` / `ROWS` / `COLS` / `COUNT` constants define the dimensions. All backends serialize with feature `serde` (and define `MaxSide` with feature `postcard`).
  - `Keymap<L, R, C>` and `EncoderMap<L, N>` define keycode mappings for keys and encoders and a `get` and `set` API.
    - `copy_overlap_from(&other)` sets its keymap from another keymap of other dimensions, for example for migration between firmware versions.
    - `TaggedArray<T, N>` and `TaggedArray3<T, A, B, C>` (feature `serde`) serialize an array as its dimensions, then its elements, and decode from any dimensions; `Keymap` and `EncoderMap` convert to and from `TaggedArray3`.
  - `QmkSettingsBackend` (per-qsid get / set, and reset) is implemented by every `QmkSettingsContainer`. Users define a custom struct implementing `QmkSettingsContainer` with fields as instances of the `qsid` objects (eg, `qsid::OneshotTimeout` or `qsid::MousekeyInterval`) and define `fields()` to return all fields as an ascending tuple of `&mut`s (`(&mut self.oneshot_timeout_ms, &mut self.interval_ms)`).
- **Backend wrappers** provide additional optional functionality on top of a base `Backend`:
  - `Shared<M, B>` (feature `embassy-sync`) puts any backend behind a blocking mutex. `&Shared` is itself a backend for the engine, while other tasks read with `lock`.
  - `OnChange<B, F>` wraps any backend and calls `F` after each write from the host, eg to notify to persist.
- Custom backends (eg a keymap composed of storage plus device-specific virtual keys) can implement the traits directly.
  - For more complex sharing beyond `Shared`, custom backends may delegate their underlying storage.
- **Capabilities** are optional protocol features. Each claims its commands before the engine. `ViaDevice::new` takes one, a tuple of them (the first to claim a command answers it), or `()`.
  - `Vial`: identifies the device to the Vial GUI, which then loads the layout from it (the definition download). It also reports the Vial features not yet implemented as absent. Without it, the device is VIA-only. `Vial::SERIAL_MARKER` is the USB serial number prefix the GUI looks for.
  - `VialEncoder`: Vial encoder keymaps, over an `EncoderBackend`.
  - `QmkSettings`: Vial's QMK settings, over a `QmkSettingsBackend`, which lists the qsids it supports. The GUI knows each one's title and width. List it before `Vial`, which otherwise answers the settings query with "none".
  - Other capabilities, like macros, lighting, matrix tester, layout options, and more are not yet implemented.
    The engine (VIA) and `Vial` tell the GUI these are absent, and `Vial` reports the device always unlocked.
- **Transports** drive a `PacketHandler`.
  - `usb::VialUsb` (feature `embassy-usb`) is an embassy-usb raw HID class.
  - In the future, a BLE variant may be added.
- **`build`** (feature `build`, build scripts only) LZMA-compresses vial.json. The Rust backends are the source of truth: keeping vial.json consistent with them is up to the user.
- **`hid`** (feature `usbd-hid`, implied by `embassy-usb`): `ViaReport`, QMK's raw HID report generated with usbd-hid, for its descriptor. Transports move raw `Packet`s, which are the whole report.

## Usage
```toml
[dependencies]
via-device = { path = "../via-device", features = ["embassy-sync", "embassy-usb"] }
[build-dependencies]
via-device = { path = "../via-device", features = ["build"] }
```
```rust
// build.rs
via_device::build::compress_definition_file("vial.json", "vial.json.lzma");

// firmware
static KEYMAP: Shared<CriticalSectionRawMutex, Keymap<1, 2, 8>> = Shared::new(Keymap::empty());
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

let device = ViaDevice::new(
    OnChange::new(&KEYMAP, |_| CHANGED.signal(())),
    Vial::new(via_device::include_definition!("vial.json.lzma"), /* arbitrary, fixed u64 */ 0x0123_4567_89ab_cdef),
);
// The USB serial number must start with Vial::SERIAL_MARKER, which is how the GUI recognizes
// Vial devices. Anything may follow, eg a unique chip ID formatted at runtime.
usb_config.serial_number = Some(const_format::concatcp!(Vial::SERIAL_MARKER, ":0001"));
let mut builder = embassy_usb::Builder::new(driver, usb_config, /* descriptor buffers */);

let mut vial = VialUsb::new(&mut builder, STATE.init(State::new()), device);
loop {
    match vial.process().await {
        Ok(()) => {}
        Err(UsbError::Disabled) => vial.wait_connection().await,
        Err(_) => {}
    }
}
// elsewhere: on CHANGED, persist TaggedArray3::from(&KEYMAP), debounced
// elsewhere, eg per scan:
let action = KEYMAP.lock(|keymap| keymap.get(0, (row, col)).map(Keycode::decode));
// KC_A:    Ok(KeyAction::Hid(HidUsage(0x04)))
// MS_BTN1: Ok(KeyAction::Mouse(0xD1))
// LCTL(A): Ok(KeyAction::Modified { mods: 0x01, usage: HidUsage(0x04) })
// MO(1):   Ok(KeyAction::Layer(LayerAction::Momentary(1)))
// out of range: Err(Error)
```

`Keycode::decode` (or `KeyAction::from`) says what a keycode does: a plain key's HID usage, mouse, consumer, layer, modified, custom, ...

`KeyAction::encode` (or `Keycode::from`) is its inverse, the way to write a keycode for what it does: eg `LayerAction::Momentary(1).encode()` for `MO(1)`.

## References
- [vial-gui `keyboard_comm.py`](https://github.com/vial-kb/vial-gui/blob/aef8222a2d0429a183b2ed692d5f9efcfd383f08/src/main/python/protocol/keyboard_comm.py), the client side
- [vial-qmk `vial.c`](https://github.com/vial-kb/vial-qmk/blob/f5eb9a8e928ea50847a95f456d81584a88be305e/quantum/vial.c) and QMK's `via.c`, the firmware side
- [QMK's raw HID descriptor](https://github.com/qmk/qmk_firmware/blob/5734360a8699c8b7f77de0a8c62c9170861127fa/tmk_core/protocol/usb_descriptor.c#L459-L479)
