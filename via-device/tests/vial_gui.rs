//! Request/response transcripts from vial-gui's simulated keyboard,
//! [test_keyboard.py](https://github.com/vial-kb/vial-gui/blob/aef8222a2d0429a183b2ed692d5f9efcfd383f08/src/main/python/test/test_keyboard.py),
//! replayed against `ViaDevice`. Responses are built as its `expect_*` helpers (L38-L70) build
//! them: zero-padded to 32 bytes. The only adjustment: the keyboard ID response carries Vial
//! protocol 6, where the simulated keyboard reports 0.
//!
//! The device serves the definition as opaque bytes, so it serves the JSON uncompressed here.
//!
//! vial-gui is GPL-2.0. This file holds protocol facts observed from it (the wire bytes of each
//! exchange and the two test layouts), not its code, and is only compiled for host tests.

use via_device::{
    Capability, Direction, EncoderMap, EncoderPos, KeyPos, Keycode, Keymap, KeymapBackend, OnChange, Packet,
    PacketHandler, ViaDevice, Vial, VialEncoder,
};

/// `LAYOUT_2x2` and `LAYOUT_ENCODER` (L9-L16)
const LAYOUT_2X2: &str = r#"
{"name":"test","vendorId":"0x0000","productId":"0x1111","lighting":"none","matrix":{"rows":2,"cols":2},"layouts":{"keymap":[["0,0","0,1"],["1,0","1,1"]]}}
"#;
const LAYOUT_ENCODER: &str = r#"
{"name":"test","vendorId":"0x0000","productId":"0x1111","lighting":"none","matrix":{"rows":1,"cols":1},"layouts":{"keymap":[["0,0\n\n\n\n\n\n\n\n\ne","0,1\n\n\n\n\n\n\n\n\ne"],["0,0"]]}}
"#;
const KEYBOARD_ID: u64 = 0;

fn packet(bytes: &[u8]) -> Packet {
    let mut packet = [0; 32];
    packet[..bytes.len()].copy_from_slice(bytes);
    packet
}

/// `SimulatedDevice`: each request must get exactly the expected response
fn expect(device: &mut impl PacketHandler, request: &[u8], response: &[u8]) {
    let mut p = packet(request);
    device.process(&mut p);
    assert_eq!(p, packet(response), "request {request:02x?}");
}

/// `prepare_keyboard` (L100-L120): the transcript of `Keyboard.reload()`
fn reload<K: KeymapBackend, C: Capability>(device: &mut ViaDevice<K, C>, layout: &str, keymap: &[u16]) {
    // expect_via_protocol(9)
    expect(device, &[0x01], &[0x01, 0x00, 0x09]);
    // expect_keyboard_id
    let mut id = 6u32.to_le_bytes().to_vec();
    id.extend(KEYBOARD_ID.to_le_bytes());
    expect(device, &[0xFE, 0x00], &id);
    // expect_layout
    expect(device, &[0xFE, 0x01], &(layout.len() as u32).to_le_bytes());
    for (page, chunk) in layout.as_bytes().chunks(32).enumerate() {
        let mut request = vec![0xFE, 0x02];
        request.extend((page as u32).to_le_bytes());
        expect(device, &request, chunk);
    }
    // expect_layers
    expect(device, &[0x11], &[0x11, K::LAYERS]);
    // macro count, macro buffer size
    expect(device, &[0x0C], &[0x0C, 0x00]);
    expect(device, &[0x0D], &[0x0D, 0x00, 0x00]);
    // Not covered: at Vial protocol >= 4 the real client sends the QMK settings query (FE09) and
    // dynamic entry count (FE0D00) here, see `reload()` in keyboard_comm.py
    // (https://github.com/vial-kb/vial-gui/blob/aef8222a2d0429a183b2ed692d5f9efcfd383f08/src/main/python/protocol/keyboard_comm.py#L72-L99).
    // vial-gui has no vectors for them, as its simulated keyboard reports protocol 0. The device
    // answers "none" to both, as vial-qmk does without those features.
    //
    // expect_keymap: one 28-byte chunk suffices for these keymaps, so its chunk index is the offset
    let buffer: Vec<u8> = keymap.iter().flat_map(|kc| kc.to_be_bytes()).collect();
    for (x, chunk) in buffer.chunks(28).enumerate() {
        let query = [0x12, 0x00, x as u8, chunk.len() as u8];
        expect(device, &query, &[&query[..], chunk].concat());
    }
}

fn keymap_2x2() -> Keymap<2, 2, 2> {
    Keymap::new([
        [[Keycode(1), Keycode(2)], [Keycode(3), Keycode(4)]],
        [[Keycode(5), Keycode(6)], [Keycode(7), Keycode(8)]],
    ])
}

/// `test_keyboard_layout` (L122-L135)
#[test]
fn keyboard_layout() {
    let mut device = ViaDevice::new(keymap_2x2(), Vial::new(LAYOUT_2X2.as_bytes(), KEYBOARD_ID));
    reload(&mut device, LAYOUT_2X2, &[1, 2, 3, 4, 5, 6, 7, 8]);
}

/// `test_set_key` (L137-L145) and `test_layout_save_restore` (L158-L172). vial-gui ignores the
/// response to a set; the result is read back with a get-keycode request instead.
#[test]
fn set_key() {
    let mut changed = Vec::new();
    {
        let mut device = ViaDevice::new(OnChange::new(keymap_2x2(), |pos| changed.push(pos)), ());
        for (request, keycode) in [
            ([0x05, 0x01, 0x01, 0x00, 0x00, 0x09], 0x09),
            ([0x05, 0x01, 0x01, 0x00, 0x00, 0x0A], 0x0A),
        ] {
            device.process(&mut packet(&request));
            expect(
                &mut device,
                &[0x04, 0x01, 0x01, 0x00],
                &[0x04, 0x01, 0x01, 0x00, 0x00, keycode],
            );
        }
    }
    assert_eq!(
        changed,
        [KeyPos {
            layer: 1,
            key: (1, 0).into()
        }; 2]
    );
}

/// `test_encoder_simple` (L174-L186): `reload()` then `expect_encoders`
#[test]
fn encoder_simple() {
    let keymap = Keymap::new([[[Keycode(1)]], [[Keycode(2)]], [[Keycode(3)]], [[Keycode(4)]]]);
    let encoders = EncoderMap::new([
        [[Keycode(10), Keycode(11)]],
        [[Keycode(12), Keycode(13)]],
        [[Keycode(14), Keycode(15)]],
        [[Keycode(16), Keycode(17)]],
    ]);
    let mut device = ViaDevice::new(
        keymap,
        (Vial::new(LAYOUT_ENCODER.as_bytes(), KEYBOARD_ID), VialEncoder(encoders)),
    );
    reload(&mut device, LAYOUT_ENCODER, &[1, 2, 3, 4]);
    for (layer, [ccw, cw]) in [[10u16, 11], [12, 13], [14, 15], [16, 17]].into_iter().enumerate() {
        let response = [ccw.to_be_bytes(), cw.to_be_bytes()].concat();
        expect(&mut device, &[0xFE, 0x03, layer as u8, 0], &response);
    }
}

/// `test_encoder_change` (L188-L196), read back as `expect_encoders` would
#[test]
fn encoder_change() {
    let mut changed = Vec::new();
    {
        let encoders = OnChange::new(EncoderMap::new([[[Keycode::NO; 2]; 1]; 4]), |pos| changed.push(pos));
        let mut device = ViaDevice::new(Keymap::new([[[Keycode::NO; 1]; 1]; 4]), VialEncoder(encoders));
        device.process(&mut packet(&[0xFE, 0x04, 0x01, 0x00, 0x01, 0x00, 0x20]));
        expect(&mut device, &[0xFE, 0x03, 0x01, 0x00], &[0x00, 0x00, 0x00, 0x20]);
    }
    assert_eq!(
        changed,
        [EncoderPos {
            layer: 1,
            index: 0,
            dir: Direction::Cw
        }]
    );
}
