//! Device-side [VIA](https://caniusevia.com/) / [Vial](https://get.vial.today/) configuration
//! protocol, for keyboards and custom HID devices.
//!
//! - [`ViaDevice`]: the dependency-free protocol engine. It answers one [`Packet`] in place,
//!   against a [`KeymapBackend`] and a [`Capability`] slot.
//! - Backends: [`Keymap`] and [`EncoderMap`] (plain storage), [`OnChange`] (change
//!   notification), and `Shared` (feature `embassy-sync`) to share one with an input task.
//! - `TaggedArray` and `TaggedArray3` (feature `serde`): arrays serialized with their dimensions, to
//!   persist maps that decode into any dimensions.
//! - [`Capability`]: optional protocol features, eg [`Vial`] (identification and the definition download) and
//!   [`VialEncoder`] and [`QmkSettings`].
//! - `usb::VialUsb` (feature `embassy-usb`): the USB raw HID transport.
//! - `build` (feature `build`): compresses vial.json for the definition download.
//!
//! Implements VIA protocol 9 and Vial protocol 6 (QMK >= 0.19 keycodes), the versions the
//! Vial GUI accepts. With [`Vial`], the device always reports itself unlocked.
#![cfg_attr(not(any(test, feature = "build")), no_std)]

mod array3;
mod capability;
pub mod command;
mod device;
mod encoder;
#[cfg(feature = "usbd-hid")]
pub mod hid;
mod keycode;
mod keymap;
mod on_change;
mod qmk_settings;
#[cfg(feature = "embassy-sync")]
mod shared;
#[cfg(feature = "serde")]
mod tagged_array;
mod vial;

#[cfg(feature = "build")]
pub mod build;
#[cfg(feature = "embassy-usb")]
pub mod usb;

pub use capability::Capability;
pub use device::ViaDevice;
pub use encoder::{Direction, EncoderBackend, EncoderMap, EncoderPos, VialEncoder};
pub use keycode::{ConsumerUsage, HidUsage, KeyAction, Keycode, LayerAction};
pub use keymap::{KeyPos, Keymap, KeymapBackend, MatrixPos};
pub use on_change::OnChange;
pub use qmk_settings::{
    qsid, QmkField, QmkSettings, QmkSettingsBackend, QmkSettingsChange, QmkSettingsContainer, Setting,
};
#[cfg(feature = "embassy-sync")]
pub use shared::{Shared, SharedEncoderMap, SharedKeymap};
#[cfg(feature = "serde")]
pub use tagged_array::{TaggedArray, TaggedArray3};
pub use vial::Vial;

pub const PACKET_SIZE: usize = 32;
/// One request or response; VIA and Vial use fixed 32-byte packets on every transport.
pub type Packet = [u8; PACKET_SIZE];

/// Answers a request packet in place. Implemented by [`ViaDevice`] and by wrappers around it;
/// transports drive any implementation.
pub trait PacketHandler {
    fn process(&mut self, packet: &mut Packet);
}

/// A rejected request, answered with VIA's only error form: `0xFF` (`id_unhandled`) in byte 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Error;

/// Embeds a definition compressed by `build::compress_definition_file(_, $name)`.
#[macro_export]
macro_rules! include_definition {
    ($name:literal) => {
        include_bytes!(concat!(env!("OUT_DIR"), "/", $name))
    };
}
