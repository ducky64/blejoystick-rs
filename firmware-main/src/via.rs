//! Vial configuration over USB raw HID, with the `via-device` crate.
//!
//! The keymap, encoder map and QMK settings ([`crate::input::InputSettings`]) live in [`GlobalBus`], shared with the HID report task, so changes
//! apply immediately. They are saved to flash once the host has been idle for [`SAVE_DELAY`], so
//! a bulk edit costs one flash write.
//!
//! vial.json must match `crate::input` (matrix, encoders); nothing checks it.

use embassy_futures::join::join;
use embassy_futures::select::{select, Either};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use embassy_usb::driver::Driver;
use embassy_usb::Builder;
use static_cell::StaticCell;
use via_device::usb::{State, UsbError, VialUsb};
use via_device::{OnChange, PacketHandler, QmkSettings, ViaDevice, Vial, VialEncoder};

use crate::bus::GlobalBus;
use crate::prelude::*;

const SAVE_DELAY: Duration = Duration::from_millis(500);

/// Signalled on every change from the host
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Adds the raw HID interface to the USB device.
pub fn add_class<D: Driver<'static>>(
    builder: &mut Builder<'static, D>,
    bus: &'static GlobalBus,
) -> VialUsb<'static, D, impl PacketHandler> {
    static STATE: StaticCell<State<'static>> = StaticCell::new();
    let device = ViaDevice::new(
        OnChange::new(&bus.keymap, |_| CHANGED.signal(())),
        (
            // before Vial, which otherwise answers the settings query with "none"
            QmkSettings(OnChange::new(&bus.input_settings, |_| CHANGED.signal(()))),
            Vial::new(via_device::include_definition!("vial.json.lzma"), 0xe862_d403_9a7c_1e5b),
            VialEncoder(OnChange::new(&bus.encoder_map, |_| CHANGED.signal(()))),
        ),
    );
    VialUsb::new(builder, STATE.init(State::new()), device)
}

/// Answers Vial requests, and saves changes. Waits while the USB device is stopped.
pub async fn run<D: Driver<'static>>(bus: &'static GlobalBus, mut vial: VialUsb<'static, D, impl PacketHandler>) -> ! {
    let serve = async {
        loop {
            match vial.process().await {
                Ok(()) => {}
                Err(UsbError::Disabled) => vial.wait_connection().await,
                Err(e) => warn!("Vial: {}", e),
            }
        }
    };
    let save = async {
        loop {
            CHANGED.wait().await;
            while let Either::First(()) = select(CHANGED.wait(), Timer::after(SAVE_DELAY)).await {}
            let (keymap, encoder_map, input) = (bus.keymap.snapshot(), bus.encoder_map.snapshot(), bus.input_settings.snapshot());
            bus.settings.update(|mut s| {
                s.keymap = keymap;
                s.encoder_map = encoder_map;
                s.input = input;
                s
            });
            match bus.settings.commit().await {
                Ok(()) => info!("Vial: saved {} {} {}", keymap, encoder_map, input),
                // the settings cache remains dirty, so the next commit retries
                Err(e) => error!("Vial: failed to save: {}", defmt::Debug2Format(&e)),
            }
        }
    };
    join(serve, save).await.0
}
