use core::cell::RefCell;
use core::sync::atomic::Ordering;

use embassy_embedded_hal::flash::partition::BlockingPartition;
use embassy_nrf::nvmc::Nvmc;
use embassy_nrf::usb::vbus_detect::SoftwareVbusDetect;
use embassy_sync::{
    blocking_mutex, blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, semaphore::GreedySemaphore,
    watch::Watch,
};
use fixed::types::I1F15;
use logic::AirMouseRates;
use portable_atomic::AtomicU64;
use static_cell::StaticCell;

use crate::input::{Inputs, Reports};
use crate::settings::{self, NvSettings};

#[derive(Clone, Copy, Default)]
pub struct JoystickState {
    pub x: I1F15,
    pub y: I1F15,
    pub trig: I1F15,
    pub btn: bool,
    pub bumper: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Default, defmt::Format)]
pub enum CalibrationState {
    #[default]
    Idle,
    MeasureCenter,  // transition to idle means abort
    MeasureStick,   // stick limits and the stick-to-trigger coupling, with the trigger at rest
    MeasureTrigger, // trigger limits; transition to idle means save
}

/// The internal flash, shared between persistent storage and the firmware updater.
/// All flash operations are blocking, so this lock is never held across an await.
pub type SharedFlash = blocking_mutex::Mutex<CriticalSectionRawMutex, RefCell<Nvmc<'static>>>;

/// A region of the shared flash, addressed relative to the start of the region.
pub type FlashPartition = BlockingPartition<'static, CriticalSectionRawMutex, Nvmc<'static>>;

pub struct GlobalBus {
    pub flash: &'static SharedFlash,

    /// Persistent settings, and the only live copy of them, eg edited over Vial (see
    /// src/settings.rs). Loaded in `main` at startup.
    pub settings: NvSettings,

    pub joystick_state: Watch<CriticalSectionRawMutex, JoystickState, 2>,
    /// Gravity-compensated rotation rates, from `crate::imu::imu_task`
    pub air_mouse: Watch<CriticalSectionRawMutex, AirMouseRates, 2>,
    pub calibration_state: Watch<CriticalSectionRawMutex, CalibrationState, 3>,
    /// Mapped reports, from `crate::input::input_task` to the BLE connection
    pub reports: Channel<CriticalSectionRawMutex, Reports, 4>,
    pub ble_active_bond: Watch<CriticalSectionRawMutex, u8, 2>, // currently active BLE bond profile, index into settings bonds
    pub buttons_state: Watch<CriticalSectionRawMutex, u8, 2>,   // bitmask of buttons
    pub vbat_mv: Watch<CriticalSectionRawMutex, u16, 2>,
    pub vbat_soc: Watch<CriticalSectionRawMutex, u8, 2>, // 0 - 100 inclusive
    pub usb_powered: Watch<CriticalSectionRawMutex, bool, 2>,
    pub vbus: SoftwareVbusDetect, // VBUS state for the USB driver, fed by charger_task
    pub charging: Watch<CriticalSectionRawMutex, bool, 2>,
    pub last_activity: AtomicU64, // timestamp of last activity for power keep-alive

    pub shutdown_requested: Watch<CriticalSectionRawMutex, bool, 2>, // set to indicate shutdown is requested or in progress
    pub shutdown_locks: GreedySemaphore<CriticalSectionRawMutex>, // locks indicating processes waiting to complete before shutdown
}

static BUS: StaticCell<GlobalBus> = StaticCell::new();
static FLASH: StaticCell<SharedFlash> = StaticCell::new();

pub fn init(flash: Nvmc<'static>) -> &'static GlobalBus {
    let flash: &'static SharedFlash = FLASH.init(blocking_mutex::Mutex::new(RefCell::new(flash)));

    BUS.init(GlobalBus {
        flash,
        settings: settings::init(flash),

        joystick_state: Watch::new(),
        air_mouse: Watch::new(),
        calibration_state: Watch::new_with(CalibrationState::Idle),
        reports: Channel::new(),
        ble_active_bond: Watch::new_with(0),
        buttons_state: Watch::new(),
        vbat_mv: Watch::new(),
        vbat_soc: Watch::new(),

        usb_powered: Watch::new(),
        vbus: SoftwareVbusDetect::new(false, false),
        charging: Watch::new(),
        last_activity: AtomicU64::new(0),

        shutdown_requested: Watch::new(),
        shutdown_locks: GreedySemaphore::new(GlobalBus::SHUTDOWN_LOCKS),
    })
}

impl GlobalBus {
    pub const SHUTDOWN_LOCKS: usize = 4;

    pub fn activity(&self) {
        let now = embassy_time::Instant::now().as_micros() as u64;
        self.last_activity.store(now, Ordering::Relaxed);
    }

    /// Current state of all physical inputs, for the input mapping
    pub fn inputs(&self) -> Inputs {
        let joystick = self.joystick_state.try_get().unwrap_or_default();
        let air = self.air_mouse.try_get().unwrap_or_default();
        Inputs {
            dpad: self.buttons_state.try_get().unwrap_or(0),
            stick_btn: joystick.btn,
            bumper: joystick.bumper,
            axes: [joystick.x, joystick.y, joystick.trig, air.x, air.y, air.roll],
        }
    }
}
