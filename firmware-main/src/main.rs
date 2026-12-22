#![no_std]
#![no_main]

/// [ax1=P0.28, 8,
/// ax2=P0.29, 9,
/// trig=P0.03, 6,
/// i2c=TWIM0,
/// i2c.scl=P0.22, 26,
/// i2c.sda=P1.00, 27,
/// led=P0.30, 10,
/// sw=P0.05, 13,
/// gate_ctl=P0.07, 15,
/// bumper=P0.31, 11,
/// stick_pwr_gate=P1.10, 3,
/// trig_pwr_gate=P0.04, 12,
/// chg=P1.11, 2,
/// btns_io0=P0.19, 20,
/// swd=SWD,
/// swd.swclk=SWCLK, 31,
/// swd.swdio=SWDIO, 32,
/// 0=USBD,
/// 0.dp=D+, 24,
/// 0.dm=D-, 23]
#[cfg(feature = "defmt-rtt")]
use defmt_rtt as _;

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use static_cell::{ConstStaticCell, StaticCell};

mod battery;
mod ble_descriptors;
mod ble_peripheral;
mod bus;
mod dfu;
mod leds;
mod imu;
mod input;
mod joystick;
mod prelude;
mod settings;
mod usb_log;
mod util;
mod via;
mod expander;
use crate::leds::{battery_led_task, io_led_task};
use crate::battery::{battery_task, charger_task, power_task};
use crate::imu::imu_task;
use crate::input::input_task;
use crate::joystick::{btns_task, joystick_task};
use crate::expander::Expander;
use crate::prelude::*;

use embassy_executor::Spawner;

// App-specific imports
use embassy_nrf::gpio::{Input, Level, Output, OutputDrive, Pull};
use embassy_nrf::nvmc::Nvmc;
use embassy_nrf::saadc::{ChannelConfig, Config, Saadc};
use embassy_nrf::twim::{self, Twim};

use embassy_nrf::mode::Async;
use embassy_nrf::peripherals::RNG;
use embassy_nrf::{bind_interrupts, peripherals, rng, saadc, usb};
use nrf_sdc::mpsl::MultiprotocolServiceLayer;
use nrf_sdc::{self as sdc, mpsl};

type I2cBus = Mutex<CriticalSectionRawMutex, Twim<'static>>;
static I2C_BUS: StaticCell<I2cBus> = StaticCell::new();

type SharedExpander = Mutex<CriticalSectionRawMutex, Expander<I2cDevice<'static, CriticalSectionRawMutex, Twim<'static>>>>;
static EXPANDER: StaticCell<SharedExpander> = StaticCell::new();


#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // power off battery, if on battery
    let p0 = embassy_nrf::pac::P0;
    p0.outclr().write(|w| w.set_pin(7, true));

    error!("{}", defmt::Display2Format(info));
    cortex_m::asm::udf();
}


bind_interrupts!(pub(crate) struct Irqs {
    // BLE stack interrupts
    RNG => rng::InterruptHandler<RNG>;
    EGU0_SWI0 => nrf_sdc::mpsl::LowPrioInterruptHandler;
    CLOCK_POWER => nrf_sdc::mpsl::ClockInterruptHandler;
    RADIO => nrf_sdc::mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_sdc::mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_sdc::mpsl::HighPrioInterruptHandler;
    // application interrupts
    SAADC => saadc::InterruptHandler;
    TWISPI0 => twim::InterruptHandler<peripherals::TWISPI0>;
    USBD => usb::InterruptHandler<peripherals::USBD>;
});

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

/// How many outgoing L2CAP buffers per link
const L2CAP_TXQ: u8 = 3;

/// How many incoming L2CAP buffers per link
const L2CAP_RXQ: u8 = 3;

/// Size of L2CAP packets
const L2CAP_MTU: usize = 72;

fn build_sdc<'d, const N: usize>(
    p: nrf_sdc::Peripherals<'d>,
    rng: &'d mut rng::Rng<Async>,
    mpsl: &'d MultiprotocolServiceLayer,
    mem: &'d mut sdc::Mem<N>,
) -> Result<nrf_sdc::SoftdeviceController<'d>, nrf_sdc::Error> {
    sdc::Builder::new()?
        .support_adv()
        .support_peripheral()
        .peripheral_count(1)?
        .buffer_cfg(L2CAP_MTU as u16, L2CAP_MTU as u16, L2CAP_TXQ, L2CAP_RXQ)?
        .build(p, rng, mpsl, mem)
}



#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut p = embassy_nrf::init(Default::default());
    info!("Starting!");

    // take over the bootloader's watchdog as early as possible
    spawner.spawn(unwrap!(dfu::wdt_task(p.WDT)));

    // initialize global state and shared peripherals
    let flash = Nvmc::new(p.NVMC);
    let bus = bus::init(flash);
    // on failure, settings are left at defaults
    let settings_loaded = match bus.settings.load().await {
        Ok(true) => {
            info!("Loaded settings: {}", bus.settings.get());
            true
        }
        Ok(false) => {
            info!("No stored settings found, using defaults");
            true
        }
        Err(e) => {
            error!("Failed to load settings: {}", defmt::Debug2Format(&e));
            false
        }
    };

    // Shared I2C bus
    let mut twi_config = twim::Config::default();
    twi_config.frequency = twim::Frequency::K400;
    static RAM_BUFFER: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; 16]);
    let twi = Twim::new(
        p.TWISPI0,
        Irqs,
        p.P1_00,
        p.P0_22,
        twi_config,
        RAM_BUFFER.take(),
    );
    let i2c_bus = I2C_BUS.init(Mutex::new(twi));

    // initialise peripherals and tasks
    // power gate for battery connection
    let pwr_gate = Output::new(p.P0_07, Level::High, OutputDrive::Standard);
    spawner.spawn(unwrap!(power_task(bus, pwr_gate)));

    // pull high to enable charging, low to disable
    let chg_en = Output::new(p.P1_11, Level::High, OutputDrive::Standard);
    spawner.spawn(unwrap!(charger_task(bus, chg_en)));

    spawner.spawn(unwrap!(battery_task(bus, i2c_bus)));

    // after a failed load, do not automatically overwrite the stored settings with defaults
    spawner.spawn(unwrap!(imu_task(bus, i2c_bus, settings_loaded)));

    let _led = Output::new(p.P0_30, Level::Low, OutputDrive::Standard);
    let expander = Expander::new(I2cDevice::new(i2c_bus));
    let shared_expander: &mut Mutex<CriticalSectionRawMutex, Expander<I2cDevice<'static, CriticalSectionRawMutex, Twim<'static>>>> = EXPANDER.init(Mutex::new(expander));
    spawner.spawn(unwrap!(battery_led_task(bus, shared_expander)));
    spawner.spawn(unwrap!(io_led_task(bus, shared_expander)));

    spawner.spawn(unwrap!(btns_task(bus, shared_expander)));

    let stick_gate = Output::new(p.P1_10, Level::High, OutputDrive::Standard);
    let trig_gate = Output::new(p.P0_04, Level::High, OutputDrive::Standard);

    let bumper = Input::new(p.P0_31, Pull::Up);
    let stick_sw = Input::new(p.P0_05, Pull::Up);

    let x_pin = ChannelConfig::single_ended(p.P0_28.reborrow());
    let y_pin = ChannelConfig::single_ended(p.P0_29.reborrow());
    let trig_pin = ChannelConfig::single_ended(p.P0_03.reborrow());
    let adc = Saadc::new(p.SAADC, Irqs, Config::default(), [x_pin, y_pin, trig_pin]);
    spawner.spawn(unwrap!(joystick_task(
        bus, stick_gate, trig_gate, adc, stick_sw, bumper
    )));
    spawner.spawn(unwrap!(input_task(bus)));

    // initialize BLE - black magic from trouble example
    let mpsl_p =
        mpsl::Peripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31);
    let lfclk_cfg = mpsl::raw::mpsl_clock_lfclk_cfg_t {
        source: mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: mpsl::raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,
        accuracy_ppm: mpsl::raw::MPSL_DEFAULT_CLOCK_ACCURACY_PPM as u16,
        skip_wait_lfclk_started: mpsl::raw::MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED != 0,
    };
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    let mpsl = MPSL.init(unwrap!(mpsl::MultiprotocolServiceLayer::new(
        mpsl_p, Irqs, lfclk_cfg
    )));
    spawner.spawn(unwrap!(mpsl_task(&*mpsl)));

    // USB DFU needs the MPSL to manage the HFCLK
    spawner.spawn(unwrap!(dfu::usb_task(bus, &*mpsl, p.USBD)));

    let sdc_p = sdc::Peripherals::new(
        p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24,
        p.PPI_CH25, p.PPI_CH26, p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
    );

    let mut rng = rng::Rng::new(p.RNG, Irqs);

    let mut sdc_mem = sdc::Mem::<4720>::new();
    let sdc = unwrap!(build_sdc(sdc_p, &mut rng, mpsl, &mut sdc_mem));

    ble_peripheral::run(bus, sdc).await;
}

