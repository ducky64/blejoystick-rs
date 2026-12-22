use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_nrf::twim::Twim;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Instant, Timer};
type I2cBus = Mutex<CriticalSectionRawMutex, Twim<'static>>;

use crate::bus::GlobalBus;
use crate::prelude::*;

use logic::AirMouse;
use lsm6ds3trc::{self, Lsm6ds3tr};
// use qmc5883p::{
//     Mode, OutputDataRate, OverSampleRate, OverSampleRatio1, Qmc5883PConfig, Qmc5883p, Range,
// };

const SAMPLE_RATE_HZ: u16 = 104;
const GYRO_RANGE_DPS: f32 = 500.0;

/// Threshold for change in bias, on any axis, to trigger re-save-to-NV
const BIAS_SAVE_DPS: f32 = 0.5;

/// Mapping of sensor axes to air mouse device frame.
/// Must stay a rotation: swapping two axes also negates one.
fn to_device([x, y, z]: [f32; 3]) -> [f32; 3] {
    [y, -x, z]
}

/// Samples the IMU and publishes the air mouse rates ([`GlobalBus::air_mouse`]) on every gyroscope sample
#[embassy_executor::task]
pub(crate) async fn imu_task(bus: &'static GlobalBus, i2c_bus: &'static I2cBus, save_bias: bool) {
    let mut imu = match async {
        let mut dev = Lsm6ds3tr::new_i2c(I2cDevice::new(&i2c_bus));
        if !dev.check().await.map_err(|_| ())? {
            error!("IMU ID check failed"); // TODO should be fatal
        }
        dev.reset().await.map_err(|_| ())?;
        dev.config_xl(lsm6ds3trc::OdrXl::new_at_least(SAMPLE_RATE_HZ), lsm6ds3trc::FsXl::G4)
            .await
            .map_err(|_| ())?;
        dev.config_g(lsm6ds3trc::OdrG::new_at_least(SAMPLE_RATE_HZ), lsm6ds3trc::FsG::Dps500)
            .await
            .map_err(|_| ())?;
        Ok::<_, ()>(dev)
    }
    .await
    {
        Ok(dev) => dev,
        Err(_) => {
            error!("IMU: failed to initialize");
            return;
        }
    };

    // let mut mag = match async {
    //     let config = Qmc5883PConfig::default()
    //         .with_mode(Mode::Continuous)
    //         .with_odr(OutputDataRate::Hz10)
    //         .with_range(Range::Gauss8)
    //         .with_osr1(OverSampleRatio1::Ratio4)
    //         .with_osr2(OverSampleRate::Rate4);
    //     let mut sensor = Qmc5883p::new(I2cDevice::new(&i2c_bus));
    //     sensor.init(config).await.unwrap();
    //     Ok::<_, ()>(sensor)
    // }
    // .await
    // {
    //     Ok(dev) => dev,
    //     Err(_) => {
    //         error!("Magnetometer: failed to initialize");
    //         return;
    //     }
    // };

    info!("IMU: initialized");
    let sender = bus.air_mouse.sender();
    let mut stored_bias = bus.settings.get().gyro_bias;
    let mut air_mouse = AirMouse::new(SAMPLE_RATE_HZ.into(), GYRO_RANGE_DPS, stored_bias);
    let mut acc_g = [0.0, 0.0, 0.0];
    let mut last_sample = Instant::now();
    loop {
        // polled at about twice the data rate
        Timer::after_millis(5).await;
        async {
            let new_data = imu
                .new_data()
                .await
                .inspect_err(|e| error!("IMU: failed to read status: {:?}", e))
                .map_err(|_| ())?;

            if new_data.accelerometer {
                let (x, y, z) = imu
                    .read_xl_g()
                    .await
                    .inspect_err(|e| error!("IMU: failed to read accelerometer: {:?}", e))
                    .map_err(|_| ())?;
                acc_g = to_device([x, y, z]);
            }
            if new_data.gyro {
                let (x, y, z) = imu
                    .read_g_dps()
                    .await
                    .inspect_err(|e| error!("IMU: failed to read gyro: {:?}", e))
                    .map_err(|_| ())?;
                let now = Instant::now();
                let dt_s = (now - last_sample).as_micros() as f32 / 1e6;
                last_sample = now;

                let rates = air_mouse.update(to_device([x, y, z]), acc_g, dt_s);
                defmt::trace!("IMU: gyro {} {} {} acc {} rates {}", x, y, z, acc_g, rates);
                sender.send(rates);

                let bias = air_mouse.bias_dps();
                let changed = bias.iter().zip(stored_bias).any(|(b, s)| (b - s).abs() >= BIAS_SAVE_DPS);
                if save_bias && changed {
                    info!("IMU: gyro bias changed: {} dps, was {}", bias, stored_bias);
                    stored_bias = bias; // even if saving fails, to not retry on every sample
                    bus.settings.update(|mut s| {
                        s.gyro_bias = bias;
                        s
                    });
                    match bus.settings.commit().await {
                        Ok(()) => info!("IMU: saved gyro bias"),
                        Err(e) => error!("IMU: failed to save gyro bias: {}", defmt::Debug2Format(&e)),
                    }
                }
            }

            Ok::<(), ()>(())
        }
        .await
        .ok();

        // async {
        //     // Read magnetic field data
        //     let [x, y, z] = mag
        //         .read_x_y_z()
        //         .await
        //         .inspect_err(|e| error!("Mag: failed to read XYZ: {:?}", e))
        //         .map_err(|_| ())?;
        //     let magnitude = mag
        //         .read_magnitude()
        //         .await
        //         .inspect_err(|e| error!("Mag: failed to read magnitude: {:?}", e))
        //         .map_err(|_| ())?;
        //     debug!(
        //         "Magnetometer: x={}, y={}, z={}, magnitude={}",
        //         x, y, z, magnitude
        //     );

        //     Ok::<(), ()>(())
        // }
        // .await
        // .ok();
    }
}
