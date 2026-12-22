//! Air mouse: turns gyroscope and accelerometer samples into rotation rates, normalized to [-1, 1].
//!
//! Rates are in world axis, using gravity for compensation.
//! X is yaw (positive right), Y is pitch (positive down), roll is roll (positive clockwise).
//!
//! Inputs are in the device frame, x forward (the pointing direction), y left, z up when held level
//! (NWU convention).
//! If remapping is needed, the caller remaps sensor axes (gyro and accelerometer), as a rotation.

use fixed::types::I1F15;
use imu_fusion::{FusionAhrs, FusionAhrsSettings, FusionConvention, FusionGyrOffset, FusionVector};

/// Rate normalization constant to a full stick deflection, for scaling purposes.
pub const FULL_RATE_DPS: f32 = 200.0;

pub const DEADZONE_DPS: f32 = 1.5;

const CALIBRATION_DPS_LIMIT: f32 = 3.0; // rate considered still for calibration
const CALIBRATION_S: f32 = 2.0;

/// Below this sine of the angle between the pointing direction and the vertical, pointing is
/// treated as vertical, and the previous horizontal axis is kept
const MIN_HORIZONTAL: f32 = 0.2;

/// Normalized rotation rates, the final output of this module
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AirMouseRates {
    pub x: I1F15,
    pub y: I1F15,
    pub roll: I1F15,
}

/// Startup gyroscope bias measurement: the mean over a window of still samples
/// Provides a faster bias calibration compared the hard-coded constant in the imu-fusion crate
struct BiasCalibration {
    /// window length, in samples
    window: u32,
    samples: u32,
    sum: FusionVector,
    min: FusionVector,
    max: FusionVector,
}

impl BiasCalibration {
    fn new(window: u32) -> Self {
        Self {
            window,
            samples: 0,
            sum: FusionVector::zero(),
            min: FusionVector::new(f32::MAX, f32::MAX, f32::MAX),
            max: FusionVector::new(f32::MIN, f32::MIN, f32::MIN),
        }
    }

    fn add(&mut self, gyr: FusionVector) -> Option<FusionVector> {
        let min = FusionVector::new(self.min.x.min(gyr.x), self.min.y.min(gyr.y), self.min.z.min(gyr.z));
        let max = FusionVector::new(self.max.x.max(gyr.x), self.max.y.max(gyr.y), self.max.z.max(gyr.z));
        let spread = max - min;
        // non-still, reset the calibration window
        if spread.x > CALIBRATION_DPS_LIMIT || spread.y > CALIBRATION_DPS_LIMIT || spread.z > CALIBRATION_DPS_LIMIT {
            *self = Self::new(self.window);
            return None;
        }
        self.samples += 1;
        self.sum += gyr;
        self.min = min;
        self.max = max;
        if self.samples >= self.window {
            Some(self.sum * (1.0 / self.samples as f32))
        } else {
            None
        }
    }
}

/// The air mouse state: orientation, and gyroscope bias
pub struct AirMouse {
    ahrs: FusionAhrs,
    /// runtime bias tracking, after the startup bias
    offset: FusionGyrOffset,
    calibration: Option<BiasCalibration>, // until complete
    bias: FusionVector, // the initial bias, then the result of bias calibration
    /// the horizontal axis across the pointing direction (to the right)
    right: FusionVector,
}

/// The pointing direction, in the device frame
const FORWARD: FusionVector = FusionVector { x: 1.0, y: 0.0, z: 0.0 };

impl AirMouse {
    /// `sample_rate_hz`: the nominal sample rate. `gyr_range_dps`: the gyroscope full scale.
    /// `bias_dps`: the gyroscope bias to use until calibrated, in the device frame.
    pub fn new(sample_rate_hz: u32, gyr_range_dps: f32, bias_dps: [f32; 3]) -> Self {
        let [x, y, z] = bias_dps;
        let mut ahrs = FusionAhrs::new();
        let mut settings = FusionAhrsSettings::new();
        settings.convention = FusionConvention::NWU; // gravity reads as up, like the accelerometer
        settings.gyr_range = gyr_range_dps;
        settings.acc_rejection = 10.0; // degrees: ignore the accelerometer while it is mostly hand motion
        settings.recovery_trigger_period = 5 * sample_rate_hz as i32;
        ahrs.update_settings(settings);
        Self {
            ahrs,
            offset: FusionGyrOffset::new(sample_rate_hz),
            calibration: Some(BiasCalibration::new(((sample_rate_hz as f32 * CALIBRATION_S) as u32).max(1))),
            bias: FusionVector::new(x, y, z),
            right: FusionVector::new(0.0, -1.0, 0.0),
        }
    }

    /// The gyroscope bias, in degrees per second in the device frame: the initial bias, until updated once
    /// by the startup calibration. Excludes the runtime tracking.
    pub fn bias_dps(&self) -> [f32; 3] {
        [self.bias.x, self.bias.y, self.bias.z]
    }

    /// Updates with a sample: `gyr_dps` the rotation rate in degrees per second, `acc_g` the
    /// acceleration in g, both in the device frame, `dt_s` the seconds since the previous sample.
    /// Uses the initial bias until the device is still for long enough to complete bias calibration.
    pub fn update(&mut self, gyr_dps: [f32; 3], acc_g: [f32; 3], dt_s: f32) -> AirMouseRates {
        let [x, y, z] = gyr_dps;
        let raw = FusionVector::new(x, y, z);
        let [x, y, z] = acc_g;
        let acc = FusionVector::new(x, y, z);
        let dt_s = dt_s.clamp(0.0, 0.1); // the first sample, or a stall, is no long rotation

        let gyr = if let Some(calibration) = &mut self.calibration {
            if let Some(bias) = calibration.add(raw) {
                self.bias = bias;
                self.calibration = None;
            }
            raw - self.bias
        } else {
            self.offset.update(raw - self.bias)
        };
        self.ahrs.update_no_mag(gyr, acc, dt_s);

        let up = self.ahrs.calculate_half_gravity().normalize();
        let right = FORWARD.cross_product(&up);
        if right.magnitude() >= MIN_HORIZONTAL * MIN_HORIZONTAL {
            self.right = right.normalize(); // FusionVector::magnitude is squared
        }
        let ahead = up.cross_product(&self.right).normalize();

        // right-handed: positive yaw about up turns left, positive pitch about right raises the
        // nose, positive roll about ahead lowers the right side
        AirMouseRates {
            x: normalize(-gyr.dot_product(&up)),
            y: normalize(-gyr.dot_product(&self.right)),
            roll: normalize(gyr.dot_product(&ahead)),
        }
    }
}

/// A rotation rate, in degrees per second, as an analog axis: the deadzone removed, then
/// [`FULL_RATE_DPS`] is full deflection
pub fn normalize(dps: f32) -> I1F15 {
    let magnitude = if dps < 0.0 { -dps } else { dps } - DEADZONE_DPS;
    if magnitude <= 0.0 {
        return I1F15::ZERO;
    }
    let rate = magnitude / (FULL_RATE_DPS - DEADZONE_DPS);
    I1F15::saturating_from_num(if dps < 0.0 { -rate } else { rate })
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE_HZ: u32 = 104;
    const DT: f32 = 1.0 / RATE_HZ as f32;

    const BIAS: [f32; 3] = [2.0, -1.5, 0.7]; // for calibration tests
    const LEVEL: [f32; 3] = [0.0, 0.0, 1.0];

    fn v(a: [f32; 3]) -> FusionVector {
        FusionVector::new(a[0], a[1], a[2])
    }

    fn a(v: FusionVector) -> [f32; 3] {
        [v.x, v.y, v.z]
    }

    /// Sensor-frame up, rolled `roll_deg` right about the forward (x) axis
    fn rolled_up(roll_deg: f32) -> FusionVector {
        let r = roll_deg.to_radians();
        FusionVector::new(0.0, r.sin(), r.cos())
    }

    /// An air mouse held still, rolled `roll_deg`, until it is calibrated and settled. No bias:
    /// that is for the calibration tests.
    fn settled(roll_deg: f32) -> (AirMouse, FusionVector) {
        let up = rolled_up(roll_deg);
        let mut air = AirMouse::new(RATE_HZ, 500.0, [0.0; 3]);
        for i in 0..(3 * RATE_HZ) {
            let noise = if i % 2 == 0 { 0.2 } else { -0.2 };
            let rates = air.update([noise, -noise, noise], a(up), DT);
            assert_eq!(
                rates.x.abs() + rates.y.abs() + rates.roll.abs(),
                I1F15::ZERO,
                "noise must be in the deadzone"
            );
        }
        assert!(air.calibration.is_none());
        (air, up)
    }

    /// Rates of one sample rotating at `gyr` while gravity reads `up`
    fn rotate(air: &mut AirMouse, gyr: FusionVector, up: FusionVector) -> AirMouseRates {
        air.update(a(gyr), a(up), DT)
    }

    fn approx(actual: I1F15, expected: f32) {
        assert!(
            actual.dist(I1F15::saturating_from_num(expected)) < I1F15::lit("0.01"),
            "{actual} != {expected}"
        );
    }

    /// The normalized rate of 100 dps
    const R100: f32 = (100.0 - DEADZONE_DPS) / (FULL_RATE_DPS - DEADZONE_DPS);

    #[test]
    fn initial_bias_until_calibrated_still() {
        let mut air = AirMouse::new(RATE_HZ, 500.0, BIAS);
        for i in 0..(4 * RATE_HZ) {
            // waving around: never still
            let yaw = if (i / 25) % 2 == 0 { 100.0 } else { -100.0 };
            let rates = air.update(a(v(BIAS) + v(LEVEL) * -yaw), LEVEL, DT);
            approx(rates.x, R100.copysign(yaw));
            approx(rates.y, 0.0);
            approx(rates.roll, 0.0);
        }
        assert_eq!(air.bias_dps(), BIAS);
    }

    #[test]
    fn calibrates_once_still_after_motion() {
        let mut air = AirMouse::new(RATE_HZ, 500.0, [0.0; 3]);
        // moving for a while, ending mid-window
        for i in 0..RATE_HZ {
            let yaw = if (i / 25) % 2 == 0 { 10.0 } else { -10.0 };
            air.update([0.0, 0.0, yaw], LEVEL, DT);
        }
        // calibrated after one window of stillness, not more
        let window = (RATE_HZ as f32 * CALIBRATION_S) as u32;
        for _ in 0..(window + 1) {
            assert_eq!(air.bias_dps(), [0.0; 3]);
            air.update(BIAS, LEVEL, DT);
        }
        assert!((v(air.bias_dps()) - v(BIAS)).magnitude() < 0.01);

        // no rotation with bias is no rotation
        assert_eq!(air.update(BIAS, LEVEL, DT), AirMouseRates::default());

        // turning with bias results in bias subtracted out
        let rates = air.update(a(v(BIAS) + v(LEVEL) * -100.0), LEVEL, DT);
        approx(rates.x, R100);
        approx(rates.y, 0.0);
        approx(rates.roll, 0.0);
    }

    #[test]
    fn yaw_pitch_and_roll_follow_the_hand_at_any_roll() {
        for roll_deg in [0.0, 45.0, -45.0, 90.0] {
            let (mut air, up) = settled(roll_deg);
            let forward = FORWARD;
            let right = forward.cross_product(&up).normalize();

            // turning right: negative about up
            let rates = rotate(&mut air, up * -100.0, up);
            approx(rates.x, R100);
            approx(rates.y, 0.0);
            approx(rates.roll, 0.0);

            // nose up: positive about right, so the cursor goes up
            let rates = rotate(&mut air, right * 100.0, up);
            approx(rates.x, 0.0);
            approx(rates.y, -R100);
            approx(rates.roll, 0.0);

            // rolling right: positive about forward
            let rates = rotate(&mut air, forward * 100.0, up);
            approx(rates.x, 0.0);
            approx(rates.y, 0.0);
            approx(rates.roll, R100);
        }
    }

    #[test]
    fn pointing_down_keeps_pitch() {
        // pointing 30 degrees down: up tilts towards forward in the sensor frame
        let up = FusionVector::new(30f32.to_radians().sin(), 0.0, 30f32.to_radians().cos());
        let mut air = AirMouse::new(RATE_HZ, 500.0, [0.0; 3]);
        for _ in 0..(5 * RATE_HZ) {
            air.update([0.0; 3], a(up), DT);
        }
        let right = FORWARD.cross_product(&up).normalize();
        let rates = rotate(&mut air, up * -100.0, up);
        approx(rates.x, R100);
        approx(rates.y, 0.0);
        let rates = rotate(&mut air, right * 100.0, up);
        approx(rates.y, -R100);
    }

    #[test]
    fn normalization() {
        assert_eq!(normalize(0.0), I1F15::ZERO);
        assert_eq!(normalize(DEADZONE_DPS), I1F15::ZERO);
        assert_eq!(normalize(-DEADZONE_DPS), I1F15::ZERO);
        approx(normalize(FULL_RATE_DPS), 1.0);
        approx(normalize(-FULL_RATE_DPS), -1.0);
        approx(normalize(100.0), R100);
        assert_eq!(normalize(1000.0), I1F15::MAX);
        assert_eq!(normalize(-1000.0), I1F15::MIN);
    }
}
