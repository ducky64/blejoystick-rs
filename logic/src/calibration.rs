//! Joystick and trigger calibration: a [`Calibration`] maps raw ADC readings to linear axes, and is
//! built from [`CalibrationProgress`] measurements, first of the center at rest, then of the
//! limits over a sweep.

use fixed::types::{I1F15, U0F16, U16F16};

use crate::scale_bipolar;

/// Running statistics of one axis' raw readings
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AxisAccum {
    pub sum: U16F16,
    pub count: u16,
    pub min: U0F16,
    pub max: U0F16,
}

impl Default for AxisAccum {
    fn default() -> Self {
        Self { sum: U16F16::ZERO, count: 0, min: U0F16::MAX, max: U0F16::MIN }
    }
}

impl AxisAccum {
    pub fn add(&mut self, value: U0F16) {
        self.sum = self.sum.saturating_add(U16F16::from_num(value));
        self.count = self.count.saturating_add(1);
        self.min = self.min.min(value);
        self.max = self.max.max(value);
    }

    /// The mean reading, `None` without readings
    pub fn average(&self) -> Option<U0F16> {
        (self.count > 0).then(|| U0F16::saturating_from_num(self.sum / u32::from(self.count)))
    }
}

/// Running statistics of the raw readings of all axes, in `[x, y, trig]` order
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CalibrationProgress {
    pub axes: [AxisAccum; 3],
}

impl CalibrationProgress {
    pub fn add(&mut self, raw: [U0F16; 3]) {
        for (axis, value) in self.axes.iter_mut().zip(raw) {
            axis.add(value);
        }
    }
}

/// The calibration of one axis, in ADC full scale units
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AxisCalibration {
    /// reading at rest
    pub center: U0F16,
    /// half-span of the readings at rest, as noise around the center
    pub center_zone: U0F16,
    /// half-span to full deflection, including the deadzone
    pub fullscale: U0F16,
}

impl Default for AxisCalibration {
    fn default() -> Self {
        Self { center: U0F16::lit("0.5"), center_zone: U0F16::ZERO, fullscale: U0F16::lit("0.5") }
    }
}

impl AxisCalibration {
    /// With the center and center zone measured at rest. Unchanged without readings.
    pub fn with_center(self, accum: &AxisAccum) -> Self {
        let Some(center) = accum.average() else { return self };
        let center_zone = accum.max.saturating_sub(center).max(center.saturating_sub(accum.min));
        Self { center, center_zone, ..self }
    }

    /// With the fullscale measured over a sweep both ways: the smaller side, so both directions
    /// reach full deflection. Unchanged without readings.
    pub fn with_limits(self, accum: &AxisAccum) -> Self {
        if accum.count == 0 {
            return self;
        }
        let fullscale = accum
            .max
            .saturating_sub(self.center)
            .min(self.center.saturating_sub(accum.min));
        Self { fullscale, ..self }
    }

    /// With the fullscale measured over a sweep one way (the trigger): the whole span, so the
    /// absolute value of [`Self::scale`] reaches full deflection. Unchanged without readings.
    pub fn with_limits_unipolar(self, accum: &AxisAccum) -> Self {
        if accum.count == 0 {
            return self;
        }
        Self { fullscale: accum.max.saturating_sub(accum.min), ..self }
    }

    /// Half-span around the center that reads as zero: the center zone plus 5% of the fullscale
    pub fn deadzone(self) -> U0F16 {
        self.center_zone.saturating_add(self.fullscale / 20)
    }

    /// Maps a raw reading to [-1, 1)
    pub fn scale(self, adc: U0F16) -> I1F15 {
        scale_bipolar(adc, self.center, self.fullscale, self.deadzone())
    }
}

/// The calibration of all axes
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Calibration {
    pub x: AxisCalibration,
    pub y: AxisCalibration,
    pub trig: AxisCalibration,
}

impl Calibration {
    pub fn with_center(self, progress: &CalibrationProgress) -> Self {
        let [x, y, trig] = &progress.axes;
        Self { x: self.x.with_center(x), y: self.y.with_center(y), trig: self.trig.with_center(trig) }
    }

    pub fn with_limits(self, progress: &CalibrationProgress) -> Self {
        let [x, y, trig] = &progress.axes;
        Self {
            x: self.x.with_limits(x),
            y: self.y.with_limits(y),
            trig: self.trig.with_limits_unipolar(trig),
        }
    }

    /// Maps raw `[x, y, trig]` readings to linear axes: x and y in [-1, 1), the trigger in [0, 1)
    pub fn apply(&self, raw: [U0F16; 3]) -> [I1F15; 3] {
        let [x, y, trig] = raw;
        [self.x.scale(x), self.y.scale(y), self.trig.scale(trig).saturating_abs()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn accum(values: &[f32]) -> AxisAccum {
        let mut accum = AxisAccum::default();
        for v in values {
            accum.add(U0F16::from_num(*v));
        }
        accum
    }

    fn close(a: impl Into<f64>, b: f64) -> bool {
        (a.into() - b).abs() < 0.001
    }

    #[test]
    fn average() {
        assert_eq!(AxisAccum::default().average(), None);
        assert!(close(accum(&[0.4, 0.5, 0.6]).average().unwrap().to_num::<f64>(), 0.5));
    }

    #[test]
    fn center_zone_from_rest() {
        let cal = AxisCalibration::default().with_center(&accum(&[0.44, 0.45, 0.47]));
        assert!(close(cal.center.to_num::<f64>(), 0.4533));
        // max - center = 0.0167 > center - min = 0.0133
        assert!(close(cal.center_zone.to_num::<f64>(), 0.0167));
        // without readings, unchanged
        assert_eq!(cal.with_center(&AxisAccum::default()), cal);
    }

    #[test]
    fn symmetric_limits_use_smaller_side() {
        let cal = AxisCalibration::default()
            .with_center(&accum(&[0.5]))
            .with_limits(&accum(&[0.5, 0.2, 0.9]));
        assert!(close(cal.fullscale.to_num::<f64>(), 0.3));
        // the shorter side reaches full deflection, the longer saturates
        assert_eq!(cal.scale(U0F16::from_num(0.2)), I1F15::MIN);
        assert_eq!(cal.scale(U0F16::from_num(0.85)), I1F15::MAX);
    }

    #[test]
    fn deadzone_is_center_zone_plus_5_percent() {
        let cal = AxisCalibration::default()
            .with_center(&accum(&[0.49, 0.51]))
            .with_limits(&accum(&[0.1, 0.9]));
        assert!(close(cal.center_zone.to_num::<f64>(), 0.01));
        assert!(close(cal.fullscale.to_num::<f64>(), 0.4));
        assert!(close(cal.deadzone().to_num::<f64>(), 0.01 + 0.02));
        assert_eq!(cal.scale(U0F16::from_num(0.529)), I1F15::ZERO);
        assert_eq!(cal.scale(U0F16::from_num(0.471)), I1F15::ZERO);
        assert!(cal.scale(U0F16::from_num(0.54)) > I1F15::ZERO);
    }

    #[test]
    fn trigger_span_and_abs_both_directions() {
        for (rest, pulled) in [(0.55, 0.75), (0.55, 0.35)] {
            let progress = |values: &[f32]| CalibrationProgress {
                axes: [accum(&[0.5]), accum(&[0.5]), accum(values)],
            };
            let cal = Calibration::default()
                .with_center(&progress(&[rest]))
                .with_limits(&progress(&[rest, pulled]));
            assert!(close(cal.trig.fullscale.to_num::<f64>(), 0.2));
            let [_, _, at_rest] = cal.apply([U0F16::from_num(0.5), U0F16::from_num(0.5), U0F16::from_num(rest)]);
            let [_, _, full] = cal.apply([U0F16::from_num(0.5), U0F16::from_num(0.5), U0F16::from_num(pulled)]);
            assert_eq!(at_rest, I1F15::ZERO);
            assert_eq!(full, I1F15::MAX);
        }
    }

    #[test]
    fn degenerate_calibration_does_not_panic() {
        let cal = AxisCalibration::default()
            .with_center(&accum(&[0.5]))
            .with_limits(&accum(&[0.5]));
        assert_eq!(cal.fullscale, U0F16::ZERO);
        let _ = cal.scale(U0F16::from_num(0.9));
    }
}
