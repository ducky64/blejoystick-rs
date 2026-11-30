//! Analog axis calibration: an [`AxisCalibration`] maps raw ADC readings to a linear axis, and is
//! built from [`AxisAccum`] measurements, first of the center at rest, then of the limits over a
//! sweep.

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
        Self {
            sum: U16F16::ZERO,
            count: 0,
            min: U0F16::MAX,
            max: U0F16::MIN,
        }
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
        Self {
            center: U0F16::lit("0.5"),
            center_zone: U0F16::ZERO,
            fullscale: U0F16::lit("0.5"),
        }
    }
}

impl AxisCalibration {
    /// With the center and center zone measured at rest. Unchanged without readings.
    pub fn with_center(self, accum: &AxisAccum) -> Self {
        let Some(center) = accum.average() else { return self };
        let center_zone = accum.max.saturating_sub(center).max(center.saturating_sub(accum.min));
        Self {
            center,
            center_zone,
            ..self
        }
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
        Self {
            fullscale: accum.max.saturating_sub(accum.min),
            ..self
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    fn n(value: &str) -> U0F16 {
        U0F16::lit(value)
    }

    fn accum(values: &[&str]) -> AxisAccum {
        let mut accum = AxisAccum::default();
        for value in values {
            accum.add(n(value));
        }
        accum
    }

    #[test]
    fn accum_statistics() {
        assert_eq!(AxisAccum::default().average(), None);
        let accum = accum(&["0.25", "0.5", "0.75"]);
        assert_eq!(accum.count, 3);
        assert_eq!(accum.min, n("0.25"));
        assert_eq!(accum.max, n("0.75"));
        assert_eq!(accum.average(), Some(n("0.5")));
    }

    #[test]
    fn center_and_center_zone() {
        let cal = AxisCalibration::default().with_center(&accum(&["0.375", "0.5", "0.625"]));
        assert_eq!(cal.center, n("0.5"));
        assert_eq!(cal.center_zone, n("0.125"));

        // the larger side: average 0.53125, max - center = 0.09375 > center - min = 0.03125
        let cal = AxisCalibration::default().with_center(&accum(&["0.5", "0.5", "0.5", "0.625"]));
        assert_eq!(cal.center, n("0.53125"));
        assert_eq!(cal.center_zone, n("0.09375"));

        assert_eq!(
            cal.with_center(&AxisAccum::default()),
            cal,
            "unchanged without readings"
        );
    }

    #[test]
    fn bipolar_limits_use_smaller_side() {
        // center 0.5: 0.25 below, 0.375 above
        let cal = AxisCalibration::default().with_limits(&accum(&["0.25", "0.875"]));
        assert_eq!(cal.fullscale, n("0.25"));
        assert_eq!(cal.scale(n("0.25")), I1F15::MIN);
        assert_eq!(cal.scale(n("0.75")), I1F15::MAX);
        assert_eq!(cal.scale(n("0.875")), I1F15::MAX, "the longer side saturates");

        assert_eq!(
            cal.with_limits(&AxisAccum::default()),
            cal,
            "unchanged without readings"
        );
    }

    #[test]
    fn unipolar_limits_use_whole_span() {
        // either direction of travel from rest: full deflection is a full scale either way
        let up = AxisCalibration {
            center: n("0.25"),
            ..Default::default()
        }
        .with_limits_unipolar(&accum(&["0.25", "0.75"]));
        assert_eq!(up.fullscale, n("0.5"));
        assert_eq!(up.scale(n("0.25")), I1F15::ZERO);
        assert_eq!(up.scale(n("0.75")), I1F15::MAX);

        let down = AxisCalibration {
            center: n("0.75"),
            ..Default::default()
        }
        .with_limits_unipolar(&accum(&["0.25", "0.75"]));
        assert_eq!(down.fullscale, n("0.5"));
        assert_eq!(down.scale(n("0.25")), I1F15::MIN);

        assert_eq!(
            up.with_limits_unipolar(&AxisAccum::default()),
            up,
            "unchanged without readings"
        );
    }

    #[test]
    fn deadzone_is_center_zone_plus_5_percent() {
        let cal = AxisCalibration {
            center: n("0.5"),
            center_zone: n("0.125"),
            fullscale: n("0.25"),
        };
        // 0.25 / 20 = 819 LSB, truncated
        let deadzone = n("0.125") + U0F16::from_bits(819);
        assert_eq!(cal.deadzone(), deadzone);
        assert_eq!(cal.scale(n("0.5") + deadzone), I1F15::ZERO);
        assert_eq!(cal.scale(n("0.5") - deadzone), I1F15::ZERO);
        assert!(cal.scale(n("0.5") + deadzone + U0F16::DELTA) > I1F15::ZERO);
        assert!(cal.scale(n("0.5") - deadzone - U0F16::DELTA) < I1F15::ZERO);
    }

    #[test]
    fn zero_fullscale_does_not_panic() {
        let cal = AxisCalibration::default().with_limits(&accum(&["0.5"]));
        assert_eq!(cal.fullscale, U0F16::ZERO);
        assert_eq!(cal.scale(n("0.75")), I1F15::MAX);
    }
}
