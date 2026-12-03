//! Analog axis calibration: a [`Scaling`] maps raw ADC readings to a linear axis, and is built
//! from measurements of the center at rest, then of the limits over a sweep.
//!
//! A [`Coupling`] removes one axis' linear contribution from another axis' reading (the stick
//! magnets' from the trigger sensor), before that axis' own scaling. It is the least squares slope
//! from a sweep of the source axis with the affected axis at rest.
//!
//! Each is measured with its own accumulator, created by [`Scaling::accum`] and
//! [`Coupling::accum`]: callers only feed it readings, and pass it back to fit.

use fixed::types::{I16F16, I1F15, U0F16, U16F16};

use crate::scale_bipolar;

/// Running statistics of one axis' raw readings, for fitting a [`Scaling`]. Created by
/// [`Scaling::accum`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ScalingAccum {
    sum: U16F16,
    count: u16,
    min: U0F16,
    max: U0F16,
}

impl ScalingAccum {
    pub fn add(&mut self, value: U0F16) {
        self.sum = self.sum.saturating_add(U16F16::from_num(value));
        self.count = self.count.saturating_add(1);
        self.min = self.min.min(value);
        self.max = self.max.max(value);
    }

    /// The mean reading, `None` without readings
    fn average(&self) -> Option<U0F16> {
        (self.count > 0).then(|| U0F16::saturating_from_num(self.sum / u32::from(self.count)))
    }
}

/// The linear calibration of one axis, from raw readings to deflection, in ADC full scale units
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Scaling {
    /// reading at rest
    pub center: U0F16,
    /// half-span of the readings at rest, as noise around the center
    pub center_zone: U0F16,
    /// half-span to full deflection, including the deadzone
    pub fullscale: U0F16,
}

impl Default for Scaling {
    fn default() -> Self {
        Self {
            center: U0F16::lit("0.5"),
            center_zone: U0F16::ZERO,
            fullscale: U0F16::lit("0.5"),
        }
    }
}

impl Scaling {
    /// An empty accumulator, to measure the center or limits for [`Self::with_center`],
    /// [`Self::with_limits`] or [`Self::with_limits_unipolar`]
    pub fn accum(&self) -> ScalingAccum {
        ScalingAccum {
            sum: U16F16::ZERO,
            count: 0,
            min: U0F16::MAX,
            max: U0F16::MIN,
        }
    }

    /// With the center and center zone measured at rest. Unchanged without readings.
    pub fn with_center(self, accum: &ScalingAccum) -> Self {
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
    pub fn with_limits(self, accum: &ScalingAccum) -> Self {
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
    pub fn with_limits_unipolar(self, accum: &ScalingAccum) -> Self {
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

/// Running sums for fitting a [`Coupling`], over a sweep of the source with the target at rest.
/// Created by [`Coupling::accum`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CouplingAccum {
    source_center: U0F16,
    target_center: U0F16,
    count: u16,
    sum_source: I16F16,
    sum_target: I16F16,
    sum_source_source: I16F16,
    sum_source_target: I16F16,
}

impl CouplingAccum {
    pub fn add(&mut self, source: U0F16, target: U0F16) {
        if self.count >= u16::MAX {
            return; // the sums of squares could overflow
        }
        let source = delta(source, self.source_center);
        let target = delta(target, self.target_center);
        self.count += 1;
        self.sum_source += source;
        self.sum_target += target;
        self.sum_source_source += source * source;
        self.sum_source_target += source * target;
    }
}

/// How much one axis affects another, `target_observed = target + gain * (source - source_center)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Coupling {
    pub gain: I16F16,
}

impl Coupling {
    /// An empty accumulator for [`Self::with_fit`], with readings taken from the source and target
    /// axes' centers
    pub fn accum(source: &Scaling, target: &Scaling) -> CouplingAccum {
        CouplingAccum {
            source_center: source.center,
            target_center: target.center,
            count: 0,
            sum_source: I16F16::ZERO,
            sum_target: I16F16::ZERO,
            sum_source_source: I16F16::ZERO,
            sum_source_target: I16F16::ZERO,
        }
    }

    /// Calculates the coupling from accumulated samples using least-squares slope fit.
    pub fn with_fit(self, accum: &CouplingAccum) -> Self {
        if accum.count == 0 {
            return self;
        }
        let count = i32::from(accum.count);
        // Variation on https://en.wikipedia.org/wiki/Simple_linear_regression#Expanded_formulas with counts factored out to avoid overflow
        let covariance = accum.sum_source_target - accum.sum_source * (accum.sum_target / count);
        let variance = accum.sum_source_source - accum.sum_source * (accum.sum_source / count);
        if variance <= I16F16::ZERO {
            return self; // nothing moved, unchanged
        }
        Self {
            gain: covariance.saturating_div(variance),
        }
    }

    /// Apply the coupling correction, returning the target with the source's contribution removed.
    pub fn correct(self, target: U0F16, source: U0F16, source_scaling: &Scaling) -> U0F16 {
        let contribution = self.gain.saturating_mul(delta(source, source_scaling.center));
        U0F16::saturating_from_num(I16F16::from_num(target).saturating_sub(contribution))
    }
}

fn delta(value: U0F16, center: U0F16) -> I16F16 {
    I16F16::from_num(value) - I16F16::from_num(center)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn n(value: &str) -> U0F16 {
        U0F16::lit(value)
    }

    fn accum(values: &[&str]) -> ScalingAccum {
        let mut accum = Scaling::default().accum();
        for value in values {
            accum.add(n(value));
        }
        accum
    }

    #[test]
    fn accum_statistics() {
        assert_eq!(Scaling::default().accum().average(), None);
        let accum = accum(&["0.25", "0.5", "0.75"]);
        assert_eq!(accum.count, 3);
        assert_eq!(accum.min, n("0.25"));
        assert_eq!(accum.max, n("0.75"));
        assert_eq!(accum.average(), Some(n("0.5")));
    }

    #[test]
    fn center_and_center_zone() {
        let cal = Scaling::default().with_center(&accum(&["0.375", "0.5", "0.625"]));
        assert_eq!(cal.center, n("0.5"));
        assert_eq!(cal.center_zone, n("0.125"));

        // the larger side: average 0.53125, max - center = 0.09375 > center - min = 0.03125
        let cal = Scaling::default().with_center(&accum(&["0.5", "0.5", "0.5", "0.625"]));
        assert_eq!(cal.center, n("0.53125"));
        assert_eq!(cal.center_zone, n("0.09375"));

        assert_eq!(
            cal.with_center(&Scaling::default().accum()),
            cal,
            "unchanged without readings"
        );
    }

    #[test]
    fn bipolar_limits_use_smaller_side() {
        // center 0.5: 0.25 below, 0.375 above
        let cal = Scaling::default().with_limits(&accum(&["0.25", "0.875"]));
        assert_eq!(cal.fullscale, n("0.25"));
        assert_eq!(cal.scale(n("0.25")), I1F15::MIN);
        assert_eq!(cal.scale(n("0.75")), I1F15::MAX);
        assert_eq!(cal.scale(n("0.875")), I1F15::MAX, "the longer side saturates");

        assert_eq!(
            cal.with_limits(&Scaling::default().accum()),
            cal,
            "unchanged without readings"
        );
    }

    #[test]
    fn unipolar_limits_use_whole_span() {
        // either direction of travel from rest: full deflection is a full scale either way
        let up = Scaling {
            center: n("0.25"),
            ..Default::default()
        }
        .with_limits_unipolar(&accum(&["0.25", "0.75"]));
        assert_eq!(up.fullscale, n("0.5"));
        assert_eq!(up.scale(n("0.25")), I1F15::ZERO);
        assert_eq!(up.scale(n("0.75")), I1F15::MAX);

        let down = Scaling {
            center: n("0.75"),
            ..Default::default()
        }
        .with_limits_unipolar(&accum(&["0.25", "0.75"]));
        assert_eq!(down.fullscale, n("0.5"));
        assert_eq!(down.scale(n("0.25")), I1F15::MIN);

        assert_eq!(
            up.with_limits_unipolar(&Scaling::default().accum()),
            up,
            "unchanged without readings"
        );
    }

    #[test]
    fn deadzone_is_center_zone_plus_5_percent() {
        let cal = Scaling {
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
        let cal = Scaling::default().with_limits(&accum(&["0.5"]));
        assert_eq!(cal.fullscale, U0F16::ZERO);
        assert_eq!(cal.scale(n("0.75")), I1F15::MAX);
    }

    fn coupling_accum(points: &[(&str, &str)]) -> CouplingAccum {
        let mut accum = Coupling::accum(&Scaling::default(), &Scaling::default());
        for (source, target) in points {
            accum.add(n(source), n(target));
        }
        accum
    }

    #[test]
    fn coupling_fit() {
        // target = 0.5625 + (1/8 * dsource)
        let accum = coupling_accum(&[("0.25", "0.53125"), ("0.5", "0.5625"), ("0.75", "0.59375")]);
        assert_eq!(Coupling::default().with_fit(&accum).gain, I16F16::lit("0.125"));

        // target = 0.5625 - (1/4 * dsource), with the source readings off center on average
        let accum = coupling_accum(&[("0.25", "0.625"), ("0.5", "0.5625"), ("0.75", "0.5"), ("0.75", "0.5")]);
        assert_eq!(Coupling::default().with_fit(&accum).gain, I16F16::lit("-0.25"));
    }

    #[test]
    fn coupling_fit_per_source_axis() {
        // target = 0.5625 + (1/8 * dx) - (1/4 * dy), over a grid where x and y are uncorrelated
        let grid = [
            ("0.25", "0.25", "0.59375"),
            ("0.5", "0.25", "0.625"),
            ("0.75", "0.25", "0.65625"),
            ("0.25", "0.5", "0.53125"),
            ("0.5", "0.5", "0.5625"),
            ("0.75", "0.5", "0.59375"),
            ("0.25", "0.75", "0.46875"),
            ("0.5", "0.75", "0.5"),
            ("0.75", "0.75", "0.53125"),
        ];
        let x = coupling_accum(&grid.map(|(x, _, t)| (x, t)));
        let y = coupling_accum(&grid.map(|(_, y, t)| (y, t)));
        let x = Coupling::default().with_fit(&x);
        let y = Coupling::default().with_fit(&y);
        assert_eq!(x.gain, I16F16::lit("0.125"));
        assert_eq!(y.gain, I16F16::lit("-0.25"));

        // correcting for both leaves the target at rest
        for (sx, sy, t) in grid {
            let t = x.correct(n(t), n(sx), &Scaling::default());
            assert_eq!(y.correct(t, n(sy), &Scaling::default()), n("0.5625"));
        }
    }

    #[test]
    fn coupling_fit_unchanged_without_source_motion() {
        let coupling = Coupling {
            gain: I16F16::lit("0.125"),
        };
        let empty = Coupling::accum(&Scaling::default(), &Scaling::default());
        assert_eq!(coupling.with_fit(&empty), coupling, "without readings");
        let still = coupling_accum(&[("0.25", "0.5"), ("0.25", "0.625")]);
        assert_eq!(coupling.with_fit(&still), coupling, "source at one reading");
    }

    #[test]
    fn coupling_correct() {
        assert_eq!(
            Coupling::default().correct(n("0.5"), n("0.75"), &Scaling::default()),
            n("0.5"),
            "zero is identity"
        );

        let coupling = Coupling {
            gain: I16F16::lit("0.5"),
        };
        assert_eq!(coupling.correct(n("0.5"), n("0.75"), &Scaling::default()), n("0.375"));
        assert_eq!(
            coupling.correct(n("0.0625"), n("0.75"), &Scaling::default()),
            U0F16::ZERO,
            "saturates"
        );
    }
}
