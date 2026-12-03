#![cfg_attr(not(test), no_std)]

mod accumulator;
mod calibration;
mod consumer;
mod keyboard;
mod layers;
mod motion;
mod mouse;
pub mod report_map;

pub use accumulator::RelativeAccumulator;
pub use calibration::{Coupling, CouplingAccum, Scaling, ScalingAccum};
pub use consumer::ConsumerReport;
pub use keyboard::KeyboardReport;
pub use layers::{KeyId, LayerKey, LayerState, Resolver, MAX_LAYERS};
pub use motion::{AirMouse, AirMouseRates, DEADZONE_DPS, FULL_RATE_DPS};
pub use mouse::{top_speed, MouseAccumulator, MouseReport, MouseSpeed};

use fixed::types::{I16F16, I1F15, U0F16};

/// The absolute rate from which a keycode is held: half deflection either way, on an axis. A key
/// press is a rate of 1.
pub const PRESS_THRESHOLD: I16F16 = I16F16::lit("0.5");

/// A sensitivity curve that is finer near the center but allows full range at max
pub fn sensitivity_mapping(input: I1F15) -> I1F15 {
    (input / 2).saturating_add(input.saturating_mul(input.saturating_abs() / 2))
}

pub fn scale_bipolar(adc: U0F16, center: U0F16, fullscale: U0F16, deadzone: U0F16) -> I1F15 {
    // takes a adc reading [0, 1) and maps it to a bipolar range [-1, 1), with a configurable center, full-scale, and deadzone
    // full-scale and deadzone are both half-span
    // convert everything to larger working type
    let adc = I16F16::from_num(adc);
    let center = I16F16::from_num(center);
    let fullscale = I16F16::from_num(fullscale);
    let deadzone = I16F16::from_num(deadzone);

    // at least one LSB, so a degenerate calibration saturates instead of dividing by zero
    let scale_except_deadzone = (fullscale - deadzone).max(I16F16::DELTA);
    let adc_offset = if adc > center + deadzone {
        adc - center - deadzone
    } else if adc < center - deadzone {
        adc - (center - deadzone)
    } else {
        I16F16::ZERO
    };
    I1F15::saturating_from_num(I16F16::saturating_div(adc_offset, scale_except_deadzone))
}

#[cfg(test)]
mod tests {
    #[allow(unused_imports)]
    use super::*;

    #[test]
    fn test_scale_bipolar() {
        const CENTER: U0F16 = U0F16::lit("0.5");
        const FULLSCALE: U0F16 = U0F16::lit("0.4");
        const DEADZONE: U0F16 = U0F16::lit("0.0");
        assert_eq!(
            scale_bipolar(U0F16::lit("0.5"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.0")
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.9"), CENTER, FULLSCALE, DEADZONE),
            I1F15::MAX
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.1"), CENTER, FULLSCALE, DEADZONE),
            I1F15::MIN
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.7"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.5")
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.3"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("-0.5")
        );

        // saturation behavior
        assert_eq!(
            scale_bipolar(U0F16::lit("0.95"), CENTER, FULLSCALE, DEADZONE),
            I1F15::MAX
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.05"), CENTER, FULLSCALE, DEADZONE),
            I1F15::MIN
        );
    }

    #[test]
    fn test_scale_bipolar_deadzone() {
        const CENTER: U0F16 = U0F16::lit("0.5");
        const FULLSCALE: U0F16 = U0F16::lit("0.4");
        const DEADZONE: U0F16 = U0F16::lit("0.1");
        assert_eq!(
            scale_bipolar(U0F16::lit("0.5"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.0")
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.6"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.0")
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.4"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.0")
        );
        assert_eq!(scale_bipolar(U0F16::MAX, CENTER, FULLSCALE, DEADZONE), I1F15::MAX);
        assert_eq!(scale_bipolar(U0F16::MIN, CENTER, FULLSCALE, DEADZONE), I1F15::MIN);
        assert_eq!(
            scale_bipolar(U0F16::lit("0.75"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("0.5")
        );
        assert_eq!(
            scale_bipolar(U0F16::lit("0.25"), CENTER, FULLSCALE, DEADZONE),
            I1F15::lit("-0.5")
        );
    }
}
