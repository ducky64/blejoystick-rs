use fixed::types::{I16F16, I32F32};

/// Turns a rate (eg, from a joystick deflection) into whole output ticks per update (eg, mouse
/// movement), carrying the fraction over to the next update.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RelativeAccumulator {
    accum: I16F16,
}

impl RelativeAccumulator {
    /// `rate`: output ticks per second. Ticks past the `i8` range are dropped, not carried over.
    pub fn update(&mut self, rate: I16F16, dt_ms: u64) -> i8 {
        // wider, as dt_ms / 1000 isn't exact in I16F16
        let ticks =
            I32F32::from_num(rate).saturating_mul_int(dt_ms.min(i64::MAX as u64) as i64) / 1000;
        self.accum = self
            .accum
            .saturating_add(I16F16::saturating_from_num(ticks));
        let output = self.accum.saturating_to_num::<i8>(); // floor
        self.accum = self.accum.frac();
        output
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rate: I16F16, dt_ms: u64, updates: usize) -> Vec<i8> {
        let mut accum = RelativeAccumulator::default();
        (0..updates).map(|_| accum.update(rate, dt_ms)).collect()
    }

    #[test]
    fn whole_ticks() {
        assert_eq!(run(I16F16::from_num(63), 1000, 2), [63, 63]);
        assert_eq!(run(I16F16::ZERO, 1000, 2), [0, 0]);
    }

    #[test]
    fn carries_fractions() {
        // 0.25 ticks per update, either way
        assert_eq!(run(I16F16::from_num(5), 50, 8), [0, 0, 0, 1, 0, 0, 0, 1]);
        assert_eq!(run(I16F16::from_num(-5), 50, 8), [-1, 0, 0, 0, -1, 0, 0, 0]);
    }

    #[test]
    fn saturates_without_windup() {
        let mut accum = RelativeAccumulator::default();
        assert_eq!(accum.update(I16F16::from_num(1000), 1000), i8::MAX);
        assert_eq!(accum.update(I16F16::ZERO, 1000), 0);
        assert_eq!(accum.update(I16F16::from_num(-1000), 1000), i8::MIN);
        assert_eq!(accum.update(I16F16::ZERO, 1000), 0);
    }
}
