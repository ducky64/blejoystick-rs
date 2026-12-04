use crate::bus::{CalibrationState, GlobalBus, JoystickState};
use crate::input::{Axis, ANALOG_AXES};
use crate::prelude::*;

use fixed::types::U0F16;
use logic::{Coupling, Scaling};

use embassy_nrf::gpio::{Input, Output};
use embassy_nrf::saadc::Saadc;
use embassy_time::{Duration, Ticker, Timer};

use crate::SharedExpander;


// Index-able axis definitions
const X: usize = Axis::X as usize;
const Y: usize = Axis::Y as usize;
const TRIG: usize = Axis::Trigger as usize;
/// The stick axes, whose magnets couple into the trigger sensor
pub(crate) const STICK: [usize; 2] = [X, Y];

fn adc12_to_u0f16(adc: i16) -> U0F16 {
    // converts a unsigned raw 12-bit adc reading to U0F16, using the entire range
    U0F16::from_bits(((adc as u16) << 4) | ((adc as u16) >> 8))
}

// the ADC API seems to be a bit of a dumpster fire
// https://github.com/esp-rs/esp-hal/issues/449
// such that it was removed int he embedded hal 1.0 API
// https://github.com/rust-embedded/embedded-hal/pull/376
#[embassy_executor::task]
pub(crate) async fn joystick_task(
    bus: &'static GlobalBus,
    mut stick_gate: Output<'static>,
    mut trig_gate: Output<'static>,
    mut adc: Saadc<'static, 3>,
    stick_sw: Input<'static>,
    bumper: Input<'static>,
) {
    let josytick_state_sender = bus.joystick_state.sender();

    // calibration being measured, see [`CalibrationState`]: the bus state as of the last sample,
    // the readings in the current state, and the calibration measured so far
    let mut last_cal_state = CalibrationState::Idle;
    let mut cal_in_progress = [Scaling::default(); ANALOG_AXES];
    let mut cal_accum = cal_in_progress.map(|cal| cal.accum());
    let mut coupling_in_progress = [Coupling::default(); STICK.len()];
    let mut coupling_accum = STICK.map(|axis| Coupling::accum(&cal_in_progress[axis], &cal_in_progress[TRIG]));

    let mut ticker = Ticker::every(Duration::from_millis(50));

    loop {
        let mut buf = [0; 3];
        stick_gate.set_low();
        Timer::after_millis(3).await;
        trig_gate.set_low(); // A1304 has a shorter power on time
        Timer::after_micros(100).await;
        adc.sample(&mut buf).await;
        trig_gate.set_high();
        stick_gate.set_high();

        let raw = buf.map(adc12_to_u0f16);

        let cal_state = bus.calibration_state.try_get().unwrap_or_default();
        match (last_cal_state, cal_state) {
            (from, to) if from == to => {}
            (_, CalibrationState::MeasureCenter) => {
                cal_in_progress = [Scaling::default(); ANALOG_AXES];
                cal_accum = cal_in_progress.map(|cal| cal.accum());
                coupling_in_progress = [Coupling::default(); STICK.len()];
            }
            (CalibrationState::MeasureCenter, CalibrationState::MeasureStick) => {
                // latch center cal, measure stick limits and stick-to-trigger coupling
                for (cal, accum) in cal_in_progress.iter_mut().zip(&cal_accum) {
                    *cal = cal.with_center(accum);
                }
                info!("calibration: centers {}", cal_in_progress);
                coupling_accum = STICK.map(|axis| Coupling::accum(&cal_in_progress[axis], &cal_in_progress[TRIG]));
            }
            (CalibrationState::MeasureStick, CalibrationState::MeasureTrigger) => {
                // latch stick limits and stick-to-trigger coupling, measure trigger limits
                for axis in [X, Y] {
                    cal_in_progress[axis] = cal_in_progress[axis].with_limits(&cal_accum[axis]);
                }
                for (coupling, accum) in coupling_in_progress.iter_mut().zip(&coupling_accum) {
                    *coupling = coupling.with_fit(accum);
                }
                info!("calibration: trigger coupling {}", coupling_in_progress);
                cal_accum[TRIG] = cal_in_progress[TRIG].accum();  // reset trig accum to discard the coupling
            }
            (CalibrationState::MeasureTrigger, CalibrationState::Idle) => {
                cal_in_progress[TRIG] = cal_in_progress[TRIG].with_limits_unipolar(&cal_accum[TRIG]);
                info!("calibration: limits {}", cal_in_progress);

                // detect and ignore dead axes
                for axis in [X, Y] {
                    if cal_in_progress[axis].fullscale < U0F16::from_num(0.1) {
                        warn!("calibration: axis {} dead, ignoring", axis);
                        cal_in_progress[axis].fullscale = U0F16::from_num(0.5);
                        coupling_in_progress[axis] = Coupling::default();
                    }
                }
                
                bus.settings.update(|mut s| {
                    s.calibration = cal_in_progress;
                    s.trigger_coupling = coupling_in_progress;
                    s
                });
                match bus.settings.commit().await {
                    Ok(()) => info!("calibration: saved {} {}", cal_in_progress, coupling_in_progress),
                    // the settings cache remains dirty, so the next commit retries
                    Err(e) => error!("calibration: failed to save: {}", defmt::Debug2Format(&e)),
                }
            }
            _ => {} // aborted
        }
        last_cal_state = cal_state;
        if cal_state != CalibrationState::Idle {
            for (accum, value) in cal_accum.iter_mut().zip(raw) {
                accum.add(value);
            }
            if cal_state == CalibrationState::MeasureStick {
                for (accum, axis) in coupling_accum.iter_mut().zip(STICK) {
                    accum.add(raw[axis], raw[TRIG]);
                }
            }
        }

        let settings = bus.settings.get();
        let calibration = settings.calibration;
        let mut corrected = raw;
        corrected[TRIG] = STICK.iter().zip(settings.trigger_coupling).fold(raw[TRIG], |trig, (&axis, coupling)| {
            coupling.correct(trig, raw[axis], &calibration[axis])
        });
        let [x, y, trig] = core::array::from_fn(|axis| calibration[axis].scale(corrected[axis]));
        let trig = trig.saturating_abs(); // either direction of travel is a pull

        let btn_value = stick_sw.is_low();
        let bumper_value = bumper.is_low();

        debug!(
            "JX {} {}    JY {} {}    Tr {} {} {}    Btn {}    Bmp {}    Cal {}",
            raw[X], x, raw[Y], y, raw[TRIG], corrected[TRIG], trig, btn_value, bumper_value, cal_state,
        );

        let joystick_state = JoystickState {
            x,
            y,
            trig,
            btn: btn_value,
            bumper: bumper_value,
        };
        josytick_state_sender.send(joystick_state);

        ticker.next().await;
    }
}

#[embassy_executor::task]
pub(crate) async fn btns_task(
    bus: &'static GlobalBus,
    expander: &'static SharedExpander
) {
    let btns_snd = bus.buttons_state.sender();

    let mut ticker = Ticker::every(Duration::from_millis(20));

    loop {
        let btns = {
            let mut expander = expander.lock().await;
            expander.read_btns().await.unwrap_or(0)
        };
        
        btns_snd.send(btns);

        ticker.next().await;
    }
}