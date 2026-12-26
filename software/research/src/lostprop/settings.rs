//! Settings of the descent, frozen before the final flights. Found by `lostprop tune` on seeds
//! 20000 to 20239 only. They depend on the thrust and the inertia, so each drone has its own.
use super::board::SpinSet;
use simu::params::ParamsDrone;

/// `strong` drones turn and lift more easily: thrust above 3.3 times the weight.
pub fn spin_set(p: &ParamsDrone) -> SpinSet {
    let strong = p.ratio_poussee_poids > 3.3;
    if strong {
        LIGHT
    } else {
        HEAVY
    }
}

const HEAVY: SpinSet = SpinSet {
    tilt: 3.2,
    turn: 0.00011,
    brake_from: 9.3,
    brake_full: 15.0,
    brake: 0.3,
    sink: 0.074,
    sink_more: 0.005,
    hold: 0.97,
    memory_s: 1.8,
    extra: 0.7,
    fade_s: 1.6,
    longest_s: 15.0,
};
const LIGHT: SpinSet = SpinSet {
    tilt: 0.52,
    turn: 0.00038,
    brake_from: 5.4,
    brake_full: 21.0,
    brake: 0.34,
    sink: 0.11,
    sink_more: 0.005,
    hold: 1.3,
    memory_s: 2.4,
    extra: 0.39,
    fade_s: 1.0,
    longest_s: 15.0,
};
