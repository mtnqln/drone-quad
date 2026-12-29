// Included only in the disposable research crate. Timers are in microseconds.
// The other values retain each kernel's native units through exact widening.
use std::cell::Cell;

type Timers = [u32; 7];

#[derive(Clone, Copy, Default)]
pub struct Window {
    pub dt: u32,
    pub throttle: f64,
    pub az: f64,
    pub filtered_z: f64,
    pub angles: [f64; 3],
    pub gyro: [f64; 3],
    pub confirmed: bool,
    pub drive: [f64; 3],
    pub opposition: [f64; 3],
    pub gain: [f64; 3],
    pub before: Timers,
    pub after: Timers,
    pub idle: bool,
    pub tracked: bool,
    pub brake_evaluated: bool,
    pub brake_dot: Option<f64>,
    pub brake_gates: Option<[bool; 4]>,
    pub speed2: f64,
    pub peak2: f64,
    pub site: Option<&'static str>,
}

thread_local! {
    static ENABLED: Cell<bool> = const { Cell::new(false) };
    static WINDOW: Cell<Option<Window>> = const { Cell::new(None) };
}

pub fn enable(yes: bool) {
    ENABLED.set(yes);
    WINDOW.set(None);
}

pub fn take() -> Option<Window> {
    WINDOW.take()
}

pub fn begin(
    dt: u32,
    throttle: f64,
    az: f64,
    angles: [f64; 3],
    gyro: [f64; 3],
    confirmed: bool,
    before: Timers,
) {
    if ENABLED.get() {
        assert!(
            WINDOW
                .replace(Some(Window {
                    dt,
                    throttle,
                    az,
                    angles,
                    gyro,
                    confirmed,
                    before,
                    ..Window::default()
                }))
                .is_none(),
            "multiple safety windows in one replay tick"
        );
    }
}

fn update(f: impl FnOnce(&mut Window)) {
    if let Some(mut window) = WINDOW.get() {
        f(&mut window);
        WINDOW.set(Some(window));
    }
}

pub fn vertical(z: f64) {
    update(|window| window.filtered_z = z);
}

pub fn idle() {
    update(|window| window.idle = true);
}

pub fn tracked(drive: [f64; 3], opposition: [f64; 3], gain: [f64; 3]) {
    update(|window| {
        window.drive = drive;
        window.opposition = opposition;
        window.gain = gain;
        window.tracked = true;
    });
}

pub fn brake_input(dot: Option<f64>) {
    update(|window| {
        window.brake_evaluated = true;
        window.brake_dot = dot;
    });
}

pub fn brake_gates(speed2: f64, peak2: f64, gates: [bool; 4]) {
    update(|window| {
        window.speed2 = speed2;
        window.peak2 = peak2;
        window.brake_gates = Some(gates);
    });
}

pub fn mark(site: &'static str) {
    update(|window| {
        assert!(
            window.site.replace(site).is_none(),
            "two Crash sites in one window"
        )
    });
}

pub fn finish(after: Timers) {
    update(|window| window.after = after);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn windows_are_thread_local_and_consumed_once() {
        enable(true);
        begin(2_500, 0.5, 10., [0.; 3], [0.; 3], true, [0; 7]);
        mark("yaw");
        std::thread::spawn(|| {
            assert!(take().is_none());
            enable(true);
            begin(2_500, 0.5, 10., [0.; 3], [0.; 3], false, [0; 7]);
            mark("braking");
            assert_eq!(take().unwrap().site, Some("braking"));
            assert!(take().is_none());
        })
        .join()
        .unwrap();
        assert_eq!(take().unwrap().site, Some("yaw"));
        assert!(take().is_none());
        begin(2_500, 0.5, 10., [0.; 3], [0.; 3], false, [0; 7]);
        assert_eq!(take().unwrap().site, None);
    }
}
