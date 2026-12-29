//! Thread-local observer for a single replay. Durations are in microseconds.

use std::cell::{Cell, RefCell};

pub const GATES: usize = 15;

#[derive(Clone, Copy, Default)]
pub struct Frame {
    pub site: &'static str,
    pub proven: bool,
    pub proof_us: u32,
    pub confirmed: bool,
    pub healthy_us: u32,
    pub inversion_flags: u8,
    pub alarms: u8,
    pub wait_source: u8,
    pub wait_us: u32,
    pub wait_reference2: f64,
    pub rate2: f64,
    pub filtered_z: f64,
    pub drive: [f64; 3],
    pub opposition: [f64; 3],
    pub gain: [f64; 3],
    pub timers: [u32; 8],
}

#[derive(Clone, Copy, Default)]
pub struct Trace {
    pub frame: Frame,
    pub checked_us: u32,
    pub failed_us: [u32; GATES],
    pub longest_us: [u32; GATES],
    streak_us: [u32; GATES],
    pub eligible_us: u32,
    pub yaw_only_us: u32,
    checked_previous: bool,
    pub max_proof_us: u32,
    pub max_healthy_us: u32,
    pub wait_below_k_us: u32,
    pub wait_starts: u32,
    wait_source: u8,
    pub wait_drops: u32,
    pub repeated: u32,
}

thread_local! {
    static TRACE: RefCell<Trace> = RefCell::new(Trace::default());
    static LOSS_AT: Cell<Option<u64>> = const { Cell::new(None) };
}

pub fn reset(loss: Option<u64>) {
    TRACE.with(|trace| *trace.borrow_mut() = Trace::default());
    LOSS_AT.set(loss);
}

pub fn loss_at(k: u64) -> bool {
    LOSS_AT.get() == Some(k)
}

pub fn snapshot() -> Trace {
    TRACE.with(|trace| *trace.borrow())
}

pub fn begin(confirmed: bool, healthy_us: u32, proven: bool, proof_us: u32) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        if !t.checked_previous {
            t.streak_us.fill(0);
        }
        t.checked_previous = false;
        t.frame = Frame {
            confirmed,
            healthy_us,
            proven,
            proof_us,
            wait_source: t.wait_source,
            ..Frame::default()
        };
    });
}

pub fn progress(confirmed: bool, healthy_us: u32, proven: bool, proof_us: u32) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.max_proof_us = t.max_proof_us.max(proof_us);
        t.max_healthy_us = t.max_healthy_us.max(healthy_us);
        t.frame.confirmed = confirmed;
        t.frame.healthy_us = healthy_us;
        t.frame.proven = proven;
        t.frame.proof_us = proof_us;
    });
}

pub fn z(filtered: f64) {
    TRACE.with(|trace| trace.borrow_mut().frame.filtered_z = filtered);
}

pub fn tracked(drive: [f64; 3], opposition: [f64; 3], gain: [f64; 3], timers: [u32; 8]) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.frame.drive = drive;
        t.frame.opposition = opposition;
        t.frame.gain = gain;
        t.frame.timers = timers;
    });
}

pub fn gates(dt: u32, failed: [bool; GATES]) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.checked_us += dt;
        t.checked_previous = true;
        let yaw = [3, 4, 5, 8];
        if failed
            .iter()
            .enumerate()
            .any(|(i, &f)| f && yaw.contains(&i))
            && !failed
                .iter()
                .enumerate()
                .any(|(i, &f)| f && !yaw.contains(&i))
        {
            t.yaw_only_us += dt;
        }
        if !failed.iter().any(|&fail| fail) {
            t.eligible_us += dt;
        }
        for (i, fail) in failed.into_iter().enumerate() {
            t.streak_us[i] = if fail { t.streak_us[i] + dt } else { 0 };
            if fail {
                t.failed_us[i] += dt;
                t.longest_us[i] = t.longest_us[i].max(t.streak_us[i]);
            }
        }
    });
}

pub fn invert(flags: [bool; 4]) {
    TRACE.with(|trace| {
        trace.borrow_mut().frame.inversion_flags = flags
            .into_iter()
            .enumerate()
            .fold(0, |mask, (i, yes)| mask | (u8::from(yes) << i));
    });
}

pub fn alarm(axis: u32, held: u32) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.frame.alarms |= 1 << axis;
        t.frame.timers[axis as usize] = held;
    });
}

pub fn wait_start() {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.wait_starts += 1;
        t.wait_source = t.frame.alarms;
        t.frame.wait_source = t.wait_source;
    });
}

pub fn repeated() {
    TRACE.with(|trace| trace.borrow_mut().repeated += 1);
}

pub fn wait_sample(
    dt: u32,
    elapsed: u32,
    rate2: f64,
    reference: f64,
    dropped: bool,
    meets_k: bool,
) {
    TRACE.with(|trace| {
        let mut t = trace.borrow_mut();
        t.frame.wait_us = elapsed;
        t.frame.rate2 = rate2;
        t.frame.wait_reference2 = reference;
        if dropped {
            t.wait_drops += 1;
        } else if elapsed >= 20_000 && !meets_k {
            t.wait_below_k_us += dt;
        }
    });
}

pub fn mark(site: &'static str) {
    TRACE.with(|trace| trace.borrow_mut().frame.site = site);
}
