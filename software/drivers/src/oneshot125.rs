//! OneShot125 motor pulses: 125 µs (stop) to 250 µs (full throttle), integer only.
//!
//! No floating-point math so targets without an FPU (such as STM32F103) link no soft-float code.
//! Any fault, disarm or out-of-range command produces the 125 µs stop pulse.

/// Minimum (stop) pulse width in µs.
pub const MIN_US: u16 = 125;
/// Maximum (full throttle) pulse width in µs.
pub const MAX_US: u16 = 250;
/// Maximum motor command from the integer flight kernel (`0..=2000`, 0 = stopped).
pub const MAX_COMMAND: u16 = 2000;

/// Timer ticks for OneShot125 pulses on a 16-bit timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Ticks for the 125 µs stop pulse.
    pub min: u16,
    /// Ticks for the 250 µs full-throttle pulse.
    pub max: u16,
}

impl Timing {
    /// Computes 125 µs and 250 µs tick counts from the timer counter clock.
    /// Rejects clocks below 1 MHz, clocks that overflow 16-bit `ARR + 1`, or timing error > 1 %.
    pub fn new(clock_hz: u32) -> Option<Self> {
        if clock_hz < 1_000_000 {
            return None;
        }
        let clock = u64::from(clock_hz);
        let min_u64 = (clock * u64::from(MIN_US) + 500_000) / 1_000_000;
        let max_u64 = (clock * u64::from(MAX_US) + 500_000) / 1_000_000;
        if min_u64 < u64::from(MIN_US) || max_u64 <= min_u64 || max_u64 >= u64::from(u16::MAX) {
            return None;
        }
        let err_min = (min_u64 * 1_000_000).abs_diff(clock * u64::from(MIN_US));
        let err_max = (max_u64 * 1_000_000).abs_diff(clock * u64::from(MAX_US));
        let ok_min = err_min * 100 <= clock * u64::from(MIN_US);
        let ok_max = err_max * 100 <= clock * u64::from(MAX_US);
        (ok_min && ok_max).then_some(Self {
            min: min_u64 as u16,
            max: max_u64 as u16,
        })
    }

    /// Timer auto-reload register (`ARR`) for One-Pulse Mode with PWM mode 2.
    pub const fn arr(&self) -> u16 {
        self.max
    }

    /// Stop pulse in timer ticks (125 µs).
    pub const fn stop(&self) -> u16 {
        self.min
    }

    /// One motor command (`0..=2000`) to pulse width in timer ticks (`min..=max`).
    /// Disarmed, fault, missing or out-of-range command gives the stop pulse.
    pub fn pulse(&self, command: Option<u16>, armed: bool, fault: bool) -> u16 {
        if fault || !armed {
            return self.min;
        }
        let Some(cmd) = command else {
            return self.min;
        };
        if cmd == 0 || cmd > MAX_COMMAND {
            return self.min;
        }
        let span = u32::from(self.max - self.min);
        let delta = (u32::from(cmd) * span + u32::from(MAX_COMMAND) / 2) / u32::from(MAX_COMMAND);
        (self.min + delta as u16).clamp(self.min, self.max)
    }

    /// Four motor commands to pulse widths in timer ticks.
    /// If any command is out of range, or on fault/disarm, all four get the stop pulse.
    pub fn pulses(&self, commands: [u16; 4], armed: bool, fault: bool) -> [u16; 4] {
        if fault || !armed || commands.iter().any(|&c| c > MAX_COMMAND) {
            return [self.min; 4];
        }
        commands.map(|c| self.pulse(Some(c), true, false))
    }

    /// Compare register (`CCR`) for STM32 One-Pulse Mode (`OPM=1`) with PWM mode 2 (`OCxM=111`).
    /// Output stays LOW at idle (`CNT=0 < CCR`), goes HIGH from `CCR` to `ARR`, then LOW on update.
    /// Any out-of-range tick count falls back to the stop pulse.
    pub fn pwm2_compare(&self, pulse_ticks: u16) -> u16 {
        let safe = if (self.min..=self.max).contains(&pulse_ticks) {
            pulse_ticks
        } else {
            self.min
        };
        self.max + 1 - safe
    }

    /// Compare value strictly above `ARR`: keeps the output LOW even if the timer runs.
    pub const fn off_compare(&self) -> u16 {
        self.max + 1
    }
}

/// One motor command (`0..=2000`) to pulse width in microseconds (`125..=250`).
/// Disarmed, fault, missing or out-of-range command gives `MIN_US` (125 µs).
pub fn pulse_us(command: Option<u16>, armed: bool, fault: bool) -> u16 {
    if fault || !armed {
        return MIN_US;
    }
    let Some(cmd) = command else {
        return MIN_US;
    };
    if cmd == 0 || cmd > MAX_COMMAND {
        return MIN_US;
    }
    let span = u32::from(MAX_US - MIN_US);
    let delta = (u32::from(cmd) * span + u32::from(MAX_COMMAND) / 2) / u32::from(MAX_COMMAND);
    (MIN_US + delta as u16).clamp(MIN_US, MAX_US)
}
