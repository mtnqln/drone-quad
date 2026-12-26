#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod hw;

#[cfg(target_os = "none")]
mod app {
    use super::hw::{self, bus, serial, usb, Hardware};
    use board_f103::{
        boot::Boot,
        chain::Board,
        report::{reset_cause, Cause, Meter, Now, Pace, Report, Stop},
        PERIOD_US,
    };
    use cortex_m::{asm::wfi, interrupt::free};
    use cortex_m_rt::entry;
    use fixed::Slow;

    /// With the durations of the fast part.
    static mut BOARD: Option<(Board, Meter)> = None;

    /// # Safety
    /// Only from TIM3 and DMA1 channel 5, which have the same priority and so never interrupt each
    /// other, or with the interrupts off.
    unsafe fn board<R>(f: impl FnOnce(&mut Board, &mut Meter) -> R) -> Option<R> {
        (*core::ptr::addr_of_mut!(BOARD))
            .as_mut()
            .map(|(b, m)| f(b, m))
    }

    #[entry]
    fn main() -> ! {
        let (mut slow, mut report) = match start() {
            Ok(ready) => ready,
            Err(stop) => hw::halt(stop),
        };
        let mut retry_us = 0;
        let mut repairs = 0;
        let mut meter = Meter::default();
        let damaged = serial::lost();
        let mut pace = Pace::default();
        loop {
            if free(bus::broken) && hw::micros() >= retry_us {
                if bus::repair() {
                    repairs += 1;
                    // SAFETY: interrupts off.
                    free(|_| unsafe { board(|b, _| b.repaired(&mut Hardware)) });
                } else {
                    // A line does not move. Trying once per tick is enough.
                    retry_us = hw::micros() + PERIOD_US;
                }
            }
            let mut job = None;
            // SAFETY: interrupts off.
            free(|_| unsafe { board(|b, _| b.pop_into(&mut job)) });
            if let Some(job) = &job {
                let start = hw::cycles();
                if let Some(d) = slow.slow_ref(job) {
                    meter.add(hw::cycles().wrapping_sub(start));
                    // SAFETY: interrupts off.
                    free(|_| unsafe { board(|b, _| b.publish(d, &mut Hardware)) });
                    pace.published(slow.accumulating());
                }
            } else if pace.idle() && usb::ready() {
                // One byte, then the jobs again.
                let now = hw::micros();
                if !report.busy(now) {
                    continue;
                }
                let byte = report.byte(now, || {
                    hw::good_run(now);
                    // SAFETY: interrupts off.
                    let copy = free(|_| unsafe { board(|b, m| (Now::run(b), m.take())) });
                    let (now, fast) = copy.unwrap_or_default();
                    Now {
                        fast,
                        slow: meter.take(),
                        damaged: serial::lost().wrapping_sub(damaged),
                        repairs,
                        ..now
                    }
                });
                byte.into_iter().for_each(usb::send);
            } else {
                // Check under the mask so an interrupt here still wakes us.
                while free(|cs| {
                    // SAFETY: interrupts off.
                    let queued = unsafe { board(|b, _| b.has_job()) }.unwrap_or(false);
                    if queued || (bus::broken(cs) && hw::micros() >= retry_us) {
                        return false;
                    }
                    wfi();
                    true
                }) {}
            }
        }
    }

    fn start() -> Result<(Slow, Report), Stop> {
        let flags = hw::reset_flags();
        hw::count_reset(flags);
        let reset = reset_cause(flags);
        let hse = hw::init()?;
        let mut report = Report::new(hse.hz() / 1_000_000, reset);
        let mut boot = Boot::new().ok_or(Cause::Software)?;
        let mut last = hw::micros();
        loop {
            let now = hw::micros();
            if usb::ready() {
                let byte = report.byte(now, || Now::boot(&boot));
                byte.into_iter().for_each(usb::send);
            }
            if now - last < 1000 {
                continue;
            }
            last = now;
            let still = boot.poll(&mut bus::Blocking, now)?;
            report.who = boot.who;
            if still {
                break;
            }
            hw::feed_watchdog();
        }
        hw::shorten_watchdog()?;
        #[cfg(feature = "motors")]
        hw::motors::init();
        while serial::receive().is_some() {}
        let (new, slow) = Board::new(hw::micros()).ok_or(Cause::Software)?;
        // SAFETY: the interrupts that use it are still off.
        unsafe {
            core::ptr::addr_of_mut!(BOARD).write(Some((new, Meter::default())));
            // After the copies, just before the timer.
            board(|b, _| b.begin(hw::micros()));
        }
        hw::start_chain();
        Ok((slow, report))
    }

    #[no_mangle]
    unsafe extern "C" fn TIM3_IRQ() {
        hw::clear_chain_timer();
        board(|b, _| b.timer(core::iter::from_fn(serial::receive), &mut Hardware));
    }

    #[no_mangle]
    unsafe extern "C" fn DMA1_CH5_IRQ() {
        let start = hw::cycles();
        if let Some(bytes) = bus::finished() {
            board(|b, meter| {
                let before = b.flown;
                b.complete(bytes, &mut Hardware);
                if b.flown != before {
                    meter.add(hw::cycles().wrapping_sub(start));
                }
            });
        }
    }
}
