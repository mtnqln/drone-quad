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
        report::{reset_cause, Cause, Meter, Now, Report, Stop},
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
        loop {
            // The motors stop alone if this thread stops. It has the lowest priority.
            if bus::broken() && hw::micros() >= retry_us {
                if bus::repair() {
                    repairs += 1;
                    // SAFETY: interrupts off.
                    free(|_| unsafe { board(|b, _| b.repaired(&mut Hardware)) });
                } else {
                    // A line does not move. Trying once per tick is enough.
                    retry_us = hw::micros() + PERIOD_US;
                }
            }
            let (job, talk) = free(|_| {
                // SAFETY: interrupts off.
                let job = unsafe { board(|b, _| b.pop()) }.flatten();
                let now = hw::micros();
                let talk = usb::ready() && report.busy(now);
                if job.is_none() && !talk && !(bus::broken() && now >= retry_us) {
                    // An interrupt that comes here still wakes the processor.
                    wfi();
                }
                (job, talk)
            });
            let start = hw::cycles();
            if let Some(job) = job {
                if let Some(d) = slow.slow(job) {
                    meter.add(hw::cycles().wrapping_sub(start));
                    // SAFETY: interrupts off.
                    free(|_| unsafe { board(|b, _| b.publish(d, &mut Hardware)) });
                }
            } else if talk {
                // One byte, then the jobs again.
                let byte = report.byte(hw::micros(), || {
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
            }
        }
    }

    fn start() -> Result<(Slow, Report), Stop> {
        let reset = reset_cause(hw::reset_flags());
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
        let (board, slow) = Board::new(hw::micros()).ok_or(Cause::Software)?;
        // SAFETY: the interrupts that use it are still off.
        unsafe { core::ptr::addr_of_mut!(BOARD).write(Some((board, Meter::default()))) };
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
