#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod hw;

#[cfg(target_os = "none")]
mod app {
    use super::hw::{self, bus, Hardware};
    use board_f103::{
        boot::Boot,
        chain::{Board, Read},
    };
    use cortex_m::{asm::wfi, interrupt::free};
    use cortex_m_rt::entry;
    use fixed::Slow;

    /// For the debugger: ticks, mode, lost readings, damaged radio bytes, longest gyro end to motor
    /// pulse, longest slow part with its interruptions (both in cycles), crystal in MHz.
    static mut STATS: [u32; 7] = [0; 7];

    fn stat(i: usize, f: impl FnOnce(u32) -> u32) {
        // SAFETY: aligned words. Each one has a single writer after the start.
        unsafe {
            let p = core::ptr::addr_of_mut!(STATS).cast::<u32>().add(i);
            p.write_volatile(f(p.read_volatile()));
        }
    }

    static mut BOARD: Option<Board> = None;

    /// # Safety
    /// Only from TIM3 and DMA1 channel 5, which have the same priority and so never interrupt each
    /// other, or with the interrupts off.
    unsafe fn board<R>(f: impl FnOnce(&mut Board) -> R) -> Option<R> {
        (*core::ptr::addr_of_mut!(BOARD)).as_mut().map(f)
    }

    #[entry]
    fn main() -> ! {
        hw::inactive_motors();
        let Some(mut slow) = start() else { hw::halt() };
        loop {
            // The motors stop alone if this thread stops. It has the lowest priority.
            if bus::broken() {
                bus::repair();
                // SAFETY: interrupts off.
                free(|_| unsafe { board(|b| b.repaired(hw::micros(), &mut Hardware)) });
            }
            let job = free(|_| {
                // SAFETY: interrupts off.
                let job = unsafe { board(Board::pop) }.flatten();
                if job.is_none() && !bus::broken() {
                    // An interrupt that comes here still wakes the processor.
                    wfi();
                }
                job
            });
            let start = hw::cycles();
            if let Some(d) = job.and_then(|job| slow.slow(job)) {
                stat(5, |x| x.max(hw::cycles().wrapping_sub(start)));
                // SAFETY: interrupts off.
                free(|_| unsafe { board(|b| b.publish(d, &mut Hardware)) });
            }
        }
    }

    fn start() -> Option<Slow> {
        let hse = hw::init()?;
        stat(6, |_| hse.hz() / 1_000_000);
        let mut boot = Boot::new()?;
        let mut last = hw::micros();
        loop {
            let now = hw::micros();
            if now - last < 1000 {
                continue;
            }
            last = now;
            if boot.poll(&mut bus::Blocking, now).ok()? {
                break;
            }
            hw::feed_watchdog();
        }
        hw::shorten_watchdog()?;
        #[cfg(feature = "motors")]
        hw::motors::init();
        while hw::serial::receive().is_some() {}
        let (board, slow) = Board::new(hw::micros())?;
        // SAFETY: the interrupts that use it are still off.
        unsafe { core::ptr::addr_of_mut!(BOARD).write(Some(board)) };
        hw::start_chain();
        Some(slow)
    }

    #[no_mangle]
    unsafe extern "C" fn TIM3_IRQ() {
        let [tick, late_accel, late_gyro] = hw::chain_timer();
        board(|b| {
            // More than one: this handler was blocked for long, and the tick is the last event.
            if late_accel {
                b.late(Read::Accel, &mut Hardware);
            }
            if late_gyro {
                b.late(Read::Gyro, &mut Hardware);
            }
            if tick {
                b.timer(
                    hw::micros(),
                    core::iter::from_fn(hw::serial::receive),
                    &mut Hardware,
                );
                stat(0, |n| n.wrapping_add(1));
                stat(1, |_| b.mode as u32);
                stat(2, |_| b.lost);
                stat(3, |_| hw::serial::lost());
            }
        });
    }

    #[no_mangle]
    unsafe extern "C" fn DMA1_CH5_IRQ() {
        let start = hw::cycles();
        if let Some(bytes) = bus::finished() {
            board(|b| b.complete(bytes, &mut Hardware));
            stat(4, |x| x.max(hw::cycles().wrapping_sub(start)));
        }
    }
}
