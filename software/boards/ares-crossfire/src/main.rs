#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod hw;

#[cfg(target_os = "none")]
mod app {
    use super::hw;
    use board_f103::{
        advance_slot, healthy,
        kernel::{FakeKernel, FakeSlowKernel, SlowKernel},
        slot, AccelStep, Load, PhaseCycles, SlowMailbox, Supervisor, PERIOD_US,
    };
    #[cfg(feature = "motors")]
    use board_f103::{EmitAction, PulseTracker, MAX_GAP_US};
    use core::cell::RefCell;
    use cortex_m::interrupt::{free, Mutex};
    use cortex_m_rt::{entry, exception};
    use drivers::mpu6xxx::Fault as ImuFault;

    // Debugger snapshot (written only by boot thread before TIM3 starts, then only by TIM3_IRQ):
    // [0] ticks, [1] fault, [2] armed, [3] rx_lost, [4] imu_code, [5] load_max_us,
    // [6] load_mean_us, [7] hse_mhz, [8] sensor_max_cyc, [9] kernel_max_cyc,
    // [10] output_max_cyc, [11] motor_skips, [12] slow_ticks
    static mut STATS: [u32; 13] = [0; 13];

    /// Shared boundary mailbox between fast loop (`TIM3_IRQ`, prio 5) and slow part (`PendSV`, prio 12).
    /// Locked only for ~15 instructions to copy small values; `PendSV` holds no lock during math.
    static MAILBOX: Mutex<RefCell<SlowMailbox>> = Mutex::new(RefCell::new(SlowMailbox::new()));

    struct FastState {
        sup: Supervisor<FakeKernel>,
        bus: hw::i2c::I2c2Bus,
        load: Load,
        cyc: PhaseCycles,
        #[cfg(feature = "motors")]
        pulses: PulseTracker,
        last_slot: u64,
        last_raw: u64,
        hse_mhz: u32,
    }

    // Ownership contract (single-core Cortex-M3):
    // - `FAST_STATE`: written once by `main` before unmasking `TIM3`, then owned EXCLUSIVELY by `TIM3_IRQ`.
    // - `SLOW_STATE`: written once by `main` before unmasking `TIM3`, then owned EXCLUSIVELY by `PendSV`.
    // Neither handler ever accesses the other's state; `main` sleeps in `wfi` after starting `TIM3`.
    static mut FAST_STATE: Option<FastState> = None;
    static mut SLOW_STATE: Option<FakeSlowKernel> = None;

    #[allow(clippy::too_many_arguments)]
    fn publish(
        ticks: u32,
        fault: bool,
        armed: bool,
        rx_lost: u32,
        imu_code: u32,
        load: &Load,
        hse_mhz: u32,
        cyc: &PhaseCycles,
        motor_skips: u32,
        slow_ticks: u32,
    ) {
        // SAFETY: single-core, written only by boot before TIM3 starts and only by TIM3_IRQ after.
        unsafe {
            let base = core::ptr::addr_of_mut!(STATS).cast::<[u32; 13]>();
            base.write_volatile([
                ticks,
                u32::from(fault),
                u32::from(armed),
                rx_lost,
                imu_code,
                load.max,
                load.mean,
                hse_mhz,
                cyc.sensor_max,
                cyc.kernel_max,
                cyc.output_max,
                motor_skips,
                slow_ticks,
            ]);
        }
    }

    fn imu_code(fault: Option<ImuFault>) -> u32 {
        match fault {
            None => 0,
            Some(ImuFault::Starting) => 1,
            Some(ImuFault::Bus) => 2,
            Some(ImuFault::StuckBus) => 3,
            Some(ImuFault::NoAnswer) => 4,
            Some(ImuFault::Identity(_)) => 5,
            Some(ImuFault::Reset) => 6,
            Some(ImuFault::Config(_)) => 7,
            Some(ImuFault::NoData) => 8,
            Some(ImuFault::Damaged) => 9,
            Some(ImuFault::Saturated) => 10,
            Some(ImuFault::Frozen) => 11,
            Some(ImuFault::Clock) => 12,
        }
    }

    #[entry]
    fn main() -> ! {
        // First instructions: hold every possible motor pin LOW before anything else runs.
        hw::inactive_motors();
        if start().is_none() {
            hw::halt();
        }
        // Flight runs in `TIM3_IRQ` (fast) and `PendSV` (slow 500 Hz); main thread sleeps.
        loop {
            cortex_m::asm::wfi();
        }
    }

    fn start() -> Option<()> {
        let hse = hw::init()?;
        let hse_mhz = hse.hz() / 1_000_000;
        let mut bus = hw::i2c::I2c2Bus::default();
        let settings = Supervisor::<FakeKernel>::default_settings();
        let mut sup = Supervisor::<FakeKernel>::new(settings)?;
        let load = Load::default();
        let cyc = PhaseCycles::default();

        // Wait for IMU startup while every possible motor pin stays driven LOW.
        let mut last = slot(hw::micros());
        loop {
            let now = slot(hw::micros());
            if now == last {
                continue;
            }
            let missed = now != last + PERIOD_US;
            last = now;
            bus.begin_slot(now);
            sup.drain_sbus(now, hw::serial::receive);
            let out = sup.step(&mut bus, now);
            let end = hw::micros();
            let timely = healthy(now, end);
            publish(
                sup.kernel().steps(),
                out.fault,
                out.armed,
                hw::serial::lost(),
                imu_code(out.imu_fault),
                &load,
                hse_mhz,
                &cyc,
                0,
                0,
            );
            if out.can_feed(timely, missed) {
                hw::feed_watchdog();
            }
            match out.imu_fault {
                None => break,
                Some(ImuFault::Starting) => {}
                Some(_) => return None,
            }
        }

        // Tighten watchdog to the LOOP_HZ run budget before entering the fast-loop IRQ.
        hw::shorten_watchdog()?;
        #[cfg(feature = "motors")]
        hw::motors::init(sup.timing());

        let raw_now = hw::micros();
        let state = FastState {
            sup,
            bus,
            load,
            cyc,
            #[cfg(feature = "motors")]
            pulses: PulseTracker::new(),
            last_slot: slot(raw_now),
            last_raw: raw_now,
            hse_mhz,
        };
        let slow = FakeSlowKernel::new(&settings);

        // SAFETY: `TIM3` and `PendSV` are not active yet; hand off exclusive ownership before starting.
        unsafe {
            core::ptr::addr_of_mut!(FAST_STATE).write(Some(state));
            core::ptr::addr_of_mut!(SLOW_STATE).write(Some(slow));
        }
        cortex_m::asm::dsb();
        hw::start_fast_loop();
        Some(())
    }

    /// Fast flight loop (`TIM3` update IRQ, priority `prio::FAST_LOOP = 5`).
    /// Preemptible by `TIM2` (1), `I2C2` (2), and `USART2` (3); preempts `PendSV` (12) anywhere.
    #[no_mangle]
    unsafe extern "C" fn TIM3_IRQ() {
        if !hw::clear_fast_loop_irq() {
            return;
        }
        // SAFETY: `TIM3_IRQ` is non-reentrant and owns `FAST_STATE` exclusively.
        let Some(st) = (unsafe { (*core::ptr::addr_of_mut!(FAST_STATE)).as_mut() }) else {
            hw::halt();
        };

        let raw_start = hw::micros();
        let now = advance_slot(st.last_slot, raw_start, st.last_raw);
        let missed = now != st.last_slot + PERIOD_US;
        st.last_slot = now;
        st.last_raw = raw_start;
        st.bus.begin_slot(raw_start);

        st.sup.drain_sbus(now, hw::serial::receive);
        let (slow_out, slow_ticks) = free(|cs| {
            let m = MAILBOX.borrow(cs).borrow();
            (m.latest_for_fast(), m.slow_steps())
        });

        // 1. Sensor phase (6-byte gyro burst only) — DWT worst-case cycles recorded.
        let c0 = hw::cycles();
        let imu_res = st.sup.poll_gyro_only(&mut st.bus, now);
        st.cyc.record_sensor(c0, hw::cycles());

        // 2. Fast kernel phase — DWT worst-case cycles recorded.
        let c1 = hw::cycles();
        let mut out = st.sup.step_with_gyro(imu_res, now, slow_out);
        st.cyc.record_kernel(c1, hw::cycles());

        // 3. Motor output phase — skip & count colliding pulse, stop only after MAX_GAP_US.
        #[cfg(feature = "motors")]
        let on_schedule = {
            let c2 = hw::cycles();
            let emit_us = hw::micros();
            let action = if st.pulses.expired(emit_us, MAX_GAP_US) {
                EmitAction::Stop
            } else {
                let busy = !hw::motors::try_emit(out.compares);
                st.pulses.step(busy, emit_us, MAX_GAP_US)
            };
            let scheduled = match action {
                EmitAction::Emit => true,
                EmitAction::Skip => false,
                EmitAction::Stop => {
                    st.sup.output_expired(now);
                    out.fault = true;
                    out.armed = false;
                    out.feed_watchdog = false;
                    out.flight_progress = false;
                    if hw::motors::is_busy() {
                        // Hardware timer stuck busy past MAX_GAP_US: force pins LOW and halt.
                        hw::motors::stop();
                        hw::halt();
                    }
                    let stop_cmp = [st.sup.timing().pwm2_compare(st.sup.timing().stop()); 4];
                    let _ = hw::motors::try_emit(stop_cmp);
                    false
                }
            };
            st.cyc.record_output(c2, hw::cycles());
            scheduled
        };
        #[cfg(not(feature = "motors"))]
        let on_schedule = true;

        // 4. Post-emit 500 Hz INT_STATUS + accel read (adds zero lag to gyro->motor) + pend PendSV.
        let c3 = hw::cycles();
        match st.sup.poll_accel_after_emit(&mut st.bus, now, &out) {
            AccelStep::Ready(inp) => {
                st.cyc.record_accel(c3, hw::cycles());
                free(|cs| {
                    MAILBOX.borrow(cs).borrow_mut().post_from_fast(
                        inp.accel,
                        inp.gyro,
                        inp.time_us,
                        inp.flags,
                        inp.command,
                    );
                });
                hw::pend_slow();
            }
            AccelStep::Held(fault) => {
                out.feed_watchdog = false;
                out.flight_progress = false;
                out.imu_fault = Some(fault);
            }
            AccelStep::Stopped(fault) => {
                out.fault = true;
                out.armed = false;
                out.feed_watchdog = false;
                out.flight_progress = false;
                out.imu_fault = Some(fault);
            }
            AccelStep::NotDue => {}
        }

        let raw_end = hw::micros();
        let work_us = raw_end.saturating_sub(raw_start);
        st.load.record(work_us as u32);
        let timely = on_schedule && healthy(raw_start, raw_end);
        if !timely {
            st.sup.overrun();
        }

        #[cfg(feature = "motors")]
        let motor_skips = st.pulses.skips();
        #[cfg(not(feature = "motors"))]
        let motor_skips = 0;

        hw::set_led(out.fault);
        publish(
            st.sup.kernel().steps(),
            out.fault,
            out.armed,
            hw::serial::lost(),
            imu_code(out.imu_fault),
            &st.load,
            st.hse_mhz,
            &st.cyc,
            motor_skips,
            slow_ticks,
        );

        if out.watchdog(timely, missed, work_us) {
            hw::feed_watchdog();
        }
    }

    /// Lower-priority 500 Hz slow flight part (`PendSV`, priority `prio::SLOW_LOOP = 12`).
    /// Copies `SlowInput` out under a tiny lock, runs `SlowKernel::step_slow` completely unlocked
    /// (preemptible anywhere by `TIM2`, `I2C2`, `USART2`, `TIM3`), then publishes `SlowOutput`.
    #[exception]
    unsafe fn PendSV() {
        let Some(inp) = free(|cs| MAILBOX.borrow(cs).borrow_mut().take_for_slow()) else {
            return;
        };
        // SAFETY: `PendSV` is non-reentrant and owns `SLOW_STATE` exclusively.
        let Some(slow) = (unsafe { (*core::ptr::addr_of_mut!(SLOW_STATE)).as_mut() }) else {
            return;
        };
        let out = slow.step_slow(&inp);
        free(|cs| {
            MAILBOX.borrow(cs).borrow_mut().publish_from_slow(out);
        });
    }
}
