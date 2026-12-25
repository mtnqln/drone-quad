#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod hw;

#[cfg(target_os = "none")]
mod app {
    use super::hw;
    use board_f103::{healthy, kernel::FakeKernel, slot, Load, Supervisor, PERIOD_US};
    use cortex_m_rt::entry;
    use drivers::mpu6xxx::Fault as ImuFault;

    // Debugger snapshot (written only by main loop):
    // [ticks, fault, armed, rx_lost, imu_code, load_max_us, load_mean_us, hse_mhz]
    static mut STATS: [u32; 8] = [0; 8];

    #[allow(clippy::too_many_arguments)]
    fn publish(
        ticks: u32,
        fault: bool,
        armed: bool,
        rx_lost: u32,
        imu_code: u32,
        load: &Load,
        hse_mhz: u32,
    ) {
        // SAFETY: single-core, written only by the main loop.
        unsafe {
            let base = core::ptr::addr_of_mut!(STATS).cast::<[u32; 8]>();
            base.write_volatile([
                ticks,
                u32::from(fault),
                u32::from(armed),
                rx_lost,
                imu_code,
                load.max,
                load.mean,
                hse_mhz,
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
        run();
        hw::halt()
    }

    fn run() -> Option<()> {
        let hse = hw::init()?;
        let hse_mhz = hse.hz() / 1_000_000;
        let mut bus = hw::i2c::I2c2Bus::default();
        let mut sup = Supervisor::<FakeKernel>::new(Supervisor::<FakeKernel>::default_settings())?;
        let mut load = Load::default();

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

        // Tighten watchdog to ~10.1 ms nominal before entering the flight loop.
        hw::shorten_watchdog()?;
        #[cfg(feature = "motors")]
        hw::motors::init(sup.timing());

        last = slot(hw::micros());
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

            #[cfg(feature = "motors")]
            {
                if !hw::motors::emit(out.compares) {
                    hw::motors::stop();
                    return None;
                }
            }

            let end = hw::micros();
            let work_us = end.saturating_sub(now);
            load.record(work_us as u32);
            let timely = healthy(now, end);
            if !timely {
                sup.overrun();
            }

            hw::set_led(out.fault);
            publish(
                sup.kernel().steps(),
                out.fault,
                out.armed,
                hw::serial::lost(),
                imu_code(out.imu_fault),
                &load,
                hse_mhz,
            );

            if out.watchdog(timely, missed, work_us) {
                hw::feed_watchdog();
            }
        }
    }
}
