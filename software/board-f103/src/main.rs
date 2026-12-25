#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(not(target_os = "none"))]
fn main() {}

#[cfg(target_os = "none")]
mod hw;

#[cfg(target_os = "none")]
mod app {
    use super::hw;
    use board_f103::{kernel::FakeKernel, slot, Supervisor, PERIOD_US};
    use cortex_m_rt::entry;
    use drivers::mpu6xxx::Fault as ImuFault;

    // Debugger snapshot (written only by main loop).
    static mut STATS: [u32; 5] = [0; 5];

    fn publish(ticks: u32, fault: bool, armed: bool, rx_lost: u32, imu_code: u32) {
        // SAFETY: single-core, written only by the main loop.
        unsafe {
            let base = core::ptr::addr_of_mut!(STATS).cast::<u32>();
            base.cast::<[u32; 5]>().write_volatile([
                ticks,
                u32::from(fault),
                u32::from(armed),
                rx_lost,
                imu_code,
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
        run();
        hw::halt()
    }

    fn run() -> Option<()> {
        hw::init()?;
        let mut bus = hw::i2c::I2c1Bus;
        let mut sup = Supervisor::<FakeKernel>::new(Supervisor::<FakeKernel>::default_settings())?;

        // Wait for IMU startup while motor pins stay driven LOW.
        let mut last = slot(hw::micros());
        loop {
            let now = slot(hw::micros());
            if now == last {
                continue;
            }
            last = now;
            sup.drain_sbus(now, hw::serial::receive);
            let out = sup.step(&mut bus, now);
            publish(
                sup.kernel().steps(),
                out.fault,
                out.armed,
                hw::serial::lost(),
                imu_code(out.imu_fault),
            );
            if out.feed_watchdog {
                hw::feed_watchdog();
            }
            match out.imu_fault {
                None => break,
                Some(ImuFault::Starting) => {}
                Some(_) => return None,
            }
        }

        // Tighten watchdog to ~10 ms nominal before entering the flight loop.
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

            sup.drain_sbus(now, hw::serial::receive);
            if missed {
                sup.force_fault();
            }
            let out = sup.step(&mut bus, now);

            #[cfg(feature = "motors")]
            {
                if out.fault {
                    hw::motors::stop();
                } else if !hw::motors::emit(out.compares) {
                    hw::motors::stop();
                    return None;
                }
            }

            hw::set_led(out.fault);
            publish(
                sup.kernel().steps(),
                out.fault,
                out.armed,
                hw::serial::lost(),
                imu_code(out.imu_fault),
            );

            if out.feed_watchdog && !missed {
                hw::feed_watchdog();
            }
            if out.fault {
                return None;
            }
        }
    }
}
