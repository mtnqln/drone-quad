#![cfg_attr(target_os = "none", no_std, no_main)]
#[cfg(not(target_os = "none"))]
fn main() {}
#[cfg(target_os = "none")]
mod hw;
#[cfg(target_os = "none")]
mod flight {
    use super::hw;

    use cortex_m_rt::entry;
    use drivers::icm42688::{Config, Fault, Icm42688, Rotation};
    use firmware::{board::ROTATION, *};
    #[entry]
    fn main() -> ! {
        run();
        hw::halt()
    }
    fn run() -> Option<()> {
        hw::init()?;
        let mut imu = Icm42688::new(Config::new(HZ, Rotation::new(ROTATION)?)?);
        let mut bus = hw::Spi::default();
        let mut controller = Supervisor::default();
        let mut adc = hw::Adc::default();
        let mut frames = Frames::default();
        let mut clock = Time::default();
        let mut last = 0;
        loop {
            let now = slot(clock.read(hw::micros()));
            if now == last {
                continue;
            }
            last = now;
            match imu.poll(&mut bus, now) {
                Ok(_) => break,
                Err(Fault::Starting) => (),
                Err(Fault::Bus | Fault::NoData | Fault::NoAnswer | Fault::Reset) => imu.restart(),
                Err(_) => return None,
            }
        }
        let mut load = Load::default();
        hw::shorten_watchdog()?;
        hw::start_rx();
        #[cfg(feature = "motors")]
        hw::output::init();
        last = slot(clock.read(hw::micros()));
        loop {
            let now = slot(clock.read(hw::micros()));
            if now == last {
                continue;
            }
            let start = hw::cycles();
            let missed = now != last + PERIOD;
            last = now;
            controller.read_radio(now, hw::receive);
            bus.failed = false;
            let sample = imu.poll(&mut bus, now).ok();
            let out = controller.tick(
                now,
                if frames.expired(now) { None } else { sample },
                bus.failed,
            );
            #[cfg(feature = "motors")]
            let sent = hw::output::send_dshot(out.motors, start, now as u32)?;
            #[cfg(not(feature = "motors"))]
            let sent = true;
            if sent {
                frames.sent(now);
            }
            let raw = battery(adc.read());
            let elapsed = hw::cycles().wrapping_sub(start);
            load.record(elapsed);
            hw::publish(&load, raw);
            let timely = sent && healthy(now, clock.read(hw::micros()), elapsed);
            if !timely {
                controller.overrun();
            }
            if missed || !timely {
                hw::overrun();
            }
            if out.can_feed(timely, missed) {
                hw::feed();
            }
        }
    }
}
