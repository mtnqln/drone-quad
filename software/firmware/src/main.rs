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
        let mut rest = Rest::default();
        let mut clock = Time::default();
        let mut last = 0;
        let angles = loop {
            let now = slot(clock.read(hw::micros()));
            if now == last {
                continue;
            }
            last = now;
            match imu.poll(&mut bus, now) {
                Ok(s) => {
                    if let Some(a) = rest.add(s) {
                        break a;
                    }
                }
                Err(Fault::Starting) => (),
                Err(_) => return None,
            }
        };
        if bus.failed {
            return None;
        }
        let mut controller = Controller::new(angles)?;
        let mut load = Load::default();
        hw::shorten_watchdog()?;
        hw::start_rx();
        #[cfg(feature = "motors")]
        hw::output::init();
        last = slot(clock.read(hw::micros()));
        loop {
            let now = last + PERIOD;
            let tick = clock.read(hw::micros());
            if tick < now {
                continue;
            }
            let start = hw::cycles();
            if tick >= now + PERIOD {
                hw::overrun();
                return None;
            }
            last = now;
            controller.read_radio(now, hw::receive);
            let sample = imu.poll(&mut bus, now).ok()?;
            if bus.failed {
                return None;
            }
            let _motors = controller.step(now, sample)?;
            let raw = hw::adc()?;
            if clock.read(hw::micros()) >= now + PERIOD {
                hw::overrun();
                return None;
            }
            #[cfg(feature = "motors")]
            if !hw::output::send_dshot(_motors, start, now as u32) {
                if !can_launch(hw::micros().wrapping_sub(now as u32)) {
                    hw::overrun()
                }
                return None;
            }
            let elapsed = hw::cycles().wrapping_sub(start);
            load.record(elapsed);
            hw::publish(&load, raw);
            if !healthy(now, clock.read(hw::micros()), elapsed) {
                hw::overrun();
                return None;
            }
            hw::feed();
        }
    }
}
