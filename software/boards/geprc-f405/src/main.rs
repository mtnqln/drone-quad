#![cfg_attr(target_os = "none", no_std, no_main)]
#[cfg(not(target_os = "none"))]
fn main() {}
#[cfg(target_os = "none")]
mod hw;
#[cfg(target_os = "none")]
mod flight {
    use super::hw;

    use cortex_m_rt::entry;
    use drivers::icm42688::{Config, Fault, Icm42688};
    use firmware::{
        console::{Console, RESTART},
        sectors::Sectors,
        serial::{self, Text},
        setup, *,
    };
    #[entry]
    fn main() -> ! {
        run();
        hw::halt()
    }
    fn run() -> Option<()> {
        hw::init()?;
        let mut usb = hw::text::Usb::new()?;
        let mut text = Text::new();
        let mut store = Sectors::new(hw::sectors::Chip);
        let mut console = Console::load(&mut store);
        let settings = console.setup()?;
        let radio = settings.mapping.protocol;
        hw::publish_arming(setup::code(settings.arming));
        let mut imu = Icm42688::new(Config::new(HZ, settings.rotation)?);
        let mut bus = hw::Spi::default();
        #[cfg(not(feature = "motor-test"))]
        let mut controller = Supervisor::new(settings);
        #[cfg(feature = "motor-test")]
        let mut controller = motor_test::MotorTest::new(settings)?;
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
        // The log records flights only.
        #[cfg(not(feature = "motor-test"))]
        let mut spi2 = hw::flash::Spi2::new();
        #[cfg(not(feature = "motor-test"))]
        let mut memory = flash::Flash::<{ flash::CAPACITY }>::default();
        #[cfg(not(feature = "motor-test"))]
        let mut recorder = records::Recorder::default();
        #[cfg(not(feature = "motor-test"))]
        let mut log_state = u32::from(spi2.is_some());
        hw::shorten_watchdog()?;
        hw::start_rx(radio);
        #[cfg(feature = "motors")]
        hw::output::init();
        #[cfg(feature = "motors")]
        let mut motors = hw::output::Motors::default();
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
            let raw = battery(adc.read());
            #[cfg(all(feature = "motors", not(feature = "motor-test")))]
            let rpm = motors.rpm(now);
            #[cfg(not(feature = "motors"))]
            let rpm = None;
            #[cfg(not(feature = "motor-test"))]
            let out = controller.tick_with_sensors(
                now,
                if frames.expired(now) { None } else { sample },
                bus.failed,
                rpm,
                raw[0],
            );
            #[cfg(feature = "motor-test")]
            let out = controller.tick(
                now,
                if frames.expired(now) { None } else { sample },
                bus.failed,
            );
            #[cfg(feature = "motors")]
            let (sent, on_schedule) = {
                let frame = motors.update(out.motors, start, now)?;
                (frame.sent(), frame.on_schedule())
            };
            #[cfg(not(feature = "motors"))]
            let (sent, on_schedule) = (true, true);
            if sent {
                frames.sent(now);
            }
            #[cfg(not(feature = "motor-test"))]
            if let Some(spi) = &mut spi2 {
                let age = hw::micros().wrapping_sub(now as u32);
                if age <= 85 {
                    if let Some(first) = memory.first_flight() {
                        let work = hw::cycles().wrapping_sub(start);
                        #[cfg(feature = "motors")]
                        let captured = recorder.capture(
                            now,
                            &controller,
                            sample,
                            !sent && on_schedule,
                            || motors.logged(now),
                        );
                        #[cfg(not(feature = "motors"))]
                        let captured = recorder.capture(now, &controller, sample, true, || [0; 4]);
                        if !captured {
                            recorder.tick(
                                now,
                                &controller,
                                sample,
                                raw[0],
                                work as f32 / (CPU / HZ) as f32,
                                first,
                            );
                        }
                    }
                    if hw::micros().wrapping_sub(now as u32) <= 85 {
                        match memory.tick(spi, recorder.ready(), controller.armed()) {
                            Ok(true) => recorder.release(),
                            Ok(false) if memory.first_flight().is_some() => log_state = 2,
                            Ok(false) => (),
                            Err(fault) => log_state = 3 + fault as u32,
                        }
                    }
                }
            }
            let elapsed = hw::cycles().wrapping_sub(start);
            load.record(elapsed);
            #[cfg(feature = "motors")]
            let fifo = motors.fifo;
            #[cfg(not(feature = "motors"))]
            let fifo = 0;
            #[cfg(not(feature = "motor-test"))]
            let (dropped, log_state, batt_state) = (
                recorder.dropped(),
                log_state,
                battery_code(controller.battery()),
            );
            #[cfg(feature = "motor-test")]
            let (dropped, log_state, batt_state) = (0, 0, 0);
            hw::publish(&load, raw, fifo, dropped, log_state, batt_state);
            let end = clock.read(hw::micros());
            let timely = on_schedule && healthy(now, end, elapsed);
            if !timely {
                controller.overrun();
            }
            if missed || !timely {
                hw::overrun();
            }
            if elapsed != 0 && out.watchdog(timely, missed, end - now) {
                hw::feed();
            }
            #[cfg(not(feature = "motor-test"))]
            let armed = controller.armed();
            #[cfg(feature = "motor-test")]
            let armed = controller.running();
            #[cfg(not(feature = "motor-test"))]
            if !armed {
                console.set_battery(raw[0], controller.battery());
            }
            let time_left =
                serial::can_serve_slot(timely, missed, hw::micros().wrapping_sub(now as u32));
            #[cfg(not(feature = "motor-test"))]
            let live = || Some(controller.live(now, sample));
            #[cfg(feature = "motor-test")]
            let live = || None;
            if text.step_with_live(armed, time_left, &mut usb, &mut console, &mut store, live) {
                if store.used() {
                    text.queue(RESTART);
                    text.finish(&mut usb, hw::micros);
                    // Pads are low and the watchdog is slow. Start again with the saved settings.
                    hw::restart();
                }
                controller.set_arming(console.arming());
                hw::publish_arming(setup::code(controller.arming()));
            }
        }
    }
}
