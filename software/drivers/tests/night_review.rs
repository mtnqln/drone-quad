//! Adversarial night review test for drivers::flight::Flight after a frozen-gyro Stop.
use controle::{guard::Mode, Profil};
use drivers::{
    dshot,
    flight::Flight,
    icm42688::{Bus, Rotation},
    radio::{Mapping, Radio},
};

struct FrozenImu {
    regs: [u8; 128],
    frozen: bool,
    tick: u64,
}

impl Default for FrozenImu {
    fn default() -> Self {
        let mut regs = [0; 128];
        regs[0x2d] = 0x10;
        regs[0x4c] = 0x30;
        regs[0x4d] = 0x91;
        regs[0x4f] = 6;
        regs[0x50] = 6;
        regs[0x75] = 0x47;
        Self {
            regs,
            frozen: false,
            tick: 0,
        }
    }
}

impl FrozenImu {
    fn sample(&mut self) {
        self.tick += 1;
        if self.regs[0x4e] == 0x0f {
            let gx: i16 = if self.frozen {
                40
            } else {
                (self.tick % 5) as i16
            };
            let raw: [i16; 6] = [0, 0, 2048, gx, 0, 0];
            for (i, v) in raw.iter().enumerate() {
                self.regs[0x1f + 2 * i..0x21 + 2 * i].copy_from_slice(&v.to_be_bytes());
            }
            self.regs[0x2d] |= 8;
        }
    }
}

impl Bus for FrozenImu {
    fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
        let i = usize::from(r);
        out.copy_from_slice(&self.regs[i..i + out.len()]);
        if (i..i + out.len()).contains(&0x2d) {
            self.regs[0x2d] = 0;
        }
        Some(())
    }
    fn write(&mut self, r: u8, v: u8) -> Option<()> {
        if r == 0x11 && v & 1 == 1 {
            self.regs[0x2d] = 0x10;
            self.regs[0x4e] = 0;
        } else {
            self.regs[usize::from(r)] = v;
        }
        Some(())
    }
}

fn ibus(arm: bool, throttle: u16) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let v = match i {
            2 => throttle,
            4 if arm => 2000,
            4 => 1000,
            5 => 1000,
            _ => 1500,
        };
        pair.copy_from_slice(&v.to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}

/// Defect 3 end-to-end in drivers::flight::Flight: after a frozen-gyro Stop, flipping the arm
/// switch OFF and back ON in 14 ms (< 50 ms) while the gyro stays frozen must keep all motors
/// at DShot stop (never spin for 50 ms).
#[test]
fn frozen_gyro_stop_in_flight_cannot_rearm_on_quick_switch_cycle() {
    let stop = dshot::encode(None, true);
    let profil = Profil {
        gaz_descente: 0.25,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    };
    let mut flight = Flight::<8000>::new(
        Radio::new(Mapping::ASSUMED).unwrap(),
        Rotation::IDENTITY,
        profil,
        true,
    )
    .unwrap();
    let mut imu = FrozenImu::default();
    let mut now = 0u64;

    // Boot IMU and accumulate > 1 s of good disarmed radio.
    for i in 0..9500u64 {
        now += 125;
        imu.sample();
        if i % 56 == 0 {
            for b in ibus(false, 1000) {
                flight.radio.push(b, now);
            }
        }
        let out = flight.tick(&mut imu, now, None, None);
        assert_eq!(out.frames, [stop; 4]);
    }

    // Arm and fly briefly.
    for (arm, thr) in [(true, 1000), (true, 1400)] {
        now += 125;
        imu.sample();
        for b in ibus(arm, thr) {
            flight.radio.push(b, now);
        }
        let out = flight.tick(&mut imu, now, None, None);
        assert_eq!(out.kernel.mode, Mode::Pilot);
        assert!(out.frames.iter().all(|f| *f != stop));
    }

    // Freeze gyro until Stop.
    imu.frozen = true;
    let mut stopped = false;
    for i in 0..500u64 {
        now += 125;
        imu.sample();
        if i % 56 == 0 {
            for b in ibus(true, 1400) {
                flight.radio.push(b, now);
            }
        }
        let out = flight.tick(&mut imu, now, None, None);
        if out.kernel.mode == Mode::Stop {
            assert_eq!(out.frames, [stop; 4]);
            stopped = true;
            break;
        }
    }
    assert!(stopped);

    // Stay in Stop for a few ticks, then cycle switch OFF for 14 ms (< 50 ms) and back ON.
    for _ in 0..10 {
        now += 125;
        imu.sample();
        let out = flight.tick(&mut imu, now, None, None);
        assert_eq!(out.frames, [stop; 4]);
    }
    for i in 0..112u64 {
        now += 125;
        imu.sample();
        if i % 56 == 0 {
            for b in ibus(false, 1000) {
                flight.radio.push(b, now);
            }
        }
        let out = flight.tick(&mut imu, now, None, None);
        assert_eq!(out.frames, [stop; 4]);
    }
    for i in 0..500u64 {
        now += 125;
        imu.sample();
        if i % 56 == 0 {
            for b in ibus(true, 1000) {
                flight.radio.push(b, now);
            }
        }
        let out = flight.tick(&mut imu, now, None, None);
        assert_eq!(
            out.frames, [stop; 4],
            "Flight spun motors on still-frozen gyro at tick {i}"
        );
    }
}
