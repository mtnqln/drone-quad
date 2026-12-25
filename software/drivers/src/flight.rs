//! One loop of the flight controller: radio and sensor, arming gate, kernel, motor frames.
//! The board code pushes the radio bytes, calls `tick` on time and sends the frames.
//! It must also have a watchdog: without a call, nothing here can stop the motors.
use crate::{
    arming::{accel_level, angles_level, Gate, State},
    dshot,
    icm42688::{Bus, Config, Fault, Icm42688, Rotation},
    radio::Radio,
};
use controle::{guard::Request, Profil, Sortie, Vol};

pub struct Flight<const F: u32> {
    pub radio: Radio,
    imu: Icm42688,
    gate: Gate,
    kernel: Vol<F>,
    last_angles: Option<[f32; 3]>,
    bidirectional: bool,
}

pub struct Output {
    /// DShot words of M1 to M4, in the motor order of the kernel.
    pub frames: [u16; 4],
    pub state: State,
    pub imu: Option<Fault>,
    pub kernel: Sortie,
}

impl<const F: u32> Flight<F> {
    /// The sensor rate follows the loop rate `F`.
    pub fn new(
        radio: Radio,
        board: Rotation,
        profile: Profil,
        bidirectional: bool,
    ) -> Option<Self> {
        Some(Self {
            radio,
            imu: Icm42688::new(Config::new(F, board)?),
            gate: Gate::default(),
            kernel: Vol::initialiser(profile)?,
            last_angles: None,
            bidirectional,
        })
    }

    /// `rpm` is the mean mechanical speed of the motors measured for this loop, if any.
    pub fn tick(
        &mut self,
        bus: &mut impl Bus,
        now_us: u64,
        rpm: Option<f32>,
        assist: Option<Request>,
    ) -> Output {
        self.radio.quiet(now_us);
        let reading = self.imu.poll(bus, now_us);
        let tilt_ok = reading.is_ok_and(|s| accel_level(s.accel))
            && self.last_angles.is_none_or(angles_level);
        let request = self.gate.update(
            now_us,
            self.radio.request_for_gate(now_us),
            reading.is_ok(),
            tilt_ok,
            self.radio.assist_requested(),
        );
        let mut measured = self
            .imu
            .measurements(&reading, now_us, self.radio.assist_requested());
        measured.rpm = rpm.map(|r| (now_us, r));
        let kernel = self.kernel.pas(measured, request, assist);
        self.last_angles = Some(kernel.angles);
        let motors = self.gate.motors(kernel.mode, kernel.moteurs);
        let frame = |i: usize| dshot::encode(motors.map(|m| m[i]), self.bidirectional);
        Output {
            frames: [0, 1, 2, 3].map(frame),
            state: self.gate.state(),
            imu: reading.err(),
            kernel,
        }
    }
}
