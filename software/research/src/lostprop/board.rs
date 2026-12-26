//! Code that would run on a board after a lost propeller: f32, no allocation, only `core`.
//! `Watch` finds the bad motor. `SpinDescent` keeps the drone upright and brings it down.
//! Research only: it keeps motors running after a failure, so it is not in the flight kernel.

pub const G: f32 = 9.81;
/// Signs of motors M1 to M4 on roll, pitch and yaw (same as the mixer).
const ROLL: [f32; 4] = [-1., -1., 1., 1.];
const PITCH: [f32; 4] = [1., -1., 1., -1.];
const YAW: [f32; 4] = [1., -1., -1., 1.];

/// What the board believes about the drone. Speeds are squared, as a part of full speed squared.
#[derive(Clone, Copy)]
pub struct Model {
    /// Roll, pitch, yaw (rad/s²) and vertical (m/s²) effect of one motor at full speed.
    pub effect: [f32; 4],
    /// (yaw inertia - roll inertia) / roll inertia.
    pub flat: f32,
    /// Motor time constant, s.
    pub motor_s: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct WatchSet {
    /// Filter of the rotation acceleration, s.
    pub smooth_s: f32,
    /// Missing part of the thrust of a lost motor.
    pub lost: f32,
    /// Largest part of the disturbance that the loss may leave unexplained.
    pub rest: f32,
    pub confirm_s: f32,
    /// The drone must also be falling to this side against its motors: sum of the roll and pitch
    /// speeds in rad/s. Else the kernel still flies it.
    pub falling: f32,
    /// A motor is stopped below this part of the expected squared speed.
    pub stopped: f32,
    pub stopped_s: f32,
    /// Flight time before the watch may act, s.
    pub settle_s: f32,
}

impl WatchSet {
    pub const CHOSEN: Self = Self {
        smooth_s: 0.012,
        lost: 0.6,
        rest: 0.2,
        confirm_s: 0.070,
        falling: 3.,
        stopped: 0.25,
        stopped_s: 0.030,
        settle_s: 1.5,
    };
}

/// One telemetry message per motor: squared speed, or `None` if lost or refused by its checksum.
#[derive(Clone, Copy)]
pub struct Speeds {
    pub held: [f32; 4],
    doubt: [f32; 4],
    silent_s: [f32; 4],
}

impl Default for Speeds {
    fn default() -> Self {
        Self {
            held: [0.; 4],
            doubt: [-1.; 4],
            silent_s: [1.; 4],
        }
    }
}

impl Speeds {
    /// A sudden jump waits for a second message: a damaged one can pass the 4-bit checksum.
    pub fn read(&mut self, messages: [Option<f32>; 4], dt: f32) {
        let near = |a: f32, b: f32| a < 1.5 * b + 0.01 && b < 1.5 * a + 0.01;
        for (i, message) in messages.into_iter().enumerate() {
            match message {
                Some(s) if near(s, self.held[i]) || near(s, self.doubt[i]) => {
                    self.held[i] = s;
                    self.doubt[i] = -1.;
                    self.silent_s[i] = 0.;
                }
                Some(s) => self.doubt[i] = s,
                None => {}
            }
            self.silent_s[i] += dt;
        }
    }
}

/// Finds a motor that no longer gives its thrust. In healthy flight it learns the real thrust of
/// each motor. A lost propeller then leaves a gap with a known shape: a push on roll, pitch, yaw
/// and down, in fixed proportions, that follows the speed of this motor. A knock or a gust rarely
/// has this shape for long. A second check compares each speed with its command.
#[derive(Clone, Copy)]
pub struct Watch {
    model: Model,
    set: WatchSet,
    speeds: Speeds,
    /// Learned thrust of each motor, compared with the model.
    k: [f32; 4],
    /// Missing part of the thrust of each motor, if this motor explains the gap.
    pub missing: [f32; 4],
    gyro: Option<[f32; 3]>,
    seen: [f32; 4],
    push: [f32; 4],
    expected: [f32; 4],
    low_s: [f32; 4],
    slow_s: [f32; 4],
    air_s: f32,
    blind_s: f32,
    /// Learned in healthy flight: command / squared speed, and vertical force / squared speeds.
    pub command: f32,
    pub lift: f32,
    pub zero_z: f32,
    pub climb: f32,
    pub found: Option<usize>,
    /// The speed did not follow the command.
    pub by_speed: bool,
}

impl Watch {
    pub fn new(model: Model, set: WatchSet) -> Self {
        Self {
            model,
            set,
            speeds: Speeds::default(),
            k: [1.; 4],
            missing: [0.; 4],
            gyro: None,
            seen: [0.; 4],
            push: [0.; 4],
            expected: [0.; 4],
            low_s: [0.; 4],
            slow_s: [0.; 4],
            air_s: 0.,
            blind_s: 0.,
            command: 1.,
            lift: model.effect[3],
            zero_z: 0.,
            climb: 0.,
            found: None,
            by_speed: false,
        }
    }

    pub fn effectiveness(&self) -> [f32; 4] {
        self.k
    }

    /// Longest present suspicion, s.
    pub fn longest(&self) -> f32 {
        self.low_s.iter().fold(0., |a: f32, b| a.max(*b))
    }

    /// Long enough in the air to act.
    pub fn settled(&self) -> bool {
        self.air_s >= self.set.settle_s
    }

    /// Last squared speeds accepted.
    pub fn speeds(&self) -> [f32; 4] {
        self.speeds.held
    }

    /// Every loop: new messages of the four motors.
    #[inline]
    pub fn read(&mut self, messages: [Option<f32>; 4], dt: f32) {
        self.speeds.read(messages, dt);
    }

    /// About 500 times per second. `gyro` is the one filtered by the kernel (rad/s), `accel_z`
    /// in m/s², `up_z` the cosine of the tilt, `motors` the last commands.
    pub fn step(
        &mut self,
        gyro: [f32; 3],
        accel_z: f32,
        up_z: f32,
        motors: [f32; 4],
        dt: f32,
    ) -> Option<usize> {
        if self.found.is_some() {
            return self.found;
        }
        let follow = dt / (self.model.motor_s + dt);
        for (e, u) in self.expected.iter_mut().zip(motors) {
            *e += follow * (u - *e);
        }
        let held = self.speeds.held;
        // A motor that says nothing for long counts as following its command.
        let speed: [f32; 4] = core::array::from_fn(|i| {
            if self.speeds.silent_s[i] < 0.03 {
                held[i]
            } else {
                self.expected[i] / self.command
            }
        });
        let part = dt / (self.set.smooth_s + dt);
        let last = self.gyro.replace(gyro).unwrap_or(gyro);
        let turn = self.model.flat * gyro[2];
        let raw = [
            (gyro[0] - last[0]) / dt + turn * gyro[1],
            (gyro[1] - last[1]) / dt - turn * gyro[0],
            (gyro[2] - last[2]) / dt,
            accel_z,
        ];
        for i in 0..4 {
            self.seen[i] += part * (raw[i] - self.seen[i]);
            self.push[i] += part * (speed[i] - self.push[i]);
        }
        let sum: f32 = speed.iter().sum();
        let flying = sum * self.model.effect[3] > 0.45 * G;
        if !flying {
            self.air_s = (self.air_s - 4. * dt).max(0.);
            self.low_s = [0.; 4];
            self.slow_s = [0.; 4];
            return None;
        }
        self.air_s += dt;
        // A hard knock says nothing about the motors.
        if accel_z.abs() > 60. {
            self.blind_s = 0.03;
        }
        self.blind_s -= dt;
        if self.blind_s > 0. {
            return None;
        }
        let matching = self.compare();
        self.learn(accel_z * up_z, sum, motors, dt);
        if self.air_s < self.set.settle_s {
            return None;
        }
        self.decide(speed, matching, gyro, motors, dt)
    }

    /// Slow values from healthy flight, for the descent.
    fn learn(&mut self, vertical: f32, sum: f32, motors: [f32; 4], dt: f32) {
        // Mean of the flight at first, then of about the last 3 s.
        let slow = dt / self.air_s.clamp(dt, 3.);
        let healthy = self.low_s == [0.; 4] && self.slow_s == [0.; 4];
        if healthy {
            let used: f32 = motors.iter().sum();
            self.command += slow * (used / sum - self.command).clamp(-1., 1.);
            self.lift += slow * (vertical / sum - self.lift);
            // The four sign patterns are independent: they give the thrust of each motor.
            let part = self.seen;
            let e = self.model.effect;
            for i in 0..4 {
                let thrust = 0.25
                    * (ROLL[i] * part[0] / e[0]
                        + PITCH[i] * part[1] / e[1]
                        + YAW[i] * part[2] / e[2]
                        + part[3] / e[3]);
                let error = (thrust - self.k[i] * self.push[i]) / self.push[i].max(0.1);
                self.k[i] = (self.k[i] + slow * error.clamp(-1., 1.)).clamp(0.4, 1.6);
            }
            self.zero_z = (self.zero_z + slow * (vertical - G - self.zero_z)).clamp(-0.5, 0.5);
        }
        // Speed of climb, forgotten in 2 s: a long steady climb is not seen.
        self.climb += dt * (vertical - G - self.zero_z - 0.5 * self.climb);
    }

    /// Does the loss of one motor explain the gap between the model and the sensors?
    fn compare(&mut self) -> [bool; 4] {
        // Yaw is noisy: it counts less.
        const WEIGHT: [f32; 4] = [1., 1., 0.1, 0.8];
        const ALL: f32 = 2.9;
        let signs = [ROLL, PITCH, YAW, [1.; 4]];
        let gap: [f32; 4] = core::array::from_fn(|row| {
            let model: f32 = (0..4)
                .map(|j| signs[row][j] * self.k[j] * self.push[j])
                .sum();
            self.seen[row] / self.model.effect[row] - model
        });
        let size: f32 = (0..4).map(|row| WEIGHT[row] * gap[row] * gap[row]).sum();
        core::array::from_fn(|i| {
            let full = (self.k[i] * self.push[i]).max(0.02);
            let along: f32 = (0..4)
                .map(|row| -WEIGHT[row] * signs[row][i] * gap[row])
                .sum();
            let missing = along / (ALL * full);
            self.missing[i] = missing;
            let rest = size / (ALL * full * full) - missing * missing;
            full > 0.05 && missing > self.set.lost && missing < 1.7 && rest < self.set.rest
        })
    }

    fn decide(
        &mut self,
        speed: [f32; 4],
        matching: [bool; 4],
        gyro: [f32; 3],
        motors: [f32; 4],
        dt: f32,
    ) -> Option<usize> {
        let set = self.set;
        let step = |timer: &mut f32, bad: bool| {
            *timer = if bad {
                *timer + dt
            } else {
                (*timer - 2. * dt).max(0.)
            };
        };
        for i in 0..4 {
            step(&mut self.low_s[i], matching[i]);
            let wanted = self.expected[i] / self.command;
            let slow = wanted > 0.08 && speed[i] < set.stopped * wanted;
            step(&mut self.slow_s[i], slow);
            let falling = -ROLL[i] * gyro[0] - PITCH[i] * gyro[1] > set.falling
                && motors[i] > motors[3 - i] + 0.1;
            let lost = self.low_s[i] >= set.confirm_s && falling;
            if lost || self.slow_s[i] >= set.stopped_s {
                self.found = Some(i);
                self.by_speed = !lost;
            }
        }
        self.found
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SpinSet {
    /// Prices used to compute the table of gains, see `gains.rs`.
    pub tilt: f32,
    pub turn: f32,
    /// The motor facing the lost one starts to slow the spin at the first speed (rad/s) and gives
    /// `brake` of the total thrust at the second.
    pub brake_from: f32,
    pub brake_full: f32,
    pub brake: f32,
    /// Part of the weight left to gravity, and its growth per second: the drone must come down.
    pub sink: f32,
    pub sink_more: f32,
    /// Reaction to the estimated speed (1/s), its memory (s) and the most extra thrust.
    pub hold: f32,
    pub memory_s: f32,
    pub extra: f32,
    /// This reaction fades out in this time, s: while turning, a sensor away from the centre
    /// reads a false force of some m/s², and a drone that trusts it climbs away.
    pub fade_s: f32,
    /// Longest descent, s.
    pub longest_s: f32,
}

/// Gains for spins from 0 to 40 rad/s: tilt, rotation and torque, each as a complex number.
pub type Table = [[[f32; 2]; 3]; 9];
pub const SPIN_STEP: f32 = 5.;

fn times(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
}

/// Descent on three motors. The drone turns: only its propeller axis is kept vertical.
#[derive(Clone, Copy)]
pub struct SpinDescent {
    set: SpinSet,
    table: Table,
    /// Rotation acceleration for a full command on one axis, and shape of the inertia.
    strength: f32,
    flat: f32,
    lost: usize,
    /// Vertical seen from the drone.
    up: [f32; 3],
    climb: f32,
    zero_z: f32,
    /// Sum of the four squared speeds that carries the drone, and command / squared speed.
    carry: f32,
    command: f32,
    speeds: Speeds,
    /// Last commands behind the delay of a motor.
    asked: [f32; 4],
    motor_s: f32,
    time_s: f32,
    shock: u8,
    over_s: f32,
}

/// Sine from -pi to pi, error under 0.0002.
fn sine(x: f32) -> f32 {
    use core::f32::consts::{FRAC_PI_2, PI};
    let x = if x > FRAC_PI_2 {
        PI - x
    } else if x < -FRAC_PI_2 {
        -PI - x
    } else {
        x
    };
    let y = x * x;
    x * (1. - y * (1. / 6. - y * (1. / 120. - y * (1. / 5040.))))
}

fn cosine(x: f32) -> f32 {
    sine(core::f32::consts::FRAC_PI_2 - x.abs())
}

/// Vertical seen from the drone, from roll and pitch in rad.
pub fn vertical([roll, pitch, _]: [f32; 3]) -> [f32; 3] {
    let flat = cosine(pitch);
    [-sine(pitch), sine(roll) * flat, cosine(roll) * flat]
}

impl SpinDescent {
    pub fn new(set: SpinSet, table: Table, lost: usize, angles: [f32; 3], watch: &Watch) -> Self {
        let mut asked = watch.expected;
        asked[lost] = 0.;
        // Thrust of the three good motors only. A mean that also counts the bad one, learned while
        // the loss was not seen yet, makes the motors push too much: the drone climbs away.
        let good = (watch.k.iter().sum::<f32>() - watch.k[lost]) / 3. * watch.model.effect[3];
        let lift = watch.lift.max(good);
        Self {
            set,
            table,
            strength: 4. * watch.model.effect[0],
            flat: watch.model.flat,
            lost,
            up: vertical(angles),
            climb: watch.climb,
            zero_z: watch.zero_z,
            carry: G / lift.clamp(0.4 * watch.model.effect[3], 1.6 * watch.model.effect[3]),
            command: watch.command.clamp(0.7, 2.5),
            speeds: watch.speeds,
            asked,
            motor_s: watch.model.motor_s,
            time_s: 0.,
            shock: 0,
            over_s: 0.,
        }
    }

    pub fn climb(&self) -> f32 {
        self.climb
    }

    /// Commands from 0 to 1, or `None` to stop the motors: ground, upside down or too long.
    pub fn step(
        &mut self,
        gyro: [f32; 3],
        accel: [f32; 3],
        messages: [Option<f32>; 4],
        dt: f32,
    ) -> Option<[f32; 4]> {
        let set = self.set;
        self.weigh(messages, dt);
        self.time_s += dt;
        self.turn(gyro, dt);
        let uz = self.up[2];

        // Only the propeller axis: turning adds a large false force on the two others.
        let lift = accel[2].clamp(-20., 30.) * uz;
        // An accelerometer cannot hold a speed for long: without this memory the drone climbs away.
        self.climb += dt * (lift - G - self.zero_z - self.climb / set.memory_s);
        let hit = (accel[2] - G).abs() > 30. || accel[0].abs().max(accel[1].abs()) > 60.;
        self.shock = if hit { self.shock + 1 } else { 0 };
        self.over_s = if uz < 0.2 { self.over_s + dt } else { 0. };
        if self.shock >= 3 || self.over_s > 0.35 || self.time_s > set.longest_s {
            return None;
        }

        let rest = 1. - set.sink - set.sink_more * self.time_s;
        let trust = (1. - self.time_s / set.fade_s).max(0.);
        let want = rest + trust * (set.hold * (1. / G) * -self.climb).clamp(-0.3, set.extra);
        let total = self.carry * self.command * want.max(0.3) / uz.max(0.7);
        let speed = gyro[2].abs();
        let part = ((speed - set.brake_from) / (set.brake_full - set.brake_from)).clamp(0., 1.);
        let facing = total * set.brake * part;
        let [x, y] = self.tilt(gyro, facing);
        let out = self.share(total, facing, x, y);
        let follow = dt / (self.motor_s + dt);
        for (a, u) in self.asked.iter_mut().zip(out) {
            *a += follow * (u - *a);
        }
        Some(out)
    }

    /// Thrust does not follow the command in a straight line, and the battery sags: the motor
    /// speeds tell which command gives the wanted speed.
    fn weigh(&mut self, messages: [Option<f32>; 4], dt: f32) {
        self.speeds.read(messages, dt);
        let (mut used, mut got) = (0., 0.);
        for i in 0..4 {
            if i != self.lost && self.speeds.silent_s[i] < 0.03 {
                used += self.asked[i];
                got += self.speeds.held[i];
            }
        }
        if got > 0.3 {
            let change = (used / got).clamp(0.7, 2.5) - self.command;
            self.command += dt / 0.15 * change;
        }
    }

    /// Correction of roll and pitch. The facing motor pushes on one side: at a steady spin this
    /// only gives a small constant tilt that turns with the drone, so it is not fought.
    fn tilt(&self, [p, q, r]: [f32; 3], facing: f32) -> [f32; 2] {
        let speed = r.abs();
        let at = (speed * (1. / SPIN_STEP)).min(7.99);
        let n = at as usize;
        let part = at - n as f32;
        let (low, high) = (&self.table[n], &self.table[n + 1]);
        let gain = |i: usize, turned: f32| {
            let v = |c: usize| low[i][c] + part * (high[i][c] - low[i][c]);
            // The other direction of spin is the mirror image.
            if r < 0. {
                [turned * v(0), -turned * v(1)]
            } else {
                [v(0), v(1)]
            }
        };
        let side = [
            -0.25 * ROLL[self.lost] * facing,
            -0.25 * PITCH[self.lost] * facing,
        ];
        let effect = self.strength / (self.flat * r.clamp(-40., 40.).abs().max(8.).copysign(r));
        // Steady rotation and tilt: w = i b t / (f r), u = w / r.
        let still = [-effect * side[1], effect * side[0]];
        let lean = 1. / speed.max(8.).copysign(r);
        // Upside down, the sine gets smaller: keep it large.
        let more = if self.up[2] < 0. { 2. } else { 1. };
        let u = [
            more * self.up[0] - lean * still[0],
            more * self.up[1] - lean * still[1],
        ];
        let w = [p - still[0], q - still[1]];
        let a = &self.asked;
        let sum = |s: [f32; 4]| 0.25 * (0..4).map(|i| s[i] * a[i]).sum::<f32>();
        let t = [sum(ROLL) - side[0], sum(PITCH) - side[1]];
        let parts = [
            times(gain(0, -1.), u),
            times(gain(1, 1.), w),
            times(gain(2, 1.), t),
        ];
        [0, 1].map(|c| (-parts[0][c] - parts[1][c] - parts[2][c]).clamp(-0.4, 0.4))
    }

    fn turn(&mut self, [p, q, r]: [f32; 3], dt: f32) {
        let rate = |[x, y, z]: [f32; 3]| [r * y - q * z, p * z - r * x, q * x - p * y];
        let first = rate(self.up);
        let half = core::array::from_fn(|i| self.up[i] + 0.5 * dt * first[i]);
        let full = rate(half);
        for (u, d) in self.up.iter_mut().zip(full) {
            *u += dt * d;
        }
        let square: f32 = self.up.iter().map(|u| u * u).sum();
        let fix = 1.5 - 0.5 * square;
        self.up = self.up.map(|u| u * fix);
    }

    fn share(&self, total: f32, facing: f32, x: f32, y: f32) -> [f32; 4] {
        let (rx, ry) = (ROLL[self.lost], PITCH[self.lost]);
        let side = 0.5 * (total - facing);
        let (dx, dy) = (2. * rx * x, 2. * ry * y);
        let mut out = core::array::from_fn(|i| {
            if i == self.lost {
                0.
            } else if ROLL[i] == rx {
                side + dx
            } else if PITCH[i] == ry {
                side + dy
            } else {
                facing - dx - dy
            }
        });
        let top = out.iter().fold(1_f32, |a, b| a.max(*b)) - 1.;
        for (i, m) in out.iter_mut().enumerate() {
            if i != self.lost {
                *m = (*m - top).clamp(0., 1.);
            }
        }
        out
    }
}
