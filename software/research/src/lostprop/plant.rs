//! Rigid body for broken drones. `simu` ties the speed of a motor to its thrust; here a motor
//! can turn without its propeller. Also: swirl torque, ground contact, uneven air of the
//! descent. Every number is an assumption. Not modelled: rotor inertia, bending, blade strikes.
use simu::{
    params::ParamsDrone,
    params_generes::{GRAVITE_M_S2 as G, SIGNES_LACET, SIGNES_ROULIS, SIGNES_TANGAGE},
};

pub type V3 = [f64; 3];
pub type V4 = [f64; 4];

pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn add(a: V3, k: f64, b: V3) -> V3 {
    std::array::from_fn(|i| a[i] + k * b[i])
}
pub fn to_world([w, x, y, z]: V4, v: V3) -> V3 {
    let t = cross([x, y, z], v).map(|c| 2. * c);
    add(add(v, w, t), 1., cross([x, y, z], t))
}
pub fn to_body([w, x, y, z]: V4, v: V3) -> V3 {
    to_world([w, -x, -y, -z], v)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fault {
    None,
    /// The propeller leaves, the motor goes on.
    Propeller,
    /// This part of the thrust is left.
    Broken(f64),
    /// The motor stops with this time constant, s. A jam or a burnt ESC.
    Stops(f64),
    /// The ESC is silent and off for 0.3 s, then obeys again.
    Reset,
    /// Two motors that face each other lose their propellers.
    TwoOpposite,
}

#[derive(Clone, Copy)]
pub struct Body {
    pub mass: f64,
    pub inertia: V3,
    pub arm: f64,
    /// Thrust of one motor at full speed, N.
    pub full_n: f64,
    pub swirl: f64,
    pub drag: f64,
    pub damping: V3,
    pub motor_s: f64,
    pub factors: V4,
    pub position: V3,
    pub speed: V3,
    pub q: V4,
    pub omega: V3,
    /// Squared speed of each motor, 1 at full speed.
    pub spin2: V4,
    pub fault: Fault,
    pub bad: usize,
    pub since_s: f64,
    /// Squared speed without a propeller, compared with the same command with one.
    pub free: f64,
    /// Force without gravity at the centre, body axes, m/s².
    pub force: V3,
    pub turn_rate: V3,
    pub touching: bool,
}

const HALF_HEIGHT: f64 = 0.03;

impl Body {
    pub fn new(p: &ParamsDrone, height: f64) -> Self {
        let full_n = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        Self {
            mass: p.masse_totale_kg,
            inertia: p.inertie_kg_m2,
            arm: p.bras_levier_xy_m,
            full_n,
            swirl: p.ratio_couple_poussee_m,
            drag: p.trainee_lineaire_n_s_m,
            damping: [p.amortissement_angulaire; 3],
            motor_s: p.constante_temps_moteur_s,
            factors: [1.; 4],
            position: [0., 0., height],
            speed: [0.; 3],
            q: [1., 0., 0., 0.],
            omega: [0.; 3],
            spin2: if height > 0.1 {
                [p.poids_n() / (4. * full_n); 4]
            } else {
                [0.; 4]
            },
            fault: Fault::None,
            bad: 0,
            since_s: 0.,
            free: 1.3,
            force: [0., 0., G],
            turn_rate: [0.; 3],
            touching: height < 0.1,
        }
    }
    fn is_bad(&self, i: usize) -> bool {
        i == self.bad || (self.fault == Fault::TwoOpposite && i == 3 - self.bad)
    }
    /// Part of the thrust that the speed of this motor still gives.
    fn blade(&self, i: usize) -> f64 {
        match self.fault {
            Fault::Propeller | Fault::TwoOpposite if self.is_bad(i) => 0.,
            Fault::Broken(left) if self.is_bad(i) => left,
            _ => 1.,
        }
    }
    pub fn silent(&self) -> [bool; 4] {
        let off = self.fault == Fault::Reset && self.since_s < 0.3;
        std::array::from_fn(|i| off && i == self.bad)
    }
    /// Highest squared speed of the motors that still carry a propeller.
    pub fn blades(&self) -> f64 {
        (0..4)
            .filter(|i| self.blade(*i) > 0.)
            .fold(0., |m, i| self.spin2[i].max(m))
    }
    pub fn tilt_deg(&self) -> f64 {
        let up = 1. - 2. * (self.q[1] * self.q[1] + self.q[2] * self.q[2]);
        up.clamp(-1., 1.).acos().to_degrees()
    }
    fn feet(&self) -> [V3; 8] {
        std::array::from_fn(|n| {
            let (i, side) = (n % 4, if n < 4 { -1. } else { 1. });
            [
                -SIGNES_TANGAGE[i] * self.arm,
                SIGNES_ROULIS[i] * self.arm,
                side * HALF_HEIGHT,
            ]
        })
    }
    /// Height of the lowest corner, m.
    pub fn clearance(&self) -> f64 {
        let low = self.feet().map(|f| to_world(self.q, f)[2]);
        self.position[2] + low.into_iter().fold(f64::MAX, f64::min)
    }

    /// `asked`: squared speed that each command gives. `air`: wind in m/s. `push`: extra torque
    /// in N m. `uneven`: change of the thrust of each propeller.
    pub fn step(&mut self, asked: V4, air: V3, push: (V3, V3), uneven: V4, dt: f64) {
        self.since_s += dt;
        for (i, wanted) in asked.into_iter().enumerate() {
            let mut wanted = wanted * self.factors[i];
            let mut tau = if wanted < self.spin2[i] { 1.5 } else { 1. } * self.motor_s;
            if self.is_bad(i) {
                match self.fault {
                    Fault::Propeller | Fault::TwoOpposite => {
                        wanted = (wanted * self.free).min(1.8);
                        tau *= 0.6;
                    }
                    Fault::Broken(left) => wanted *= 1. + 0.3 * (1. - left),
                    Fault::Stops(s) => (wanted, tau) = (0., s),
                    Fault::Reset if self.since_s < 0.3 => (wanted, tau) = (0., 0.08),
                    _ => {}
                }
            }
            self.spin2[i] += (1. - (-dt / tau).exp()) * (wanted - self.spin2[i]);
        }
        // Lift near the ground and in the own wake, as in `simu::effects`.
        let sink = air[2] - self.speed[2];
        let near = 0.15 * (1. - (self.position[2] - HALF_HEIGHT) / (2. * self.arm)).clamp(0., 1.);
        let wake = 0.25 * ((sink - 2.) / 3.).clamp(0., 1.);
        let gain = (1. + near) * (1. - wake);
        let thrust: V4 = std::array::from_fn(|i| {
            self.full_n * self.spin2[i] * self.blade(i) * gain * (1. + uneven[i])
        });
        let sum = |s: V4| (0..4).map(|i| s[i] * thrust[i]).sum::<f64>();
        let torque = [
            self.arm * sum(SIGNES_ROULIS),
            self.arm * sum(SIGNES_TANGAGE),
            self.swirl * sum(SIGNES_LACET),
        ];
        let start = *self;
        let (a, r, dq) = self.rates(sum([1.; 4]), torque, air, push);
        let h = 0.5 * dt;
        self.position = add(start.position, h, start.speed);
        self.speed = add(start.speed, h, a);
        self.omega = add(start.omega, h, r);
        self.q = std::array::from_fn(|i| start.q[i] + h * dq[i]);
        let mid = self.speed;
        let (a, r, dq) = self.rates(sum([1.; 4]), torque, air, push);
        self.position = add(start.position, dt, mid);
        self.speed = add(start.speed, dt, a);
        self.omega = add(start.omega, dt, r);
        let q: V4 = std::array::from_fn(|i| start.q[i] + dt * dq[i]);
        let n = q.iter().map(|x| x * x).sum::<f64>().sqrt();
        self.q = q.map(|x| x / n);
        self.turn_rate = r;
        assert!(self.position[2].is_finite() && self.omega[2].is_finite());
    }

    fn rates(&mut self, lift: f64, motors: V3, air: V3, push: (V3, V3)) -> (V3, V3, V4) {
        let wind = add(air, -1., self.speed);
        let mut outside = add(push.0, self.drag, wind);
        let mut torque = add(motors, 1., push.1);
        for (axis, t) in torque.iter_mut().enumerate() {
            *t -= self.damping[axis] * self.omega[axis];
        }
        // Eight corners on soft ground: spring, damper and friction.
        let stiff = 0.25 * self.mass * 28. * 28.;
        let damp = 0.8 * (0.25 * stiff * self.mass).sqrt();
        self.touching = false;
        for foot in self.feet() {
            let r = to_world(self.q, foot);
            let depth = -(self.position[2] + r[2]);
            if depth <= 0. {
                continue;
            }
            self.touching = true;
            let v = add(self.speed, 1., to_world(self.q, cross(self.omega, foot)));
            let part = damp * (depth / 0.025).min(1.);
            let up = (stiff * depth - part * v[2]).max(0.);
            let slide = v[0].hypot(v[1]).max(1e-6);
            let rub = -(part * slide).min(0.85 * up) / slide;
            let f = [rub * v[0], rub * v[1], up];
            outside = add(outside, 1., f);
            torque = add(torque, 1., cross(foot, to_body(self.q, f)));
        }
        self.force = add(
            [0., 0., lift / self.mass],
            1. / self.mass,
            to_body(self.q, outside),
        );
        let mut a = to_world(self.q, self.force);
        a[2] -= G;
        let [ix, iy, iz] = self.inertia;
        let [p, q, r] = self.omega;
        let turn = [
            (torque[0] - (iz - iy) * q * r) / ix,
            (torque[1] - (ix - iz) * r * p) / iy,
            (torque[2] - (iy - ix) * p * q) / iz,
        ];
        let [w, x, y, z] = self.q;
        let dq = [
            0.5 * (-x * p - y * q - z * r),
            0.5 * (w * p + y * r - z * q),
            0.5 * (w * q - x * r + z * p),
            0.5 * (w * r + x * q - y * p),
        ];
        (a, turn, dq)
    }
}
