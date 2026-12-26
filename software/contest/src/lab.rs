//! One control law with switches (issue 278): our cascade, the classic controller, and every step
//! between them, with the same protections. Each value set alone shows what it brings.
//!
//! With [`LabParams::ours`] the law gives the same motor values as `controle::cascade`, with
//! [`LabParams::classic`] the same as [`crate::classic::ClassicLaw`]. Both are tested.
//!
//! The model of the stick (`stick_ff`, `model_i`, `ref_hz`) is the usual "two degrees of freedom"
//! control: the pilot's command has its own path, so that it changes nothing in the reaction to
//! gusts and knocks. Source: K. J. Astrom and T. Hagglund, "Advanced PID Control", ISA, 2006.

use crate::{
    classic::{even_bw, step_rpm_notch_bw, ClassicParams, RegaliaNotch},
    math::{mix_limited, pt1_alpha, LatticeNotch},
    shell::{ControlLaw, LawInput},
};
use controle::Gains;

/// All settings. A share goes from 0 (off) to 1 (on).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LabParams {
    pub angle_kp: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub yaw_kp: f32,
    pub yaw_ki: f32,
    /// Limit of the effort of the derivative.
    pub d_clamp: f32,
    /// Classic: effort for the change of the wanted turn rate, in s.
    pub k_ff: f32,
    /// Effort for the change of the pilot's angle only, in s/rad.
    pub stick_ff: f32,
    /// Share of the stick model in the integral: it sums only what the model does not expect.
    pub model_i: f32,
    /// Share of the slower integral while the wanted rate changes.
    pub relax: f32,
    /// Share of the classic gyro filters, instead of the ones of the kernel.
    pub own_filter: f32,
    /// 1: the notches, ours and the classic ones, keep the same width in Hz over 2 kHz instead of
    /// growing with the rate.
    pub even: f32,
    /// Share of the low-pass filter on the derivative.
    pub d_soft: f32,
    pub d_lpf_hz: f32,
    pub gyro_lpf_hz: f32,
    /// Speed of the stick model (Hz), 0 for none.
    pub ref_hz: f32,
}

/// Number of settings of [`LabParams`].
pub const SIZE: usize = 17;

impl LabParams {
    pub const NAMES: [&'static str; SIZE] = [
        "angle_kp",
        "kp",
        "ki",
        "kd",
        "yaw_kp",
        "yaw_ki",
        "d_clamp",
        "k_ff",
        "stick_ff",
        "model_i",
        "relax",
        "own_filter",
        "even",
        "d_soft",
        "d_lpf_hz",
        "gyro_lpf_hz",
        "ref_hz",
    ];

    /// The structure of the kernel.
    pub const fn ours(g: Gains) -> Self {
        Self {
            angle_kp: g.angle_kp,
            kp: g.kp,
            ki: g.ki,
            kd: g.kd,
            yaw_kp: g.yaw_kp,
            yaw_ki: g.yaw_ki,
            d_clamp: 0.065,
            k_ff: 0.0,
            stick_ff: 0.0,
            model_i: 0.0,
            relax: 0.0,
            own_filter: 0.0,
            even: 0.0,
            d_soft: 0.0,
            d_lpf_hz: 60.0,
            gyro_lpf_hz: 90.0,
            ref_hz: 0.0,
        }
    }

    /// The structure of the classic controller.
    pub const fn classic(p: ClassicParams) -> Self {
        Self {
            angle_kp: p.angle_kp,
            kp: p.kp,
            ki: p.ki,
            kd: p.kd,
            yaw_kp: p.yaw_kp,
            yaw_ki: p.yaw_ki,
            d_clamp: 0.12,
            k_ff: p.k_ff,
            stick_ff: 0.0,
            model_i: 0.0,
            relax: 1.0,
            own_filter: 1.0,
            even: 0.0,
            d_soft: 1.0,
            d_lpf_hz: p.d_lpf_hz,
            gyro_lpf_hz: p.gyro_lpf_hz,
            ref_hz: 0.0,
        }
    }

    pub fn array(&self) -> [f32; SIZE] {
        [
            self.angle_kp,
            self.kp,
            self.ki,
            self.kd,
            self.yaw_kp,
            self.yaw_ki,
            self.d_clamp,
            self.k_ff,
            self.stick_ff,
            self.model_i,
            self.relax,
            self.own_filter,
            self.even,
            self.d_soft,
            self.d_lpf_hz,
            self.gyro_lpf_hz,
            self.ref_hz,
        ]
    }

    pub fn from_array(v: [f32; SIZE]) -> Self {
        Self {
            angle_kp: v[0],
            kp: v[1],
            ki: v[2],
            kd: v[3],
            yaw_kp: v[4],
            yaw_ki: v[5],
            d_clamp: v[6],
            k_ff: v[7],
            stick_ff: v[8],
            model_i: v[9],
            relax: v[10],
            own_filter: v[11],
            even: v[12],
            d_soft: v[13],
            d_lpf_hz: v[14],
            gyro_lpf_hz: v[15],
            ref_hz: v[16],
        }
    }

    /// Only the gains change with the stage: the filters and the stick model always run.
    fn mix(a: Self, b: Self, share: f32) -> Self {
        let (from, to) = (a.array(), b.array());
        let mixed = Self::from_array(core::array::from_fn(|i| {
            from[i] + share * (to[i] - from[i])
        }));
        Self {
            d_lpf_hz: b.d_lpf_hz,
            gyro_lpf_hz: b.gyro_lpf_hz,
            ref_hz: b.ref_hz,
            even: b.even,
            ..mixed
        }
    }
}

const TODAY: LabParams = LabParams::ours(Gains::DEFAULT);
/// As in `controle::cascade`: windows of the change between the two stages.
const BLEND: u8 = 100;
const I_CLAMP: f32 = 0.2;
const LOW_THROTTLE: f32 = 0.08;

/// Same rule as `controle::stage`, which is private.
#[derive(Clone, Copy, Default)]
struct Stage {
    low_us: u32,
    wait_us: u32,
}

impl Stage {
    fn step(
        &mut self,
        confirmed: bool,
        [roll, pitch, _]: [f32; 3],
        gyro: [f32; 3],
        throttle: f32,
        dt_us: u32,
    ) -> bool {
        const CALM_US: u32 = 1_500_000;
        if !confirmed {
            *self = Self::default();
            return false;
        }
        if throttle <= controle::guard::LOW_THROTTLE {
            self.low_us = self.low_us.saturating_add(dt_us);
            if self.low_us >= 500_000 {
                self.wait_us = CALM_US;
            }
        } else {
            self.low_us = 0;
            if gyro.iter().any(|g| g.abs() > 7.0) {
                self.wait_us = CALM_US;
            } else if throttle > 0.15 && roll.abs() < 0.75 && pitch.abs() < 0.75 {
                self.wait_us = self.wait_us.saturating_sub(dt_us);
            }
        }
        self.wait_us == 0
    }
}

/// The pilot's angle, smoothed by a second order model without overshoot.
#[derive(Clone, Copy, Default)]
struct StickModel {
    angle: f32,
    rate: f32,
}

#[derive(Clone, Copy)]
pub struct LabLaw {
    flight: LabParams,
    now: LabParams,
    staged: bool,
    stage: Stage,
    blend: u8,
    rpm_notches: [[LatticeNotch; 2]; 3],
    dyn_notches: [RegaliaNotch; 3],
    bw: Option<(f32, f32)>,
    gyro_lpf: [f32; 3],
    sp_filt: [f32; 3],
    prev_sp_filt: Option<[f32; 3]>,
    prev_gyro: Option<[f32; 3]>,
    d_filt: [f32; 2],
    model: Option<[StickModel; 2]>,
    stick: Option<[f32; 2]>,
    integral: [f32; 3],
}

impl LabLaw {
    /// With `staged`, today's gains fly until the takeoff check is over, and after a knock.
    pub fn new(flight: LabParams, staged: bool) -> Self {
        Self {
            flight,
            now: if staged { TODAY } else { flight },
            staged,
            stage: Stage::default(),
            blend: 0,
            rpm_notches: [[LatticeNotch::default(); 2]; 3],
            dyn_notches: [RegaliaNotch::new(); 3],
            bw: None,
            gyro_lpf: [0.0; 3],
            sp_filt: [0.0; 3],
            prev_sp_filt: None,
            prev_gyro: None,
            d_filt: [0.0; 2],
            model: None,
            stick: None,
            integral: [0.0; 3],
        }
    }

    /// Difference between the model and the pilot's angle, and turn rate of the model.
    fn step_model(&mut self, inp: &LawInput) -> [(f32, f32); 2] {
        let hz = self.flight.ref_hz;
        if hz <= 0.0 {
            return [(0.0, 0.0); 2];
        }
        let t = [inp.target[0], inp.target[1]];
        let w = core::f32::consts::TAU * hz;
        let still = t.map(|angle| StickModel { angle, rate: 0.0 });
        let mut m = self.model.unwrap_or(still);
        for (s, t) in m.iter_mut().zip(t) {
            let accel = w * w * (t - s.angle) - 2.0 * w * s.rate;
            s.rate += accel * inp.dt;
            s.angle += s.rate * inp.dt;
        }
        self.model = Some(m);
        core::array::from_fn(|a| (m[a].angle - t[a], m[a].rate))
    }

    /// Change of the pilot's angles (rad/s), smoothed as in the classic controller.
    fn step_stick(&mut self, inp: &LawInput, alpha: f32) -> [f32; 2] {
        let mut s = self.stick.unwrap_or([inp.target[0], inp.target[1]]);
        let change = core::array::from_fn(|a| {
            let step = alpha * (inp.target[a] - s[a]);
            s[a] += step;
            step * inp.hz
        });
        self.stick = Some(s);
        change
    }

    /// The gyro of the kernel, or the one of the classic filters.
    fn gyro(&mut self, inp: &LawInput, dt: f32, hz: f32) -> [f32; 3] {
        if self.flight.own_filter == 0.0 {
            return inp.filt_gyro;
        }
        let alpha = pt1_alpha(dt, self.flight.gyro_lpf_hz);
        let bw = self.bw.unwrap_or(LatticeNotch::DEFAULT_BW);
        let own: [f32; 3] = core::array::from_fn(|a| {
            let g = inp.raw_gyro[a];
            let g = step_rpm_notch_bw(&mut self.rpm_notches[a], g, inp.rpm, hz, bw);
            let g = self.dyn_notches[a].step(g, hz, inp.imu_fresh);
            self.gyro_lpf[a] += alpha * (g - self.gyro_lpf[a]);
            if !self.gyro_lpf[a].is_finite() {
                self.gyro_lpf[a] = 0.0;
            }
            if a < 2 {
                self.gyro_lpf[a] - inp.bias[a]
            } else {
                self.gyro_lpf[a]
            }
        });
        part(inp.filt_gyro, own, self.now.own_filter)
    }
}

fn part<const N: usize>(a: [f32; N], b: [f32; N], share: f32) -> [f32; N] {
    if share == 1.0 {
        return b;
    }
    core::array::from_fn(|i| a[i] + share * (b[i] - a[i]))
}

impl ControlLaw for LabLaw {
    fn reset(&mut self) {
        *self = Self::new(self.flight, self.staged);
    }

    fn notch_width(&self, _hz: f32) -> (f32, f32) {
        self.bw.unwrap_or(LatticeNotch::DEFAULT_BW)
    }

    fn stage(
        &mut self,
        confirmed: bool,
        pilot: bool,
        angles: [f32; 3],
        gyro: [f32; 3],
        throttle: f32,
        dt_us: u32,
    ) {
        if !self.staged {
            return;
        }
        let calm = self.stage.step(confirmed, angles, gyro, throttle, dt_us);
        let end = if calm && pilot { BLEND } else { 0 };
        if self.blend == end {
            return;
        }
        self.blend = if end > 0 {
            self.blend + 1
        } else {
            self.blend - 1
        };
        let old = self.now;
        self.now = match self.blend {
            0 => TODAY,
            BLEND => self.flight,
            b => LabParams::mix(TODAY, self.flight, f32::from(b) / f32::from(BLEND)),
        };
        let new = self.now;
        for (i, (old, new)) in self.integral.iter_mut().zip([
            (old.ki, new.ki),
            (old.ki, new.ki),
            (old.yaw_ki, new.yaw_ki),
        ]) {
            if new > 0.0 {
                *i = (*i * (old / new)).clamp(-I_CLAMP, I_CLAMP);
            }
        }
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        let ok = |v: &[f32]| v.iter().all(|x| x.is_finite());
        if !ok(&inp.raw_gyro) || !ok(&inp.angles) || !ok(&inp.target) || !ok(&inp.bias) {
            return None;
        }
        if self.flight.even > 0.0 && self.bw.is_none() {
            let bw = even_bw(inp.hz);
            self.bw = Some(bw);
            self.dyn_notches.iter_mut().for_each(|n| n.bw = bw);
        }
        let g = self.now;
        let (dt, hz) = (inp.dt, inp.hz);
        let low = inp.throttle < LOW_THROTTLE;
        let gyro = self.gyro(inp, dt, hz);
        let model = self.step_model(inp);
        let alpha_sp = pt1_alpha(dt, 40.0);
        let alpha_d = pt1_alpha(dt, self.flight.d_lpf_hz);
        let stick = self.step_stick(inp, alpha_sp);
        let mut sp_filt = self.sp_filt;
        let mut next_i = [0.0; 3];
        let mut effort = [0.0; 3];
        for a in 0..3 {
            let rate = if a == 2 {
                inp.target[2]
            } else {
                (g.angle_kp * (inp.target[a] - inp.angles[a])).clamp(-4.0, 4.0)
            };
            sp_filt[a] = self.sp_filt[a] + alpha_sp * (rate - self.sp_filt[a]);
            let d_sp = self.prev_sp_filt.map_or(0.0, |prev| {
                ((sp_filt[a] - prev[a]) * hz).clamp(-250.0, 250.0)
            });
            let error = rate - gyro[a];
            let slow = if a < 2 && g.relax > 0.0 {
                let r = 1.0 / (1.0 + d_sp.abs() * (1.0 / 15.0));
                part([1.0], [r], g.relax)[0]
            } else {
                1.0
            };
            let (gap, turn) = if a < 2 { model[a] } else { (0.0, 0.0) };
            let summed = error + g.model_i * (g.angle_kp * gap + turn);
            next_i[a] = if low {
                0.0
            } else {
                (self.integral[a] + summed * dt * slow).clamp(-I_CLAMP, I_CLAMP)
            };
            effort[a] = if a == 2 {
                g.yaw_kp * error + g.yaw_ki * next_i[2]
            } else {
                let raw = self.prev_gyro.map_or(0.0, |prev| -(gyro[a] - prev[a]) * hz);
                self.d_filt[a] += alpha_d * (raw - self.d_filt[a]);
                let [d] = part([raw], [self.d_filt[a]], g.d_soft);
                let ff = (g.k_ff * d_sp + g.stick_ff * stick[a]).clamp(-0.25, 0.25);
                g.kp * error + g.ki * next_i[a] + (g.kd * d).clamp(-g.d_clamp, g.d_clamp) + ff
            };
        }
        let (result, saturated) = mix_limited(inp.throttle, effort)?;
        self.sp_filt = sp_filt;
        self.prev_gyro = Some(gyro);
        self.prev_sp_filt = Some(sp_filt);
        if low {
            self.integral = [0.0; 3];
            self.model = None;
            self.stick = None;
            if g.d_soft > 0.0 {
                self.prev_gyro = None;
                self.prev_sp_filt = None;
                self.d_filt = [0.0; 2];
                self.sp_filt = [0.0; 3];
            }
        } else if !saturated {
            self.integral = next_i;
        } else {
            for (kept, next) in self.integral.iter_mut().zip(next_i) {
                if next.abs() < kept.abs() {
                    *kept = next;
                } else if *kept * next < 0.0 {
                    *kept = 0.0;
                }
            }
        }
        Some(result)
    }
}
