use crate::guard::HZ;
use core::f32::consts::TAU;
pub const DT: f32 = 1. / HZ as f32;

#[derive(Default, Clone, Copy)]
struct Axis {
    z1: f32,
    z2: f32,
    low: f32,
}

pub struct GyroFilter {
    axes: [Axis; 3],
    coeff: [f32; 3],
}

impl GyroFilter {
    pub(crate) fn snapshot(&self) -> Self {
        Self {
            axes: self.axes,
            coeff: self.coeff,
        }
    }
    // Même coupe-bande Q=2, PT1 à 90 Hz que vol/filtres.py.
    pub fn new(freq: f32) -> Option<Self> {
        Self::at::<HZ>(freq)
    }
    pub(crate) fn at<const F: u32>(freq: f32) -> Option<Self> {
        let dt = 1. / F as f32;
        if !(freq > 0. && freq < 0.5 / dt) {
            return None;
        }
        let angle = TAU * freq * dt;
        let (cos, sin) = crate::notch::cos_sin(angle);
        let a = sin / 4.;
        let coeff = [1. / (1. + a), -2. * cos / (1. + a), (1. - a) / (1. + a)];
        Some(Self {
            coeff,
            axes: [Axis::default(); 3],
        })
    }
    pub fn update(&mut self, gyro: [f32; 3]) -> Option<[f32; 3]> {
        self.filter::<HZ>(gyro)
    }
    // Two callers: without this the call costs 10 ns per tick at 8 kHz on the PC.
    #[inline(always)]
    pub(crate) fn filter<const F: u32>(&mut self, mut gyro: [f32; 3]) -> Option<[f32; 3]> {
        let dt = 1. / F as f32;
        let mut axes = self.axes;
        let [b, c, d] = self.coeff;
        let alpha = dt / (dt + 1. / (TAU * 90.));
        // Drop the sign. Infinity and every NaN sort above all finite magnitudes.
        let finite = |x: f32| (x.to_bits() << 1) < (f32::INFINITY.to_bits() << 1);
        let mut valid = true;
        for (sample, state) in gyro.iter_mut().zip(&mut axes) {
            let y = b * *sample + state.z1;
            state.z1 = c * *sample - c * y + state.z2;
            state.z2 = b * *sample - d * y;
            state.low += alpha * (y - state.low);
            *sample = state.low;
            valid &= finite(state.low) & finite(state.z1) & finite(state.z2);
        }
        if !valid {
            return None;
        }
        self.axes = axes;
        Some(gyro)
    }
}
