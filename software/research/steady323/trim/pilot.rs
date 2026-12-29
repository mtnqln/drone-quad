use drivers::radio::Mapping;
use simu::controleur::Consigne;
use std::collections::VecDeque;

const TRAVEL_US: i16 = 60;
const HALF_DEADBAND_M: f64 = 0.02;
const STALE_US: i64 = 40_000;

#[derive(Clone, Copy)]
pub struct Model {
    window_us: u64,
    delay_us: u64,
    cadence_us: u64,
    click_us: i16,
}

pub const SLOW: Model = Model {
    window_us: 700_000,
    delay_us: 350_000,
    cadence_us: 750_000,
    click_us: 3,
};
pub const NOMINAL: Model = Model {
    window_us: 500_000,
    delay_us: 250_000,
    cadence_us: 500_000,
    click_us: 6,
};
pub const FAST: Model = Model {
    window_us: 400_000,
    delay_us: 200_000,
    cadence_us: 350_000,
    click_us: 12,
};

#[derive(Clone, Copy)]
pub struct Sight {
    pub position: [f64; 2],
    pub heading: f64,
}

struct Frame {
    stamp: u64,
    original: [f64; 3],
    corrected: [f64; 3],
}

pub struct Pilot {
    model: Option<Model>,
    history: VecDeque<(u64, Sight)>,
    next_click: u64,
    frame: Option<Frame>,
    pub trim: [i16; 2],
    pub clicks: u64,
    pub blocked: u64,
    pub saturated: bool,
    pub changed_frames: u64,
}

impl Pilot {
    pub fn new(model: Option<Model>, trim: [i16; 2]) -> Self {
        Self {
            model,
            history: VecDeque::new(),
            next_click: 0,
            frame: None,
            trim,
            clicks: 0,
            blocked: 0,
            saturated: trim.iter().any(|x| x.abs() == TRAVEL_US),
            changed_frames: 0,
        }
    }

    pub fn radio(
        &mut self,
        time: u64,
        radio: Option<Consigne>,
        sight: Option<Sight>,
        eligible: bool,
    ) -> Option<Consigne> {
        let Some(mut cmd) = radio else {
            self.history.clear();
            return None;
        };
        let Some(stamp) = u64::try_from(cmd.age_us)
            .ok()
            .and_then(|age| time.checked_sub(age))
            .filter(|_| cmd.active)
        else {
            self.history.clear();
            return Some(cmd);
        };

        // Preserve the command throughout a frame, including on landing or during a quiet link.
        // Leave an altered payload to the kernel's existing same-stamp check.
        let observation =
            sight.filter(|_| eligible && cmd.axes == [0.0; 3] && cmd.age_us < STALE_US);
        if observation.is_none() {
            self.history.clear();
        }
        if let Some(frame) = &self.frame {
            if stamp == frame.stamp && cmd.axes == frame.original {
                cmd.axes = frame.corrected;
            }
        }
        if cmd.age_us != 0 || self.frame.as_ref().is_some_and(|f| f.stamp == stamp) {
            return Some(cmd);
        }

        if let (Some(model), Some(visible)) = (self.model, observation) {
            self.observe(time, visible, model);
        }
        let original = cmd.axes;
        for (axis, trim) in cmd.axes[..2].iter_mut().zip(self.trim) {
            *axis = adjust(*axis, trim);
        }
        self.changed_frames += u64::from(cmd.axes != original);
        self.frame = Some(Frame {
            stamp,
            original,
            corrected: cmd.axes,
        });
        Some(cmd)
    }

    fn observe(&mut self, time: u64, sight: Sight, model: Model) {
        self.history.push_back((time, sight));
        let Some(start) = time.checked_sub(model.delay_us + model.window_us) else {
            return;
        };
        while self
            .history
            .get(1)
            .is_some_and(|(stamp, _)| *stamp <= start)
        {
            self.history.pop_front();
        }
        if time < self.next_click {
            return;
        }
        let Some((stamp, first)) = self.history.front().copied() else {
            return;
        };
        if stamp > start {
            return;
        }
        let at = |target| {
            self.history
                .iter()
                .rev()
                .find(|(t, _)| *t <= target)
                .unwrap()
                .1
        };
        let mid = at(start + model.window_us / 2);
        let last = at(time - model.delay_us);
        let a = correction_direction(first, mid, last.heading);
        let b = correction_direction(mid, last, last.heading);
        let dominant = (0..2)
            .filter(|&i| {
                a[i].abs().min(b[i].abs()) > HALF_DEADBAND_M && a[i].signum() == b[i].signum()
            })
            .max_by(|&i, &j| {
                (a[i] + b[i])
                    .abs()
                    .total_cmp(&(a[j] + b[j]).abs())
                    .then_with(|| j.cmp(&i))
            });
        if let Some(axis) = dominant {
            let trim = &mut self.trim[axis];
            let next =
                (*trim + a[axis].signum() as i16 * model.click_us).clamp(-TRAVEL_US, TRAVEL_US);
            self.clicks += u64::from(next != *trim);
            self.blocked += u64::from(next == *trim);
            self.saturated |= next.abs() == TRAVEL_US;
            *trim = next;
            self.next_click = time + model.cadence_us;
        }
    }
}

fn correction_direction(from: Sight, to: Sight, heading: f64) -> [f64; 2] {
    let [x, y] = std::array::from_fn(|i| to.position[i] - from.position[i]);
    let (sin, cos) = heading.sin_cos();
    // Positive roll tilts the thrust toward body right; positive pitch tilts it forward.
    [y * cos - x * sin, -(x * cos + y * sin)]
}

fn adjust(demand: f64, trim_us: i16) -> f64 {
    if trim_us == 0 || !demand.is_finite() {
        return demand;
    }
    const MAP: Mapping = Mapping::ASSUMED;
    let limit = f64::from(MAP.max_tilt);
    let span = f64::from(MAP.span());
    let deadband = MAP.deadband as i16;
    // Invert the Calm curve analytically and round to the nearest transmitter pulse.
    let x = demand.abs() / limit;
    let travel = ((0.16 + 2.4 * x).sqrt() - 0.4) / 1.2;
    let pulse = if demand == 0.0 {
        0
    } else {
        demand.signum() as i16 * (deadband + (travel * span).round() as i16)
    };
    let decode = |offset: i16| {
        let extent = (offset.abs() - deadband).clamp(0, MAP.span() as i16);
        let shape = MAP.feel.shape(extent as f32 / f32::from(MAP.span()));
        f64::from(shape * MAP.max_tilt) * f64::from(offset.signum())
    };
    (demand + decode(pulse + trim_us) - decode(pulse)).clamp(-limit, limit)
}

#[cfg(test)]
#[path = "pilot_tests.rs"]
mod tests;
