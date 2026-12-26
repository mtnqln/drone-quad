//! Hard flights of a drone without a fault: the watch must stay silent.
use super::{
    board::WatchSet,
    flight::{Board, Luck, Policy, Reading, World},
    plant::{Body, V3, V4},
};
use controle::safety::CutReason;
use simu::{alea::Alea, params::ParamsDrone};

#[derive(Clone, Copy, Debug, Default)]
pub struct Healthy {
    /// Time of the false alarm, s, motor, what the drone was doing, and if the speed check gave it.
    pub alarm: Option<(f64, usize, &'static str, bool)>,
    pub seconds: f64,
    /// The present kernel stopped the motors by itself: when, and why.
    pub kernel_stop: Option<(&'static str, Option<CutReason>)>,
    /// Lowest thrust learned for a motor.
    pub lowest: f64,
    /// Longest time that a loss explained the flight, s.
    pub longest: f64,
}

/// One loop of a hard flight, before the motors get their orders.
pub struct Tick<'a> {
    pub k: u64,
    pub t: f64,
    pub doing: &'static str,
    pub reading: &'a Reading,
    pub axes: V3,
    pub throttle: f64,
    pub body: &'a Body,
    /// Start of the last knock, s.
    pub knock: f64,
}

/// Size of the sticks and of the knocks, 1 in the campaign.
#[derive(Clone, Copy, Debug)]
pub struct Load {
    pub sticks: f64,
    /// Speed change and spin change of a knock.
    pub push: f64,
    pub turn: f64,
    /// Climb rate. Under 1 there is no punch.
    pub climb: f64,
}

/// What is drawn for one hard flight, and the random numbers of its pilot.
pub fn hard_luck(drone: &ParamsDrone, seed: u64) -> (Luck, Alea) {
    let mut luck = Luck::draw(drone, seed);
    let mut a = Alea::new(seed ^ 0x6865_616c);
    luck.gusts = a.entre(0., 1.3);
    luck.charge = a.entre(0.02, 0.9);
    luck.factors[a.parmi(4)] = a.entre(0.65, 1.);
    (luck, a)
}

pub fn healthy<const F: u32>(
    drone: &'static ParamsDrone,
    seed: u64,
    set: WatchSet,
    speeds: bool,
    detector: Policy,
) -> Healthy {
    let (luck, a) = hard_luck(drone, seed);
    let mut board = Board::<F>::new(drone, &luck, detector, set);
    board.use_speeds(speeds);
    let mut out = Healthy {
        lowest: 1.,
        ..Healthy::default()
    };
    let load = Load {
        sticks: 1.,
        push: 1.,
        turn: 1.,
        climb: 1.,
    };
    hard_flight::<F>(drone, luck, a, load, |s| {
        let motors = board.step(s.k, s.reading, s.axes, s.throttle, true);
        if board.watch.settled() {
            for e in board.watch.effectiveness() {
                out.lowest = out.lowest.min(e.into());
            }
            out.longest = out.longest.max(board.watch.longest().into());
        }
        out.seconds = s.t;
        if let Some(i) = board.found() {
            out.alarm = Some((s.t, i, s.doing, board.watch.by_speed));
            return None;
        }
        if board.kernel_stop {
            out.kernel_stop = Some((s.doing, board.cut_reason()));
            return None;
        }
        Some(motors)
    });
    out
}

/// 16 s: takeoff, hard sticks, knocks, fast fall in the own wake, hard landing, second takeoff.
/// `board` gives the motor orders, or `None` to end the flight.
pub fn hard_flight<const F: u32>(
    drone: &'static ParamsDrone,
    luck: Luck,
    a: Alea,
    load: Load,
    board: impl FnMut(Tick) -> Option<V4>,
) {
    observe::<F>(drone, luck, a, load, 0, board)
}

/// Extra seconds keep the pilot but add no further knocks after the trial.
pub fn observe<const F: u32>(
    drone: &'static ParamsDrone,
    luck: Luck,
    mut a: Alea,
    load: Load,
    extra: u64,
    mut board: impl FnMut(Tick) -> Option<V4>,
) {
    let dt = 1. / f64::from(F);
    let mut world = World::new(drone, luck, 0.03, dt);
    let high = a.entre(2., 6.);
    let (mut axes, mut throttle, mut aim) = ([0.; 3], 0.02, 0.);
    let (mut slot, mut climb) = (0., 0.);
    let mut stick: V3 = [0.; 3];
    let mut next_knock = a.entre(3., 6.);
    let (mut knock, mut knock_end) = (-9., 0.);
    for k in 0..(16 + extra) * u64::from(F) {
        let t = k as f64 * dt;
        let t_us = k * 1_000_000 / u64::from(F);
        let doing = match t {
            t if t < 3. => "takeoff",
            t if t < 8.5 => "sticks",
            t if t < 10.5 => "wake",
            t if t < 12. => "landing",
            _ => "again",
        };
        if k.is_multiple_of(u64::from(F / 50)) {
            if t >= slot {
                slot = t + a.entre(0.15, 0.7);
                let sign = if a.unite() < 0.5 { 1. } else { -1. };
                stick = [
                    sign * a.entre(0.1, 0.65),
                    a.entre(-0.65, 0.65),
                    a.entre(-4.5, 4.5),
                ]
                .map(|v| v * load.sticks);
                climb = load.climb * a.entre(-3., 4.);
            }
            let (wanted, up) = match doing {
                "takeoff" => ([0.; 3], load.climb * (high / 2.).min(2.5)),
                "sticks" if world.body.position[2] < 1.5 => ([0.; 3], 3.),
                "sticks" if world.body.position[2] > 12. => (stick, -2.),
                "sticks" => (stick, climb),
                "wake" => ([0.2 * stick[0], 0.2 * stick[1], 0.], load.climb * -5.),
                "landing" => ([0.; 3], -1.5 - 0.3 * climb.abs()),
                _ => ([0.3 * stick[0], 0.3 * stick[1], stick[2]], 1.5),
            };
            axes = wanted;
            aim = if doing == "takeoff" {
                (aim + up * 0.02).min(high)
            } else {
                world.body.position[2]
            };
            throttle = if t < 0.3 {
                0.02
            } else if doing == "landing" && world.body.touching {
                0.1
            } else {
                world.throttle(aim, up)
            };
            // Punches to full throttle and to nothing.
            if doing == "sticks" && climb > 3. && world.body.position[2] < 8. {
                throttle = 1.;
            } else if doing == "sticks" && climb < -2.5 && world.body.position[2] > 4. {
                throttle = 0.08;
            }
        }
        if t < 16. && t >= next_knock {
            next_knock = t + a.entre(1.5, 5.);
            let long = a.entre(0.004, 0.06);
            (knock, knock_end) = (t, t + long);
            let mut three = |k: f64| -> V3 { [(); 3].map(|_| a.entre(-k, k)) };
            let (push, turn) = (three(3.), three(14.));
            let b = &world.body;
            world.knock = (
                push.map(|v| load.push * v * b.mass / long),
                std::array::from_fn(|i| load.turn * turn[i] * b.inertia[i] / long),
            );
        } else if t >= knock_end {
            world.knock = ([0.; 3], [0.; 3]);
        }
        let reading = world.sense(t_us);
        let motors = board(Tick {
            k,
            t,
            doing,
            reading: &reading,
            axes,
            throttle,
            body: &world.body,
            knock,
        });
        let Some(motors) = motors else { break };
        world.step(motors, t_us);
    }
}
