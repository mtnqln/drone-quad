//! Simulated petit-drone. Only the clock, serial wire, MPU registers and motor pads are fake.
mod common;
use board_f103::{Board, Io, Read, LOOP_HZ, PERIOD_US};
use fixed::{Mode, Slow};
use simu::{
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode as State, Sortie},
    effects::Gusts,
    modele::Etat,
    params_generes::PETIT_DRONE,
    pilote::Pilote,
};

const FAULT: u64 = 3_000_000;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Case {
    Calm,
    Gust,
    Silence,
    Drop(Read),
    Delayed,
    Stuck,
}

#[derive(Default)]
struct Bus {
    now: u64,
    pending: Option<Read>,
    motors: [u16; 4],
    fed: u64,
}

impl Io for Bus {
    fn start(&mut self, read: Read) {
        assert_eq!(self.pending.replace(read), None, "bus collision");
    }
    fn motors(&mut self, values: [u16; 4]) {
        assert!(values.iter().all(|&x| x <= 2000));
        self.motors = values;
    }
    fn feed(&mut self) {
        self.fed = self.now;
    }
    fn now(&self) -> u64 {
        self.now
    }
}

struct Flight {
    board: Board,
    slow: Slow,
    bus: Bus,
    mode: Mode,
    job: Option<fixed::Job>,
    decision: Option<fixed::Decision>,
    wire: Option<([u8; 25], usize, u64)>,
    case: Case,
    dropped: usize,
}

impl Controleur for Flight {
    fn pas(&mut self, m: &Mesures, pilot: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let t = m.temps_us;
        let now = t + 10_000;
        if let Some(p) = pilot.filter(|p| p.age_us == 0) {
            assert_eq!(p.axes, [0.; 3]);
            let mut channels = [1500; 6];
            channels[2] = 1000 + (1000. * p.gaz).round() as u16;
            channels[4] = if t < 200_000 { 1000 } else { 2000 };
            self.wire = Some((common::frame(channels, 0), 0, now));
        }
        if let Some((bytes, i, start)) = &mut self.wire {
            while *i < bytes.len() && *start + *i as u64 * 120 <= now {
                self.board
                    .radio
                    .push(bytes[*i], false, *start + *i as u64 * 120);
                *i += 1;
            }
        }

        let io = &mut self.bus;
        io.now = now;
        self.board.timer(now, io);
        let stuck = self.case == Case::Stuck && t >= FAULT;
        if !stuck {
            assert_eq!(io.pending, Some(Read::Gyro));
            while let Some(read) = io.pending.take() {
                let mut bytes = [1; 7];
                let (at, raw) = match read {
                    Read::Gyro => {
                        io.now += 213;
                        (0, m.gyro.map(|x| (x * 939.7).round() as i16))
                    }
                    Read::Accel => {
                        // Allow 40 us for fast work in this simulated slot.
                        io.now += 40 + 235;
                        (1, m.accel.map(|x| (x * 208.8).round() as i16))
                    }
                };
                assert!(io.now < now + PERIOD_US);
                for (axis, value) in raw.into_iter().enumerate() {
                    let i = at + 2 * axis;
                    bytes[i..i + 2].copy_from_slice(&value.to_be_bytes());
                }
                let lost = t >= FAULT && self.case == Case::Drop(read) && self.dropped < 2;
                self.dropped += usize::from(lost);
                self.board.complete((!lost).then_some(bytes), io);
            }
        }
        let mut angles = [0.; 3];
        // Interrupt for two ticks at each handoff, before, during and after slow work.
        let delay = |at| self.case == Case::Delayed && (at..at + 2 * PERIOD_US).contains(&t);
        while !delay(FAULT) {
            let d = if let Some(d) = self.decision.take() {
                d
            } else {
                let Some(job) = self.job.take().or_else(|| self.board.pop()) else {
                    break;
                };
                if delay(FAULT + 100_000) {
                    self.job = Some(job);
                    break;
                }
                let d = self.slow.slow(job).unwrap();
                if delay(FAULT + 200_000) {
                    self.decision = Some(d);
                    break;
                }
                d
            };
            self.mode = d.output().mode;
            angles = d.output().angles_urad.unwrap().map(|x| f64::from(x) * 1e-6);
            self.board.publish(d, io);
        }
        if stuck {
            assert!(io.fed < FAULT + 10_000);
            if t >= FAULT + 3000 {
                assert_eq!(io.motors, [0; 4]);
            }
        } else {
            assert!(io.now - io.fed < 5000 || t < 5000);
        }
        Sortie {
            moteurs: io.motors.map(|x| f64::from(x) / 2000.),
            angles,
            mode: match self.mode {
                Mode::Idle => State::Repos,
                Mode::Pilot => State::Pilote,
                Mode::Descent => State::Descente,
                Mode::Cut => State::Coupure,
                Mode::Stop => State::Arret,
            },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

#[test]
fn flight_through_registers_radio_and_interrupts() {
    assert_eq!(LOOP_HZ, 2000);
    for case in [
        Case::Calm,
        Case::Gust,
        Case::Silence,
        Case::Drop(Read::Accel),
        Case::Drop(Read::Gyro),
        Case::Delayed,
        Case::Stuck,
    ] {
        let (board, slow) = Board::new();
        let mut flight = Flight {
            board,
            slow,
            bus: Bus::default(),
            mode: Mode::Idle,
            wire: None,
            job: None,
            decision: None,
            case,
            dropped: 0,
        };
        let mut run = Essai::new(&PETIT_DRONE, Etat::default(), 14_000_000, 218);
        run.imu_hz = LOOP_HZ;
        run.retard = 1;
        run.regime_perdu = Some((0, u64::MAX));
        run.gusts = (case == Case::Gust).then_some(Gusts::STRONG);
        run.radio_muette = (case == Case::Silence).then_some((FAULT, u64::MAX));
        let mut pilot = Pilote::new(run.drone, Some(2.));
        pilot.gaz_bas_us = 300_000;
        let mut peak = 0_f64;
        let mut impact = 0_f64;
        let mut cut = None;
        let end = simuler(&run, LOOP_HZ, &mut flight, &pilot, None, |tick| {
            let t = tick.t_us;
            let out = tick.sortie;
            if t < 200_000 {
                assert_eq!(out.moteurs, [0.; 4]);
            } else if t >= 1_000_000 {
                if case == Case::Stuck && t >= FAULT {
                    return;
                }
                // Last frame ends at FAULT - 20_000 + 24 * 120 us.
                if case == Case::Silence && t >= FAULT + 483_000 {
                    if !tick.avant.au_sol && tick.apres.au_sol {
                        impact = -tick.avant.vitesse[2];
                    }
                    if out.mode == State::Coupure || cut.is_some() {
                        assert_eq!(out.mode, State::Coupure);
                        assert_eq!(out.moteurs, [0.; 4]);
                        assert!(tick.avant.au_sol);
                        cut.get_or_insert(t - FAULT);
                    } else {
                        assert_eq!(out.mode, State::Descente);
                    }
                } else {
                    assert_eq!(out.mode, State::Pilote, "{case:?} at {t} us");
                    assert_ne!(out.moteurs, [0.; 4]);
                    assert!(!tick.apres.au_sol);
                    peak = peak.max(tick.apres.cos_inclinaison().acos().to_degrees());
                }
            }
        })
        .unwrap();
        println!("{case:?}, peak {peak:.2} deg, impact {impact:.2} m/s, cut {cut:?} us");
        assert!(peak < 9.);
        if let Case::Drop(_) = case {
            assert_eq!(flight.dropped, 2);
        }
        match case {
            Case::Silence => {
                assert!(end.au_sol && impact > 0. && impact < 4.);
                assert!((3_000_000..=10_500_000).contains(&cut.unwrap()));
            }
            Case::Stuck => assert!(end.au_sol),
            _ => assert!((end.position[2] - 2.).abs() < 0.15),
        }
    }
}
