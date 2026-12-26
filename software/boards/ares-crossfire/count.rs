//! Replay selected flight.rs traces on the linked motors ELF. See README for the
//! compiler-specific arguments, event schedule and limits of the model.
use m3::{
    clock::{between, exactly, Clock, Op},
    cpu::Cpu,
    elf::{parse, Segment},
    Bounds,
};
use std::{collections::BTreeMap, io::BufRead};

const TIM: u32 = 0x40000000;
const BUS: u32 = 0x40005800;
const DMA: u32 = 0x40020000;
const TX: u32 = 0x40013800;
const RX: u32 = 0x40004400;
const END: u32 = 0xfffffffe;

fn put(c: &mut Cpu, a: u32, x: u32) {
    c.bytes(a, 4, true)
        .unwrap()
        .copy_from_slice(&x.to_le_bytes());
}
fn get(c: &mut Cpu, a: u32) -> u32 {
    u32::from_le_bytes(c.bytes(a, 4, false).unwrap().try_into().unwrap())
}
fn hex(s: &str) -> u32 {
    u32::from_str_radix(s, 16).unwrap()
}

struct Replay {
    c: Cpu,
    sym: BTreeMap<String, u32>,
    motor: Vec<u16>,
    off: Bounds,
    delay: Bounds,
    blocked: bool,
    coalesce: bool,
    lines: u32,
    stack: u32,
    parts: Vec<Bounds>,
    index: Vec<usize>,
    tick: BTreeMap<&'static str, Bounds>,
    time: u32,
}
impl Replay {
    fn new(args: &[String]) -> Self {
        let elf = parse(&std::fs::read(&args[1]).unwrap()).unwrap();
        let mut c = Cpu::new(elf.segments);
        for (base, size) in [(0x20000800, 0x4800), (TIM, 0x21000), (0xe0000000, 65536)] {
            c.memory.push(Segment {
                base,
                data: vec![0; size],
                writable: true,
            });
        }
        let nm = std::process::Command::new("llvm-nm")
            .args(["-C", &args[1]])
            .output()
            .unwrap();
        let sym: BTreeMap<_, _> = String::from_utf8(nm.stdout)
            .unwrap()
            .lines()
            .map(|l| (l[11..].to_string(), hex(&l[..8])))
            .collect();
        c.bytes(sym["board_f103::hw::bus::STATE (.2)"], 1, true)
            .unwrap()[0] = 0;
        // Enter at BL Board::new, with the result slot also in the saved register.
        c.r[13] = 0x20005000 - hex(&args[3]);
        c.r[0] = c.r[13] + hex(&args[4]);
        c.r[args[5].parse::<usize>().unwrap()] = c.r[0];
        c.r[2] = 9500;
        c.r[7] = 0x20004ff8;
        c.r[5] = sym["board_f103::hw::serial::RX"];
        c.r[15] = hex(&args[2]);
        let mut index = vec![0; 65536];
        for (i, f) in elf.functions.iter().enumerate() {
            assert_eq!(f.start >> 16, 0x0800, "expected code in the first 64 KiB");
            let at = f.start as usize & 65535;
            index[at..at + f.size as usize].fill(i);
        }
        let mut r = Self {
            c,
            sym,
            blocked: false,
            coalesce: args.get(6).is_some_and(|s| s == "coalesce"),
            lines: 0,
            motor: vec![],
            off: Bounds::default(),
            delay: Bounds::default(),
            stack: 0,
            parts: vec![Bounds::default(); elf.functions.len()],
            index,
            tick: BTreeMap::new(),
            time: 9500,
        };
        r.run("init", None);
        // Line::next = 1 for the empty initial report. Both builds place it here.
        put(&mut r.c, 0x20004d40, 1);
        r.off = Bounds::default();
        r.parts.fill(Bounds::default());
        r.tick.clear();
        r
    }

    fn run(&mut self, label: &'static str, irq: Option<&str>) {
        if irq.is_none() && (self.blocked || (self.coalesce && label == "poll")) {
            return;
        }
        let c = &mut self.c;
        let saved = c.r;
        if let Some(name) = irq {
            c.r[15] = self.sym[name];
            c.r[14] = END | 1;
            c.r[13] -= 32;
        }
        let send = self.sym["board_f103::hw::motors::send"];
        let mut clock = Clock::new(m3::WAIT, c.r[15]);
        let mut mask = None;
        let mut sleep = false;
        let mut sent = false;
        while c.r[15] != END {
            let pc = c.r[15];
            let before = clock.now();
            assert!(before.high < 200000, "stalled {label} {pc:x}");
            if pc == send {
                assert!(self.motor.is_empty());
                self.motor = c
                    .bytes(c.r[0], 8, false)
                    .unwrap()
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .copied()
                    .map(u16::from_le_bytes)
                    .collect();
            }
            self.stack = self.stack.max(0x20005000 - c.r[13]);
            let mut restore = None;
            let regs = c.r;
            let (size, mut op) = match c.step() {
                Ok((size, _, op)) => (size, op),
                Err(e) => {
                    let i = get(c, pc);
                    let mut op = Op {
                        cost: between(1, 2),
                        ..Op::default()
                    };
                    match i & 65535 {
                        0xf3ef if i >> 16 & 0xf0ff == 0x8010 => {
                            c.r[(i >> 24 & 15) as usize] = mask.is_some() as u32
                        }
                        0xb672 => {
                            mask.get_or_insert(before);
                        }
                        0xf380..=0xf38f if i >> 16 == 0x8810 => {
                            if c.r[(i & 15) as usize] == 0 {
                                restore = mask.take();
                            }
                        }
                        0xf3bf if i >> 16 == 0x8f6f => {
                            op.cost = exactly(1);
                            op.jump = Some((pc + 4, 1));
                        }
                        0xbf30 => {
                            sleep = true;
                            op.cost = exactly(1);
                        }
                        _ => panic!("{label} {pc:x}: {e}"),
                    }
                    (c.r[15] - pc, op)
                }
            };
            // Stress the bridge on register accesses. See README for the assumptions.
            let mut mask_regs = op.overlaps.unwrap_or(0);
            while mask_regs != 0 {
                let base = regs[mask_regs.trailing_zeros() as usize];
                if (TIM..DMA).contains(&base) {
                    op.cost.high += if base < TIM + 0x10000 { 5 } else { 2 };
                    break;
                }
                mask_regs &= mask_regs - 1;
            }
            clock.step(pc, size, &op);
            if label == "gyro" && get(c, TIM + 0x800) & 1 != 0 && !sent {
                if clock.now().high > self.delay.high {
                    self.delay = clock.now();
                }
                sent = true;
            }
            if let Some(start) = restore {
                let span = clock.now() - start;
                if span.high > self.off.high {
                    self.off = span;
                }
            }
            self.parts[self.index[pc as usize & 65535]] += clock.now() - before;
            if sleep && mask.is_none() {
                break;
            }
            if get(c, BUS) & 512 != 0 {
                put(c, BUS, 0);
            }
            if get(c, TX + 4) != 0 {
                self.lines += u32::from(get(c, TX + 4) == 10);
                put(c, TX, 0);
                put(c, TX + 4, 0);
            }
        }
        let cost = self.tick.entry(label).or_default();
        *cost += clock.now();
        if irq.is_some() {
            c.r = saved;
            *self.tick.entry("exceptions").or_default() += between(24, 28);
        }
    }

    fn at(&mut self, t: u32) {
        put(&mut self.c, TIM + 0x24, t & 65535);
        if t >> 16 != self.time >> 16 {
            put(&mut self.c, TIM + 16, 1);
            self.run("wrap", Some("TIM2_IRQ"));
            put(&mut self.c, TIM + 16, 0);
        }
        self.time = t;
    }

    fn event(&mut self, kind: &str, a: &[u32]) {
        match kind {
            "timer" => {
                self.at(a[0]);
                self.run("timer", Some("TIM3_IRQ"));
                if get(&mut self.c, TIM + 0x800) & 1 == 0 {
                    self.run("poll", None);
                }
            }
            "rx" => {
                put(&mut self.c, RX, 32);
                put(&mut self.c, RX + 4, a[0]);
                self.run("rx", Some("USART2_IRQ"));
                self.run("poll", None);
            }
            "Accel" | "Gyro" => {
                let gyro = kind == "Gyro";
                *self.tick.entry("dma_stop").or_default() +=
                    between(0, 216 + if gyro { 6 * 7 } else { 7 * 7 + 720 });
                assert_eq!(get(&mut self.c, DMA + 0x5c), if gyro { 6 } else { 7 });
                for flag in [1, 2, 4, 1, 2] {
                    put(&mut self.c, BUS + 20, flag);
                    self.run("i2c", Some("I2C2_EV_IRQ"));
                    self.run("poll", None);
                }
                let addr = get(&mut self.c, DMA + 0x64);
                for (b, x) in self.c.bytes(addr, 7, true).unwrap().iter_mut().zip(&a[1..]) {
                    *b = *x as u8;
                }
                put(&mut self.c, DMA, 1 << 17);
                put(&mut self.c, TX, 128);
                self.at(a[0]);
                self.run(if gyro { "gyro" } else { "accel" }, Some("DMA1_CH5_IRQ"));
                if !gyro {
                    self.run("poll", None);
                }
            }
            "main" => self.run("work", None),
            "motor" => {
                assert_eq!(
                    self.motor,
                    a.iter().map(|x| *x as u16).collect::<Vec<_>>(),
                    "at {}",
                    self.time
                );
                self.motor.clear();
            }
            "tick" => {
                put(&mut self.c, TIM + 0x800, 0);
                put(&mut self.c, 0x40012c00, 0);
                self.at(a[0]);
                put(&mut self.c, TX, 128);
            }
            _ => panic!("{kind}"),
        }
    }
}

fn main() {
    let args: Vec<_> = std::env::args().collect();
    if !(args.len() == 6 || (args.len() == 7 && matches!(args[6].as_str(), "coalesce" | "drain"))) {
        eprintln!("Usage: count ELF BL FRAME OFFSET REGISTER [coalesce|drain] < flight");
        std::process::exit(2);
    }
    let elf = parse(&std::fs::read(&args[1]).unwrap()).unwrap();
    let mut r = Replay::new(&args);
    let mut case = String::new();
    let mut tick = 0;
    let mut count = 0;
    // Resume the dead main thread once, after 2 ms, and end there.
    let drain = args.get(6).is_some_and(|s| s == "drain");
    for line in std::io::stdin()
        .lock()
        .lines()
        .map(Result::unwrap)
        .chain(["@case end".into()])
    {
        let Some((_, s)) = line.split_once('@') else {
            continue;
        };
        let (kind, data) = s.split_once(' ').unwrap_or((s, ""));
        if matches!(kind, "case" | "tick") && tick != 0 {
            count += 1;
            assert!(r.motor.is_empty());
            let mut total = Bounds::default();
            for v in r.tick.values() {
                total += *v;
            }
            print!("{case} {tick} {} {}", total.low, total.high);
            for (name, v) in &r.tick {
                print!(" {name}={}:{}", v.low, v.high);
            }
            for (f, v) in elf.functions.iter().zip(&r.parts) {
                if v.high > 0 {
                    print!(" {:x}={}:{}", f.start, v.low, v.high);
                }
            }
            println!();
            r.parts.fill(Bounds::default());
            r.tick.clear();
            if drain && tick == 4012000 {
                break;
            }
            tick = 0;
        }
        if kind == "case" {
            if !case.is_empty() {
                eprintln!(
                    "{case} off {:?} to TIM4 {:?} stack {} lines {}",
                    r.off, r.delay, r.stack, r.lines
                );
            }
            case.clear();
            let selected = if drain {
                data == "SlowDead"
            } else {
                matches!(
                    data,
                    "Calm" | "Gust" | "Silence" | "LateTicks(1)" | "LateTicks(3)" | "Delayed"
                )
            };
            if selected {
                case = data.into();
                r = Replay::new(&args);
            }
        } else if !case.is_empty() {
            let a: Vec<_> = data
                .split(|c: char| !c.is_ascii_digit())
                .filter(|s| !s.is_empty())
                .map(|s| s.parse().unwrap())
                .collect();
            if kind == "tick" {
                tick = a[0];
                r.blocked = case == "Delayed"
                    && [4010000, 4110000, 4210000]
                        .iter()
                        .any(|&t| (t..t + 1500).contains(&tick));
            }
            if kind == "main" && tick % 100000 == 11000 {
                r.blocked = false;
            }
            if drain {
                r.blocked = tick >= 4010000 && !(tick == 4012000 && kind == "main");
            }
            r.event(kind, &a);
        }
    }
    assert_eq!(count, if drain { 8005 } else { 89996 }, "incomplete trace");
}
