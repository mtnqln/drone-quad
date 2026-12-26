//! Exceptions of the core, on tiny programs written in machine code.
use m3::{
    cpu::{Cpu, NoBus},
    elf::Segment,
    system::{System, HARD_FAULT, IRQ, NMI},
};

const FLASH: u32 = 0x0800_0000;
const MAIN: u32 = FLASH + 0x200;
/// Handler of exception n: `bx lr`, at `FLASH + 0x100 + 4 * n`.
fn handler(n: u32) -> u32 {
    FLASH + 0x100 + 4 * n
}

fn cpu(main: &[u16]) -> Cpu<NoBus> {
    let mut data = vec![0; 0x300];
    let mut put = |at: u32, x: &[u8]| data[(at - FLASH) as usize..][..x.len()].copy_from_slice(x);
    for n in 1..48 {
        put(FLASH + 4 * n, &(handler(n) | 1).to_le_bytes());
        put(handler(n), &0x4770u16.to_le_bytes());
    }
    for (i, x) in (0..).zip(main) {
        put(MAIN + 2 * i, &x.to_le_bytes());
    }
    let flash = Segment {
        base: FLASH,
        data,
        writable: false,
    };
    let ram = Segment {
        base: 0x2000_0000,
        data: vec![0; 256],
        writable: true,
    };
    let mut system = System::new(32, 0xf0);
    system.vtor = FLASH;
    let mut cpu = Cpu::with(vec![flash, ram], NoBus, Some(system));
    (cpu.r[13], cpu.r[15]) = (0x2000_0100, MAIN);
    cpu
}
fn system(cpu: &mut Cpu<NoBus>) -> &mut System {
    cpu.system.as_mut().unwrap()
}
fn set(cpu: &mut Cpu<NoBus>, at: u32, x: u32) {
    system(cpu).write(at, 4, x).unwrap();
}
/// Enables interrupts 0 to 31, with a priority for the first four.
fn enable(cpu: &mut Cpu<NoBus>, priorities: [u8; 4]) {
    set(cpu, 0xe000_e100, !0);
    set(cpu, 0xe000_e400, u32::from_le_bytes(priorities));
}
fn irq(cpu: &mut Cpu<NoBus>, n: u32) {
    system(cpu).pend(IRQ + n);
}

#[test]
fn entry_saves_and_return_restores() {
    // adds r0, #1 twice, the second under an IT block that an exception cuts.
    let mut c = cpu(&[0x2801, 0xbf08, 0x3001, 0x3001]);
    enable(&mut c, [0; 4]);
    c.r[0] = 1;
    c.step().unwrap();
    c.step().unwrap();
    let before = c.r;
    irq(&mut c, 0);
    let (cost, to) = c.exceptions().unwrap().unwrap();
    assert_eq!((cost.low, to, c.r[15]), (12, handler(16), handler(16)));
    assert_eq!((c.r[13], c.r[14]), (before[13] - 32, 0xffff_fff9));
    assert_eq!(system(&mut c).ipsr, 16);
    c.r[0] = 77;
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!(c.r, before);
    c.step().unwrap();
    assert_eq!(c.r[0], 2, "the condition of the block survived");
}

#[test]
fn urgency_nesting_and_chaining() {
    let mut c = cpu(&[0xbf00]);
    enable(&mut c, [0x20, 0x10, 0x20, 0x1f]);
    // PRIGROUP 3: four bits of priority, the low ones do not exist.
    set(&mut c, 0xe000_ed0c, 0x05fa_0300);
    assert_eq!(system(&mut c).read(0xe000_e400, 4), Ok(0x1020_1020));
    let running = |c: &mut Cpu<NoBus>| system(c).ipsr.saturating_sub(IRQ);
    irq(&mut c, 2);
    irq(&mut c, 0);
    c.exceptions().unwrap().unwrap();
    assert_eq!(running(&mut c), 0, "same priority: the lower number first");
    irq(&mut c, 3);
    c.exceptions().unwrap().unwrap();
    assert_eq!((running(&mut c), c.r[14]), (3, 0xffff_fff1));
    irq(&mut c, 1);
    assert_eq!(
        c.exceptions(),
        Ok(None),
        "the same priority does not interrupt"
    );
    c.step().unwrap();
    let (cost, _) = c.exceptions().unwrap().unwrap();
    assert_eq!((cost.low, running(&mut c)), (6, 1), "chained without a pop");
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!(running(&mut c), 0);
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!((running(&mut c), c.r[14]), (2, 0xffff_fff9));
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!((c.r[15], c.r[13]), (MAIN, 0x2000_0100));
}

#[test]
fn masks_and_sleep() {
    // cpsid i; wfi; cpsie i
    let mut c = cpu(&[0xb672, 0xbf30, 0xb662]);
    enable(&mut c, [0; 4]);
    c.step().unwrap();
    c.step().unwrap();
    assert!(system(&mut c).asleep && !system(&mut c).wakes());
    irq(&mut c, 0);
    assert!(system(&mut c).wakes(), "PRIMASK does not stop the wake-up");
    assert_eq!(c.exceptions(), Ok(None));
    system(&mut c).pend(HARD_FAULT);
    assert_eq!(system(&mut c).next(), Some(HARD_FAULT));
    system(&mut c).pend(NMI);
    assert_eq!(system(&mut c).next(), Some(NMI));
    let mut c = cpu(&[0xb672, 0xbf30, 0xb662]);
    enable(&mut c, [0; 4]);
    irq(&mut c, 0);
    system(&mut c).primask = true;
    c.r[15] += 4;
    c.step().unwrap();
    assert!(c.exceptions().unwrap().is_some());
}

#[test]
fn lines_and_pending_bits() {
    let mut c = cpu(&[0xbf00]);
    enable(&mut c, [0; 4]);
    system(&mut c).lines(1);
    // Still high: clearing the pending bit does nothing.
    set(&mut c, 0xe000_e280, 1);
    c.exceptions().unwrap().unwrap();
    assert!(!system(&mut c).is_pending(IRQ));
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!(
        system(&mut c).ipsr,
        IRQ,
        "the line is high at the return: again"
    );
    system(&mut c).lines(0);
    c.step().unwrap();
    c.exceptions().unwrap().unwrap();
    assert_eq!(c.r[15], MAIN);
    // A short pulse is kept, and can then be cleared.
    system(&mut c).lines(2);
    system(&mut c).lines(0);
    assert!(system(&mut c).is_pending(IRQ + 1));
    set(&mut c, 0xe000_e280, 2);
    assert_eq!(c.exceptions(), Ok(None));
}

#[test]
fn counters() {
    let mut c = cpu(&[]);
    let s = system(&mut c);
    // Without TRCENA the counter stays at 0.
    s.write(0xe000_1000, 4, 0x4000_0001).unwrap();
    s.now = 100;
    assert_eq!(s.read(0xe000_1004, 4), Ok(0));
    s.write(0xe000_edfc, 4, 1 << 24).unwrap();
    s.write(0xe000_1000, 4, 0x4000_0001).unwrap();
    s.now = 150;
    assert_eq!(s.read(0xe000_1004, 4), Ok(50));
    s.write(0xe000_e014, 4, 9).unwrap();
    s.write(0xe000_e018, 4, 5).unwrap();
    s.write(0xe000_e010, 4, 7).unwrap();
    let mut seen = vec![];
    for _ in 0..12 {
        s.now += 1;
        s.tick();
        seen.push(s.read(0xe000_e018, 4).unwrap());
    }
    assert_eq!(seen, [9, 8, 7, 6, 5, 4, 3, 2, 1, 0, 9, 8]);
    assert!(s.is_pending(15));
    // HCLK / 8.
    s.write(0xe000_e010, 4, 0).unwrap();
    s.write(0xe000_e018, 4, 0).unwrap();
    s.write(0xe000_e010, 4, 1).unwrap();
    s.now += 24;
    assert_eq!(s.read(0xe000_e018, 4), Ok(7));
    assert!(s.read(0xe000_ed88, 4).is_err() && s.write(0xe000_ed0c, 4, 4).is_err());
}

#[test]
fn refused_without_a_system() {
    let mut c = cpu(&[0xbf30]);
    c.system = None;
    assert!(c.step().is_err());
    assert_eq!(c.exceptions(), Ok(None));
}

/// REV, REV16 and REVSH in 32 bits (DDI 0403E, A7.7.113 to A7.7.115), and REVSH in 16 bits.
#[test]
fn byte_swaps() {
    for (x, swapped) in [
        (
            0x1234_80fe,
            [0xfe80_3412, 0x3412_fe80, 0xffff_fe80, 0xffff_fe80],
        ),
        (0xabcd_ff01, [0x01ff_cdab, 0xcdab_01ff, 0x01ff, 0x01ff]),
    ] {
        let mut c = cpu(&[0xfa9b, 0xf18b, 0xfa9b, 0xf29b, 0xfa9b, 0xf4bb, 0xbadd]);
        (c.r[11], c.r[3]) = (x, x);
        for _ in 0..4 {
            c.step().unwrap();
        }
        assert_eq!([c.r[1], c.r[2], c.r[4], c.r[5]], swapped);
    }
}
