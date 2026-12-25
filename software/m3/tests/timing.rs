//! Cycle bounds against the documents, computed by hand, and errors.
//! T: Arm DDI 0337E table 18-1. S: its section 18.3. F: ST PM0075 sections 2.2 and 3.1.
use m3::{Machine, Run};

const FLASH: u32 = 0x0800_0000;
const BX_LR: u16 = 0x4770;

/// A smallest ELF: the code in flash, one function `f`.
fn program(code: &[u16]) -> Vec<u8> {
    let mut b = b"\x7fELF\x01\x01\x01".to_vec();
    b.resize(16, 0);
    let half = |b: &mut Vec<u8>, x: &[u16]| x.iter().for_each(|x| b.extend(x.to_le_bytes()));
    let word = |b: &mut Vec<u8>, x: &[u32]| x.iter().for_each(|x| b.extend(x.to_le_bytes()));
    let size = 2 * code.len() as u32;
    half(&mut b, &[2, 40]);
    word(&mut b, &[1, FLASH | 1, 52, 84, 0]);
    half(&mut b, &[52, 32, 1, 40, 3, 0]);
    // Program header at 52, section headers at 84, symbols at 204, names at 236, code at 240.
    word(&mut b, &[1, 240, FLASH, FLASH, size, size, 5, 8]);
    word(&mut b, &[0; 10]);
    word(&mut b, &[0, 2, 0, 0, 204, 32, 2, 0, 4, 16]);
    word(&mut b, &[0, 3, 0, 0, 236, 3, 0, 0, 1, 0]);
    word(&mut b, &[0, 0, 0, 0, 1, FLASH | 1, size]);
    b.extend([0x12, 0, 1, 0]);
    b.extend(b"\0f\0\0");
    assert_eq!(b.len(), 240);
    half(&mut b, code);
    b
}

fn run(wait: u64, code: &[u16], arguments: [u32; 4]) -> Result<Run, String> {
    let code = [code, &[BX_LR]].concat();
    let mut machine = Machine::load(&program(&code), 1024)?;
    machine.wait = wait;
    machine.limit = 10_000;
    // Data for the loads, at the start of the RAM.
    let at = machine.reserve(64)?;
    machine.write(at, &[at; 16])?;
    machine.call("f", &arguments)
}

/// Cycles without wait states, without the return.
fn cost(code: &[u16], arguments: [u32; 4]) -> (u64, u64) {
    let [all, empty] = [code, &[]].map(|c| run(0, c, arguments).unwrap().cycles);
    assert_eq!((empty.low, empty.high), (2, 4), "T: 1 + P, P from 1 to 3");
    (all.low - empty.low, all.high - empty.high)
}

const RAM: [u32; 4] = [0x2000_0000; 4];
fn with_zero(i: usize) -> [u32; 4] {
    let mut r = RAM;
    r[i] = 0;
    r
}

#[test]
fn loads_and_stores() {
    // S, "three cycles total": the low bound. T, two cycles each: the high bound.
    assert_eq!(
        cost(&[0x6808, 0x6811], RAM),
        (3, 4),
        "ldr r0,[r1]; ldr r1,[r2]"
    );
    assert_eq!(
        cost(&[0x5888, 0x6158], with_zero(2)),
        (3, 4),
        "ldr r0,[r1,r2]; str r0,[r3,#20]"
    );
    assert_eq!(
        cost(&[0x5888, 0x5099], with_zero(2)),
        (3, 4),
        "ldr r0,[r1,r2]; str r1,[r3,r2]"
    );
    assert_eq!(cost(&[0x6808, 0x6811, 0x685a], RAM), (4, 6), "three loads");
    assert_eq!(
        cost(&[0x6808, 0x6801], RAM),
        (4, 4),
        "the second address is the first result"
    );
    assert_eq!(cost(&[0x6158], RAM), (1, 2), "str r0,[r3,#20]");
    assert_eq!(cost(&[0x5099], with_zero(2)), (2, 2), "str r1,[r3,r2]");
    // T: 1 + N.
    assert_eq!(cost(&[0xe9c2, 0x0100], RAM), (3, 3), "strd");
    assert_eq!(cost(&[0xe9d2, 0x0100], RAM), (3, 3), "ldrd");
    assert_eq!(cost(&[0xc20b], RAM), (4, 4), "stm of three");
    assert_eq!(
        cost(&[0xca0b], RAM),
        (4, 5),
        "ldm of three, 5 in the example of S"
    );
    // S: one more for two halves, two more for byte, halfword, byte.
    assert_eq!(cost(&[0xf8d1, 0x0002], RAM), (3, 3), "ldr r0,[r1,#2]");
    assert_eq!(cost(&[0xf8d1, 0x0001], RAM), (4, 4), "ldr r0,[r1,#1]");
    // push {r4,r5,r6,lr}; pop {r4,r5,r6,pc}: 5 + 5 + P, high 5 + 6 + P.
    let both = run(0, &[0xb570, 0xbd70], RAM).unwrap();
    assert_eq!(
        (both.cycles.low, both.cycles.high, both.stack),
        (12, 14, 16)
    );
}

#[test]
fn values_change_divisions_and_multiplications() {
    let udiv = |a, b| cost(&[0xfbb0, 0xf0f1], [a, b, 0, 0]);
    assert_eq!(udiv(5, 6), (2, 2), "T note e: divisor larger than dividend");
    assert_eq!(udiv(5, 0), (2, 2), "T note e: divisor of zero");
    assert_eq!(udiv(u32::MAX, 1), (2, 12));
    let umull = |a, b| cost(&[0xfba0, 0x0101], [a, b, 0, 0]);
    assert_eq!(
        umull(0xffff, 0xffff),
        (3, 4),
        "T note c: under 64K ends early"
    );
    assert_eq!(umull(0x1_0000, 2), (3, 5));
    assert_eq!(cost(&[0xfbc2, 0x0103], [1; 4]), (4, 6), "smlal, small");
    assert_eq!(
        cost(&[0xfbc2, 0x0103], [1 << 20; 4]),
        (4, 7),
        "smlal, large"
    );
    assert_eq!(cost(&[0xfb01, 0x0302 | 3 << 12], [1; 4]), (2, 2), "mla");
    assert_eq!(cost(&[0x4348], [9; 4]), (1, 1), "muls");
}

#[test]
fn branches() {
    // b to the next instruction: 1 + P.
    assert_eq!(cost(&[0xe7ff], RAM), (2, 4));
    // cmp r0, #0; beq to the next: 1 + 1, plus P if taken.
    assert_eq!(cost(&[0x2800, 0xd0ff], [0; 4]), (3, 5));
    // Not taken: one fetch can be lost (1.6).
    assert_eq!(cost(&[0x2800, 0xd0ff], [1; 4]).0, 2);
    assert!(cost(&[0x2800, 0xd0ff], [1; 4]).1 <= 3);
    // it eq; moveq r0, r1: T note d.
    assert_eq!(cost(&[0xbf08, 0x4608], RAM), (1, 2));
}

#[test]
fn flash_wait_states() {
    let bounds = |code: &[u16]| {
        let c = run(2, code, RAM).unwrap().cycles;
        (c.low, c.high)
    };
    // F: two wait states for the first block. High: after the end of another read.
    assert_eq!(bounds(&[]), (2 + 2, 4 + 4));
    // 16-bit instructions: 8 bytes in 3 cycles of flash, 4 cycles of core. No other wait.
    let slow = bounds(&[0x4348; 64]);
    assert_eq!(slow.0, 2 + 64 + 2);
    assert!(slow.1 <= 4 + 64 + 4 + 1, "{slow:?}");
    // 32-bit instructions: 3 cycles of flash for 2 instructions. The flash is the limit.
    // The return is in block 32, ready 3 * 32 cycles after the first one.
    let fast = bounds(&[0xfb00, 0xf001].repeat(64));
    assert_eq!(fast, (2 + 3 * 32 + 2, 4 + 3 * 32 + 4));
    // ldr r0, [pc, #0]: two wait states more, or four after a fetch already started.
    let load = bounds(&[0x4800, 0x4348, 0x4348, 0x4348]);
    let same = bounds(&[0x4348; 4]);
    assert_eq!(load.0 - same.0, 1 + 2);
    assert!(load.1 - same.1 >= 1 + 4, "{load:?} {same:?}");
}

/// Data that the program can write is in RAM, wherever it is linked.
#[test]
fn only_read_only_data_waits() {
    let code = [0x4801, 0x4770, 0, 0, 0, 0];
    let mut file = program(&code);
    let mut cycles = |flags: u8| {
        file[52 + 24] = flags;
        let run = Machine::load(&file, 64).unwrap().call("f", &[]).unwrap();
        (run.cycles.low, run.cycles.high)
    };
    let (fixed, writable) = (cycles(5), cycles(7));
    assert_eq!(fixed, (writable.0 + 2, writable.1 + 4));
}

#[test]
fn errors_are_clear() {
    let error = |code: &[u16], r| run(2, code, r).err().unwrap();
    let place = "at 0x08000000 in f";
    assert_eq!(
        error(&[0xbe00], RAM),
        format!("unknown instruction be00, {place}")
    );
    assert_eq!(
        error(&[0xdf00], RAM),
        format!("unknown instruction df00, {place}")
    );
    // vadd.f32 s0, s0, s0: this processor has no float unit.
    assert_eq!(
        error(&[0xee30, 0x0a00], RAM),
        format!("unknown instruction ee30 0a00, {place}")
    );
    assert_eq!(
        error(&[0x6808], [0; 4]),
        format!("no memory at 0x00000000, {place}")
    );
    let flash = error(&[0x6158], [0, 0, 0, FLASH - 20]);
    assert_eq!(
        flash,
        format!("write to read-only memory at 0x08000000, {place}")
    );
    let list = error(&[0xca0b], [0, 0, RAM[0] + 2, 0]);
    assert_eq!(
        list,
        format!("unaligned multiple load at 0x20000002, {place}")
    );
    assert_eq!(
        error(&[0x4708], [0, FLASH, 0, 0]),
        format!("branch to Arm code at 0x08000000, {place}")
    );
    // sub sp, #508, three times, in 1024 bytes with 64 reserved.
    assert!(error(&[0xb0ff, 0xb0ff, 0xb0ff], RAM).starts_with("stack out of its memory"));
    assert_eq!(error(&[0xb082], RAM), "f does not restore the stack");
    assert!(error(&[0xe7fe], RAM).starts_with("no end"));
}

#[test]
fn damaged_files_are_refused() {
    let file = program(&[BX_LR]);
    let mut machine = Machine::load(&file, 64).unwrap();
    assert_eq!(
        machine.call("g", &[]).err().unwrap(),
        "no function g in this program (stripped?)"
    );
    assert!(machine.reserve(65).is_err());
    assert!(machine.call("f", &[0; 5]).is_err());
    for size in 0..file.len() {
        assert!(Machine::load(&file[..size], 64).is_err(), "{size}");
    }
    for i in 0..240 {
        for x in [0, 0x7f, 0xff] {
            let mut bad = file.clone();
            bad[i] = x;
            // Refused or not, but no panic.
            if let Ok(mut machine) = Machine::load(&bad, 64) {
                machine.limit = 100;
                let _ = machine.call("f", &[]);
            }
        }
    }
}
