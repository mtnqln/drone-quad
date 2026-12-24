//! DShot300. TIM1 and TIM8 update DMA bursts, not verified on silicon.
use super::*;
const DMA: Block = Block(chip::DMA2::ptr().cast());
// Normal .bss in SRAM. Only the main loop writes, after both streams stop.
static mut BUFFERS: [[[u16; 3]; 18]; 2] = [[[0; 3]; 18]; 2];
fn timer(b: &Bank) -> Block {
    match b.timer {
        1 => Block(chip::TIM1::ptr().cast()),
        8 => Block(chip::TIM8::ptr().cast()),
        _ => halt(),
    }
}
fn stream(b: &Bank) -> usize {
    0x10 + 0x18 * b.stream as usize
}
pub fn init() {
    RCC.field(0x30, 0, 1 << 22);
    RCC.field(0x44, 0, 3);
    RCC.read(0x44);
    for b in &BANKS {
        let t = timer(b);
        t.write(0x2c, u32::from(BIT) - 1);
        t.write(0x18, 0x6868); // PWM1 with preload
        t.write(0x1c, 0x68);
        t.write(0x48, 13 | 2 << 8); // CCR1 base, three transfers
        t.write(0x14, 1);
        let mut enable = 0;
        for (ch, id) in b.outputs.iter().enumerate() {
            if let Some(i) = id {
                enable |= 1 << (4 * ch);
                alternate(PINS[*i], b.af)
            }
        }
        t.write(0x20, enable);
        t.write(0x44, 1 << 15);
    }
}
#[inline(never)]
pub fn send_dshot(motors: Option<[f32; 4]>, start: u32, boundary: u32) -> Option<bool> {
    for (i, b) in BANKS.iter().enumerate() {
        let t = timer(b);
        let s = stream(b);
        // Streams 1 and 5 share flag positions in low and high status words.
        let flags = if b.stream == 1 { 0 } else { 4 };
        if DMA.read(s) & 1 != 0 || DMA.read(flags) & 0x340 != 0 || DMA.read(s + 4) != 0 {
            return None;
        }
        t.write(0, 0);
        t.write(12, 0);
        t.write(0x14, 1); // reset counter with idle compare values
        DMA.write(flags + 8, 0xf40);
        let words = b
            .outputs
            .map(|id| drivers::dshot::encode(id.and_then(|k| motors.map(|m| m[k])), false));
        // SAFETY: i is 0 or 1. The stream is disabled and no reference escapes.
        let ptr = unsafe {
            core::ptr::addr_of_mut!(BUFFERS)
                .cast::<[[u16; 3]; 18]>()
                .add(i)
        };
        unsafe { ptr.write_volatile(burst(words)) }
        DMA.write(s + 4, 54);
        DMA.write(s + 8, t.0 as u32 + 0x4c);
        DMA.write(s + 12, ptr as u32);
        cortex_m::asm::dmb();
    }
    if !can_launch(micros().wrapping_sub(boundary)) {
        for b in &BANKS {
            DMA.write(stream(b) + 4, 0);
        }
        return Some(false);
    }
    for b in &BANKS {
        let s = stream(b);
        let t = timer(b);
        DMA.write(
            s,
            b.channel << 25 | 2 << 16 | 1 << 13 | 1 << 11 | 1 << 10 | 1 << 6 | 1,
        );
        t.write(12, 1 << 8);
    }
    for b in &BANKS {
        timer(b).write(0, 1)
    }
    // Bound the wait even if the cycle counter fails. Do not feed on a partial frame.
    for b in &BANKS {
        let flags = if b.stream == 1 { 0 } else { 4 };
        let s = stream(b);
        for _ in 0..4096 {
            if DMA.read(s) & 1 == 0 {
                break;
            }
            if cycles().wrapping_sub(start) >= CPU / HZ {
                return None;
            }
        }
        if !complete(DMA.read(flags), DMA.read(s), DMA.read(s + 4)) {
            return None;
        }
    }
    Some(true)
}
