//! DShot300. TIM1 and TIM8 update DMA bursts, not verified on silicon.
use super::*;
use firmware::link::*;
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
        t.write(0x20, outputs(b));
        for &i in b.outputs.iter().flatten() {
            let (port, n) = PINS[i];
            GPIO[port as usize].field(12, 3 << (2 * n), 1 << (2 * n));
            alternate(PINS[i], b.af);
        }
        t.write(0x44, 1 << 15);
    }
}
#[inline(never)]
pub fn send_dshot(
    motors: Option<[f32; 4]>,
    start: u32,
    boundary: u32,
    fifo: &mut u32,
) -> Option<bool> {
    for (i, b) in BANKS.iter().enumerate() {
        let t = timer(b);
        let s = stream(b);
        // Streams 1 and 5 share flag positions in low and high status words.
        let flags = if b.stream == 1 { 0 } else { 4 };
        if !tx_ok(DMA.read(flags), DMA.read(s), DMA.read(s + 4), false, fifo) {
            return None;
        }
        t.write(0, 0);
        t.write(12, 0);
        t.write(0x14, 1); // reset counter with idle compare values
        DMA.write(flags + 8, 0xf40);
        let words = b
            .outputs
            .map(|id| command(id.and_then(|k| motors.map(|m| m[k]))));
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
        if !tx_ok(DMA.read(flags), DMA.read(s), DMA.read(s + 4), true, fifo) {
            return None;
        }
    }
    Some(true)
}

// DMA2 stream 4 has its flags in the lowest group of HISR.
const RX: usize = 0x10 + 0x18 * RX_STREAM as usize;
static mut DATA: [u16; SAMPLES] = [0; SAMPLES];

fn stop_rx() {
    let t = timer(&BANKS[0]);
    t.write(12, 0);
    t.write(0, 0);
    DMA.field(RX, 1, 0);
}
fn restore() -> Option<()> {
    stop_rx();
    let t = timer(&BANKS[0]);
    t.write(0x2c, u32::from(BIT) - 1);
    t.write(0x14, 1);
    for &pin in &PINS[..4] {
        mode(pin, 2);
        if !restored(GPIO[pin.0 as usize].read(0), pin) {
            return None;
        }
    }
    Some(())
}
fn listen(id: usize) -> bool {
    for &pin in &PINS[..4] {
        mode(pin, 0)
    }
    let t = timer(&BANKS[0]);
    stop_rx();
    if DMA.read(RX) & 1 != 0 {
        return false;
    }
    t.write(0x2c, TICKS - 1);
    t.write(0x40, TICKS / 2); // CCR4, no output on the pad
    t.write(0x14, 1);
    t.write(0x10, 0);
    DMA.write(12, 0x3d);
    DMA.write(RX + 4, SAMPLES as u32);
    DMA.write(RX + 8, GPIO[PINS[id].0 as usize].0 as u32 + 16);
    DMA.write(RX + 12, core::ptr::addr_of_mut!(DATA) as u32);
    cortex_m::asm::dmb();
    DMA.write(
        RX,
        RX_CHANNEL << 25 | 2 << 16 | 1 << 13 | 1 << 11 | 1 << 10 | 1,
    );
    t.write(12, 1 << 12);
    t.write(0, 1);
    true
}
fn answer(id: usize, boundary: u32) -> Option<f32> {
    for _ in 0..2048 {
        if !decode_time(micros().wrapping_sub(boundary)) {
            return None;
        }
        if DMA.read(RX) & 1 == 0 {
            if !received(DMA.read(4), DMA.read(RX), DMA.read(RX + 4)) {
                return None;
            }
            cortex_m::asm::dmb();
            // SAFETY: normal mode finished, only main can start another transfer.
            let samples = unsafe { &*core::ptr::addr_of!(DATA) };
            return telemetry::rpm(samples, 1 << PINS[id].1);
        }
    }
    None
}
#[derive(Default)]
pub struct Motors {
    pub fifo: u32,
    link: Link,
    speeds: Speeds,
    capturing: bool,
}
impl Motors {
    #[cfg(not(feature = "motor-test"))]
    pub fn rpm(&self, now: u64) -> Option<(u64, f32)> {
        self.speeds.mean(now)
    }
    #[cfg(not(feature = "motor-test"))]
    pub fn logged(&self, now: u64) -> [u16; 4] {
        self.speeds.logged(now)
    }
    pub fn update(&mut self, values: Option<[f32; 4]>, start: u32, now: u64) -> Option<Frame> {
        if self.link.due(now) {
            restore()?;
            if !send_dshot(values, start, now as u32, &mut self.fifo)? {
                return Some(Frame::Late);
            }
            let id = self.link.sent(now);
            self.speeds.record(id, now, None);
            self.capturing = listen(id);
            return Some(Frame::Sent);
        }
        if let Some(id) = self.link.pending(now) {
            if self.capturing {
                let value = answer(id, now as u32);
                self.speeds.record(id, now - PERIOD, value);
            }
        }
        stop_rx();
        Some(Frame::Receiving)
    }
}
