//! Independent review (issue 66). An ignored test proves an open defect: it must pass after the fix.
use port::{trame, Port};
use std::collections::VecDeque;

#[test]
#[ignore = "defect: the age does not count the time spent waiting in the transport"]
fn a_command_is_never_older_than_it_says() {
    // 200 commands per second into a loop at 400 Hz, which reads 8 bytes at most per step.
    let (mut port, mut line) = (Port::default(), VecDeque::new());
    for step in 0..800u64 {
        let now = step * 2500;
        if step % 2 == 0 {
            // The roll carries the sending date in seconds.
            let sent = now as f32 * 1e-6;
            let data: Vec<u8> = [sent, 0., 0., 0.5].map(f32::to_le_bytes).concat();
            line.extend(trame(1, step as u32 + 1, 200, &data).unwrap().octets());
        }
        let used = port.pas(now, line.make_contiguous());
        line.drain(..used);
        if let Some(r) = port.aide(now) {
            let real = now as f32 * 1e-6 - r.axes[0];
            let said = r.age_us as f32 * 1e-6;
            assert!(real <= 0.2, "sent {real} s ago, age given {said} s");
        }
    }
}
