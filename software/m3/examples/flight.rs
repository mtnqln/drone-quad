//! Inputs for `probe/tick.rs`: random samples with the motors on, as in `vol/examples/bits.rs`.
//! Not a real flight. Usage: flight [large|small] [SEED] > FILE
pub struct Inputs {
    /// Descent throttle, drag, filter frequency, angles.
    pub setup: [u32; 6],
    pub ticks: Vec<[u32; 13]>,
}

pub fn inputs(small: bool, mut seed: u32, count: u32) -> Inputs {
    let mut draw = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as f32 / u32::MAX as f32
    };
    let (throttle, drag, frequency) = if small {
        (0.195672, 0.2852, 45.)
    } else {
        (0.2601675, 0.1344, 68.)
    };
    let setup = [
        throttle,
        drag,
        frequency,
        0.6 * draw() - 0.3,
        0.6 * draw() - 0.3,
        3.1,
    ];
    let mut time = 0;
    let ticks = (0..count).map(|tick| {
        // One late tick, then a radio loss.
        time += if tick == count / 16 { 2625 } else { 125 };
        let radio = !(count / 4 * 3..count / 5 * 4).contains(&tick);
        let f = [
            draw() - 0.5,
            draw() - 0.5,
            4. * draw(),
            draw() - 0.5,
            draw() - 0.5,
            9.31 + draw(),
        ]
        .map(f32::to_bits);
        let throttle = if tick == 0 { 0. } else { draw() };
        let axes = [2. * draw() - 1., 2. * draw() - 1., 10. * draw() - 5.];
        let mut words = [0; 13];
        words[0] = time;
        words[1..7].copy_from_slice(&f);
        words[7..9].copy_from_slice(&[radio.into(), 1]);
        words[9] = throttle.to_bits();
        words[10..].copy_from_slice(&axes.map(f32::to_bits));
        words
    });
    Inputs {
        setup: setup.map(f32::to_bits),
        ticks: ticks.collect(),
    }
}

#[allow(dead_code)]
fn main() {
    let arguments: Vec<_> = std::env::args().collect();
    let small = match arguments.get(1).map(String::as_str) {
        None | Some("large") => false,
        Some("small") => true,
        _ => panic!("large or small"),
    };
    let seed = arguments.get(2).map_or(1, |x| x.parse().expect("seed"));
    assert_ne!(seed, 0, "the seed cannot be 0");
    let all = inputs(small, seed, 8000);
    let line = |words: &[u32]| {
        let words: Vec<_> = words.iter().map(|x| format!("{x:#x}")).collect();
        println!("{}", words.join(" "));
    };
    line(&all.setup);
    all.ticks.iter().for_each(|t| line(t));
}
