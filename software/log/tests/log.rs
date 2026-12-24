use flight_log::{Block, Event, Reader, Record, Writer, BLOCK_BYTES, RECORDS_PER_BLOCK};

const PLAIN: Record = Record {
    date_us: 1_000_000,
    gyro: [1., -1., 0.5],
    accel: [0., 0., 9.8],
    angles: [0.1, -0.1, 3.],
    axes: [0.25, -0.25, 1.],
    throttle: 0.5,
    motors: [0.2, 0.4, 0.6, 1.],
    mode: 1,
    battery: 2048,
    load: 0.25,
    dropped: 0,
};
const EXTREME: Record = Record {
    date_us: 1_000_125,
    gyro: [f32::NAN, f32::INFINITY, f32::NEG_INFINITY],
    accel: [1000., -1000., 0.],
    angles: [0.; 3],
    axes: [f32::NAN; 3],
    throttle: f32::NAN,
    motors: [2., -1., f32::NAN, 0.],
    mode: 4,
    battery: u16::MAX,
    load: f32::NAN,
    dropped: 0,
};

fn known() -> Vec<u8> {
    include_str!("known.hex")
        .lines()
        .flat_map(|line| line.split('#').next().unwrap().split_whitespace())
        .map(|byte| u8::from_str_radix(byte, 16).unwrap())
        .collect()
}

/// Full blocks, with the record rank as date.
fn flight(number: u16, blocks: usize) -> Vec<u8> {
    let mut writer = Writer::<2>::new(number);
    let mut out = Vec::new();
    for i in 0..blocks * RECORDS_PER_BLOCK {
        assert!(writer.push(&Record {
            date_us: i as u32,
            ..PLAIN
        }));
        if let Some(block) = writer.ready() {
            out.extend(block);
            writer.release();
        }
    }
    out
}

/// Short form of the events: (B)lock, (G)ap, (S)kipped.
fn events(data: &[u8]) -> Vec<(char, usize, usize)> {
    Reader::new(data)
        .map(|event| match event {
            Event::Block(b) => ('B', b.flight.into(), b.number as usize),
            Event::Gap {
                expected, found, ..
            } => ('G', expected as usize, found as usize),
            Event::Skipped { offset, bytes } => ('S', offset, bytes),
        })
        .collect()
}

#[test]
fn known_bytes_both_ways() {
    let mut writer = Writer::<1>::new(7);
    assert!(writer.push(&PLAIN) && writer.push(&EXTREME));
    assert!(writer.ready().is_none());
    writer.flush();
    assert_eq!(writer.ready().unwrap()[..], known()[..]);

    let bytes = known();
    let block = Block::parse(&bytes).unwrap();
    assert_eq!((block.flight, block.number), (7, 0));
    let records: Vec<_> = block.records().collect();
    assert_eq!(records.len(), 2);
    assert_eq!(records[0], PLAIN);
    let r = records[1];
    assert!(r.gyro[0].is_nan() && r.load.is_nan() && r.throttle.is_nan() && r.motors[2].is_nan());
    assert!(r.axes.iter().all(|x| x.is_nan()));
    assert_eq!(r.gyro[1..], [f32::INFINITY, f32::NEG_INFINITY]);
    assert_eq!(r.accel, [163.83, -163.83, 0.]);
    assert_eq!((r.motors[0], r.motors[1]), (1.016, 0.));
    assert_eq!((r.mode, r.battery), (4, u16::MAX));
}

#[test]
fn values_saturate_and_never_wrap() {
    let read = |x: f32| {
        Record::decode(
            &Record {
                gyro: [x; 3],
                motors: [x; 4],
                dropped: 65535,
                ..PLAIN
            }
            .encode(),
        )
    };
    assert_eq!(read(0.).dropped, 65535);
    let mut before = read(f32::MIN);
    assert_eq!((before.gyro[0], before.motors[0]), (-32766. / 900., 0.));
    for i in -80_000..=80_000 {
        let x = i as f32 * 0.001;
        let r = read(x);
        assert!(r.gyro[0] >= before.gyro[0] && r.motors[0] >= before.motors[0]);
        if x.abs() < 36.4 {
            assert!((r.gyro[0] - x).abs() <= 0.51 / 900., "{x}");
        }
        if (0. ..=1.016).contains(&x) {
            assert!((r.motors[0] - x).abs() <= 0.51 / 250., "{x}");
        }
        before = r;
    }
    let top = read(f32::MAX);
    assert_eq!((top.gyro[0], top.motors[0]), (32766. / 900., 1.016));
    assert_eq!(top.gyro, before.gyro);
}

#[test]
fn full_buffer_drops_and_counts() {
    let mut writer = Writer::<2>::new(1);
    for _ in 0..2 * RECORDS_PER_BLOCK {
        assert!(writer.push(&PLAIN));
    }
    let oldest = *writer.ready().unwrap();
    for _ in 0..3 {
        assert!(!writer.push(&PLAIN));
    }
    writer.flush();
    assert_eq!(writer.dropped(), 3);
    assert_eq!(*writer.ready().unwrap(), oldest);
    writer.release();
    assert!(writer.push(&PLAIN));
    writer.flush();
    let mut out = oldest.to_vec();
    while let Some(block) = writer.ready() {
        out.extend(block);
        writer.release();
    }
    writer.release();
    assert_eq!(events(&out), [('B', 1, 0), ('B', 1, 1), ('B', 1, 2)]);
    let last = Block::parse(&out[2 * BLOCK_BYTES..]).unwrap();
    assert_eq!(last.records().map(|r| r.dropped).collect::<Vec<_>>(), [3]);

    while writer.push(&PLAIN) {}
    for _ in 0..70_000 {
        writer.push(&PLAIN);
    }
    assert_eq!(writer.dropped(), 65535);
}

#[test]
fn every_flipped_bit_is_found() {
    let good = flight(1, 3);
    for bit in 0..BLOCK_BYTES * 8 {
        let mut bad = good.clone();
        bad[BLOCK_BYTES + bit / 8] ^= 1 << (bit % 8);
        assert_eq!(
            events(&bad),
            [('B', 1, 0), ('S', 256, 256), ('G', 1, 2), ('B', 1, 2)],
            "bit {bit}"
        );
    }
}

#[test]
fn cut_files() {
    let good = flight(1, 2);
    assert!(events(&[]).is_empty());
    for end in 1..good.len() {
        let blocks = end / BLOCK_BYTES;
        let mut expected = vec![('B', 1, 0); blocks];
        if end % BLOCK_BYTES > 0 {
            expected.push(('S', blocks * BLOCK_BYTES, end % BLOCK_BYTES));
        }
        assert_eq!(events(&good[..end]), expected);
    }
    // A missing piece shifts the next block.
    for start in 1..BLOCK_BYTES {
        let expected = [('S', 0, BLOCK_BYTES - start), ('G', 0, 1), ('B', 1, 1)];
        assert_eq!(events(&good[start..]), expected);
    }
}

#[test]
fn blocks_out_of_order() {
    let good = flight(1, 4);
    let blocks: Vec<_> = good.chunks(BLOCK_BYTES).collect();
    assert_eq!(
        events(&[blocks[0], blocks[2], blocks[1], blocks[3]].concat()),
        [
            ('B', 1, 0),
            ('G', 1, 2),
            ('B', 1, 2),
            ('G', 3, 1),
            ('B', 1, 1),
            ('G', 2, 3),
            ('B', 1, 3),
        ]
    );
}

#[test]
fn two_flights_then_erased_memory() {
    let data = [flight(1, 2), flight(2, 2), vec![0xFF; 1000]].concat();
    let expected = [
        ('B', 1, 0),
        ('B', 1, 1),
        ('B', 2, 0),
        ('B', 2, 1),
        ('S', 1024, 1000),
    ];
    assert_eq!(events(&data), expected);
    let dates = Reader::new(&data[..512]).flat_map(|event| match event {
        Event::Block(b) => b.records().map(|r| r.date_us).collect(),
        _ => vec![],
    });
    assert!(dates.eq(0..12));
}

#[test]
fn random_bytes_never_panic() {
    let mut x = 62_u32;
    let mut random = || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x
    };
    let good = flight(3, 4);
    for _ in 0..500 {
        let noise: Vec<u8> = (0..random() % 1500).map(|_| random() as u8).collect();
        assert!(events(&noise).iter().all(|e| e.0 == 'S'));
        // Every record made of random bytes decodes, and good blocks survive noise around them.
        if let Some(b) = noise.first_chunk() {
            Record::decode(b);
        }
        let mixed = [&noise, &good[..], &noise].concat();
        let found = events(&mixed);
        assert_eq!(found.iter().filter(|e| e.0 == 'B').count(), 4);
        // Damage at random places, magic included.
        let mut bad = good.clone();
        for _ in 0..random() % 20 {
            let at = random() as usize % bad.len();
            bad[at] = random() as u8;
        }
        let skipped: usize = events(&bad)
            .iter()
            .filter(|e| e.0 == 'S')
            .map(|e| e.2)
            .sum();
        let blocks = events(&bad).iter().filter(|e| e.0 == 'B').count();
        assert_eq!(skipped + blocks * BLOCK_BYTES, bad.len());
    }
}
