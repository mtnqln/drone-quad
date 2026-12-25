use flight_log::{Block, FastPage, Record, Writer};

#[test]
fn interleave_without_closing_a_partial_record_page() {
    let mut writer = Writer::<2>::new(17);
    let mut page = FastPage::default();
    let record = Record::decode(&[0; 40]);
    assert!(writer.push(&record));
    assert!(!writer.push_fast(&page));
    for i in 0..38 {
        assert_eq!(
            page.push(500 * i, [i as f32 / 2., -2., 0.], [1, 0, 9000, 24000]),
            i == 37
        );
    }
    assert!(writer.push_fast(&page));
    let bytes = *writer.ready().unwrap();
    let block = Block::parse(&bytes).unwrap();
    assert_eq!(
        (block.flight, block.number, block.records().count()),
        (17, 0, 0)
    );
    let fast = block.fast().unwrap();
    assert_eq!(fast.date_us, 0);
    assert_eq!(fast.rpm, [1, 0, 9000, 24000]);
    assert_eq!(fast.gyro[37], [18.5, -2., 0.]);
    for i in 0..256 {
        let mut bad = bytes;
        bad[i] ^= 1;
        assert!(Block::parse(&bad).is_none());
    }
    assert!(!writer.push_fast(&page));
    assert_eq!(writer.dropped(), 1);
    assert_eq!(writer.ready(), Some(&bytes));
    writer.release();
    assert!(writer.push(&record));
    writer.flush();
    let normal = Block::parse(writer.ready().unwrap()).unwrap();
    assert!(normal.fast().is_none());
    assert_eq!(normal.number, 1);
    assert_eq!(normal.records().last().unwrap().dropped, 1);
    assert_eq!(normal.records().count(), 2);
}

#[test]
fn restart_after_a_missing_tick_and_wrap_the_clock() {
    let mut page = FastPage::default();
    let start = u32::MAX - 500;
    for i in 0..39u32 {
        assert_eq!(
            page.push(
                start.wrapping_add(i * 500 + if i == 0 { 0 } else { 500 }),
                [0.; 3],
                [0; 4]
            ),
            i == 38
        );
    }
    let mut writer = Writer::<1>::new(2);
    assert!(writer.push_fast(&page));
    assert_eq!(
        Block::parse(writer.ready().unwrap())
            .unwrap()
            .fast()
            .unwrap()
            .date_us,
        499
    );
    page.reset();
    assert!(!writer.push_fast(&page));
}

#[test]
fn separate_limits_survive_queue_wrap() {
    let mut writer = Writer::<4>::with_reserved_pages(8, 2);
    let mut page = FastPage::default();
    for i in 0..38 {
        page.push(i * 500, [0.; 3], [0; 4]);
    }
    let record = Record::decode(&[0; 40]);
    for round in 0..4 {
        assert!(writer.push_fast(&page));
        assert!(writer.push(&record));
        assert!(writer.push_fast(&page));
        assert!(!writer.push_fast(&page));
        for _ in 0..11 {
            assert!(writer.push(&record));
        }
        assert!(!writer.push(&record));
        for i in 0..4 {
            let block = Block::parse(writer.ready().unwrap()).unwrap();
            assert_eq!(block.number, round * 4 + i);
            assert_eq!(block.fast().is_some(), i < 2);
            writer.release();
        }
    }
    assert_eq!(writer.dropped(), 8);
}

#[test]
fn read_speeds_only_when_starting_a_page() {
    let mut page = FastPage::default();
    let mut reads = 0;
    for i in 0..76 {
        page.push_with_rpm(i * 500, [0.; 3], || {
            reads += 1;
            [0; 4]
        });
    }
    assert_eq!(reads, 2);
}
