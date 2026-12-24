use flight_log::Record;

#[test]
fn round_trip() {
    use flight_log::{Event, Reader};

    let mut expected = Vec::new();
    let data = flight(|r| expected.push(r));
    assert_eq!(expected.len(), 1600);
    assert!(expected.iter().any(|r| r.motors[0] > 0.0));
    let mut rows = expected.into_iter();
    for event in Reader::new(&data) {
        let Event::Block(block) = event else {
            panic!("broken log")
        };
        for actual in block.records() {
            let original: Record = rows.next().unwrap();
            assert_eq!(actual.encode(), original.encode());
            let saved = Record::decode(&original.encode());
            let bits = |r: Record| {
                [r.gyro, r.accel, r.angles, r.axes]
                    .into_iter()
                    .flatten()
                    .chain(r.motors)
                    .chain([r.throttle, r.load])
                    .map(f32::to_bits)
            };
            assert!(bits(actual).eq(bits(saved)));
        }
    }
    assert!(rows.next().is_none());
}

fn flight(mut observe: impl FnMut(Record)) -> Vec<u8> {
    use flight_log::Writer;
    use simu::{
        boucle::{simuler, Essai},
        controleur::Noyau,
        modele::Etat,
        params_generes::GRAND_DRONE,
        pilote::Pilote,
    };

    let drone = &GRAND_DRONE;
    let trial = Essai::new(drone, Etat::default(), 4_000_000, 1);
    let mut kernel = Noyau::<400>::new(drone, [0.0; 3]).unwrap();
    let pilot = Pilote::new(drone, Some(2.0));
    let mut data = Vec::new();
    let mut writer = Writer::<1>::new(1);
    let mut drain = |writer: &mut Writer<1>| {
        if let Some(block) = writer.ready() {
            data.extend_from_slice(block);
            writer.release();
        }
    };
    simuler(&trial, 400, &mut kernel, &pilot, None, |step| {
        let narrow = |x: f64| x as f32;
        let record = Record {
            date_us: step.t_us as u32,
            gyro: step.imu.gyro.map(narrow),
            accel: step.imu.accel.map(narrow),
            angles: step.sortie.angles.map(narrow),
            axes: step.radio.axes.map(narrow),
            throttle: step.radio.gaz as f32,
            motors: step.sortie.moteurs.map(narrow),
            mode: step.sortie.mode as u8,
            battery: u16::MAX,
            load: f32::NAN,
            dropped: 0,
        };
        observe(record);
        assert!(writer.push(&record));
        drain(&mut writer);
    })
    .unwrap();
    writer.flush();
    drain(&mut writer);
    data
}

fn main() -> std::io::Result<()> {
    use std::io::Write;
    std::io::stdout().write_all(&flight(|_| {}))
}
