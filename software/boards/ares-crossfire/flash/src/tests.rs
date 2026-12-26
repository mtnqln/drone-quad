use super::*;
use crate::wire::Cable;
use backup::{frame::Frame, sha256, Link};
use std::path::PathBuf;
use std::{collections::VecDeque, fs, time::Duration};

const SAFE: &[u8] = b"DRONEQUAD:ares-crossfire:no-motors\0";
const LIVE: &[u8] = b"DRONEQUAD:ares-crossfire:motors\0";

fn binary(size: usize, mark: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0x51; size];
    bytes[..8].copy_from_slice(&[0, 0x50, 0, 0x20, 1, 2, 0, 8]);
    bytes[100..100 + mark.len()].copy_from_slice(mark);
    bytes
}

struct Files(PathBuf);
impl Files {
    fn new() -> Self {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../target")
            .join(format!(
                "flash-{}-{:?}",
                std::process::id(),
                std::thread::current().id()
            ));
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::create_dir(&path).unwrap();
        let f = Self(path);
        f.save("original.bin", &binary(131072, b"stock"));
        f.save("image.bin", &binary(1051, SAFE));
        f
    }
    fn save(&self, name: &str, data: &[u8]) {
        fs::write(self.0.join(name), data).unwrap();
        fs::write(
            self.0.join(format!("{name}.sha256")),
            format!("{}  {name}\n", sha256::hex(data)),
        )
        .unwrap();
    }
    fn load(&self, restore: bool, motors: bool) -> Result<Job, Error> {
        Job::load(
            &self.0.join("original.bin"),
            (!restore).then_some(self.0.join("image.bin")).as_deref(),
            motors,
        )
    }
}
impl Drop for Files {
    fn drop(&mut self) {
        fs::remove_dir_all(&self.0).unwrap();
    }
}

#[test]
fn files_vectors_markers_and_motor_permission() {
    let f = Files::new();
    let mut good = binary(65536, SAFE);
    assert!(f.load(false, false).is_ok());
    f.save("image.bin", &good);
    assert!(f.load(false, false).is_ok());
    good[999] ^= 1;
    fs::write(f.0.join("image.bin"), &good).unwrap();
    assert!(f.load(false, false).is_err());
    for mark in [
        b"".as_slice(),
        b"DRONEQUAD:other:no-motors\0",
        &SAFE[..SAFE.len() - 1],
    ] {
        f.save("image.bin", &binary(1024, mark));
        assert!(f.load(false, true).is_err());
    }
    for mark in [SAFE, LIVE, b"DRONEQUAD:unknown"] {
        let mut bad = good.clone();
        bad.extend_from_slice(mark);
        f.save("image.bin", &bad[500..]); // also check a missing vector table
        assert!(f.load(false, true).is_err());
        bad.drain(1000..2000);
        f.save("image.bin", &bad);
        assert!(f.load(false, true).is_err());
    }
    for (offset, word) in [
        (0, 0x20005004u32),
        (0, 0x20000000),
        (0, 0x20000003),
        (4, 0x08000200),
        (4, 0x08000001),
        (4, 0x08000401),
        (4, 0x080003ff),
    ] {
        let mut bad = binary(1023, SAFE);
        bad[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
        f.save("image.bin", &bad);
        assert!(f.load(false, true).is_err());
    }
    for bad in [vec![], vec![1; 7], binary(65537, SAFE)] {
        f.save("image.bin", &bad);
        assert!(f.load(false, true).is_err());
    }
    f.save("image.bin", &binary(2048, LIVE));
    assert!(f.load(false, false).is_err());
    assert!(f.load(false, true).is_ok());
    fs::remove_file(f.0.join("image.bin.sha256")).unwrap();
    assert!(f.load(false, true).is_err());
    for bad in [
        vec![0; 131072],
        binary(131071, b""),
        binary(131073, b""),
        binary(131072, LIVE),
    ] {
        f.save("original.bin", &bad);
        assert!(f.load(true, false).is_err());
    }
    f.save("original.bin", &binary(131072, b"stock"));
    fs::remove_file(f.0.join("original.bin.sha256")).unwrap();
    assert!(f.load(true, false).is_err());
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Step {
    Command,
    ReadAddress,
    ReadLength(u32),
    Page,
    WriteAddress,
    Data(usize),
}

struct Board {
    flash: Vec<u8>,
    id: u16,
    size: u16,
    uid: [u8; 12],
    options: [u8; 16],
    protected: bool,
    commands: [u8; 6],
    out: VecDeque<u8>,
    step: Step,
    erased: Vec<u8>,
    written: Vec<usize>,
    trace: Vec<usize>,
    frames: usize,
    cut: usize,
    tear: bool,
    ignore: bool,
    corrupt: bool,
    change: bool,
    refuse: bool,
    stuck: bool,
}

impl Board {
    fn new() -> Self {
        let mut options = [255; 16];
        options[..2].copy_from_slice(&[0xa5, 0x5a]);
        Self {
            flash: binary(131072, b"stock"),
            id: 0x410,
            size: 128,
            uid: [42; 12],
            options,
            protected: false,
            commands: [0, 1, 2, 0x11, 0x31, 0x43],
            out: VecDeque::new(),
            step: Step::Command,
            erased: vec![],
            written: vec![],
            trace: vec![],
            frames: 0,
            cut: usize::MAX,
            tear: false,
            ignore: false,
            corrupt: false,
            change: false,
            refuse: false,
            stuck: false,
        }
    }
    fn restart(&mut self) {
        self.out.clear();
        self.step = Step::Command;
        self.cut = usize::MAX;
        self.tear = false;
        self.ignore = false;
        self.corrupt = false;
    }
    fn receive(&mut self, b: &[u8]) -> Result<(), Error> {
        assert!(self.out.is_empty());
        self.frames += 1;
        if self.cut == self.frames * 2 {
            return Err(Error::Unplugged);
        }
        let ack = 0x79;
        self.out.push_back(ack);
        let mut sample = true;
        match self.step {
            Step::Command => match b {
                [0x7f] => {}
                [0, 255] => {
                    self.out.extend([6, 0x22]);
                    self.out.extend(self.commands);
                    self.out.push_back(ack);
                }
                [1, 254] => self.out.extend([0x22, 0, 0, ack]),
                [2, 253] => {
                    self.out.push_back(1);
                    self.out.extend(self.id.to_be_bytes());
                    self.out.push_back(ack);
                }
                [0x11, 0xee] if self.protected => self.out[0] = 0x1f,
                [0x11, 0xee] => {
                    self.step = Step::ReadAddress;
                    sample = false;
                }
                [0x43, 0xbc] => self.step = Step::Page,
                [0x31, 0xce] => self.step = Step::WriteAddress,
                _ => panic!("unsafe command {b:x?}"),
            },
            Step::ReadAddress | Step::WriteAddress => {
                assert_eq!(b.len(), 5);
                assert_eq!(b.iter().fold(0, |x, y| x ^ y), 0);
                let a = u32::from_be_bytes(b[..4].try_into().unwrap());
                if self.step == Step::ReadAddress {
                    self.step = Step::ReadLength(a);
                    sample = false;
                } else {
                    assert!((0x08000000..=0x0801ff00).contains(&a));
                    assert_eq!(a % 256, 0);
                    self.step = Step::Data((a - 0x08000000) as usize);
                }
            }
            Step::ReadLength(a) => {
                assert_eq!(b, [b[0], !b[0]]);
                let n = b[0] as usize + 1;
                match a {
                    0x1ffff7e0 => self.out.extend(self.size.to_le_bytes()),
                    0x1ffff800 => self.out.extend(self.options),
                    0x1ffff7e8 => self.out.extend(self.uid),
                    _ => {
                        let at = (a - 0x08000000) as usize;
                        self.out.extend(&self.flash[at..at + n]);
                        if self.change && at == 130816 {
                            self.flash[10240] ^= 1;
                        }
                        sample = matches!(at, 0 | 130816);
                    }
                }
                assert_eq!(self.out.len(), n + 1);
                if sample {
                    self.trace.extend([self.frames - 2, self.frames - 1]);
                }
                self.step = Step::Command;
            }
            Step::Page => {
                let p = b[1];
                assert_eq!(b, [2, p, p, p, 2 ^ p]);
                assert!(p < 128);
                if self.refuse {
                    self.out[0] = 0x1f;
                    self.step = Step::Command;
                    return Ok(());
                }
                self.erased.push(p);
                let at = p as usize * 1024;
                if !self.stuck {
                    self.flash[at..at + 1024].fill(255);
                }
                if self.tear && self.cut == self.frames * 2 + 1 {
                    self.flash[at + 500] = 0x12;
                }
                self.step = Step::Command;
            }
            Step::Data(at) => {
                assert_eq!(b.len(), 258);
                assert_eq!(b[0], 255);
                assert_eq!(b.iter().fold(0, |x, y| x ^ y), 0);
                assert_eq!(self.flash[at..at + 256], [255; 256]);
                self.written.push(at);
                let n = if self.tear && self.cut == self.frames * 2 + 1 {
                    97
                } else {
                    256
                };
                if !self.ignore {
                    self.flash[at..at + n].copy_from_slice(&b[1..=n]);
                }
                if self.corrupt {
                    self.flash[131071] ^= 1;
                    self.corrupt = false;
                }
                self.step = Step::Command;
            }
        }
        if sample {
            self.trace.push(self.frames);
        }
        Ok(())
    }
}
impl Link for Board {
    fn send(&mut self, frame: &Frame) -> Result<(), Error> {
        self.receive(frame.bytes())
    }
    fn byte(&mut self, _: Duration) -> Result<u8, Error> {
        if self.cut == self.frames * 2 + 1 {
            return Err(Error::Unplugged);
        }
        self.out.pop_front().ok_or(Error::Silent)
    }
}
impl Cable for Board {
    fn transmit(&mut self, b: &[u8]) -> Result<(), Error> {
        self.receive(b)
    }
}

fn run(f: &Files, b: &mut Board, restore: bool) -> Result<(), Error> {
    f.load(restore, false)?.run(b, |_| Ok(true))
}

#[test]
fn no_erase_until_confirmed_and_compared_again() {
    let f = Files::new();
    for case in 0..12 {
        let mut b = Board::new();
        match case {
            0 => b.id = 0x414,
            1 => b.size = 64,
            2 => b.protected = true,
            3 => b.options[0] = 0,
            4 => b.uid.fill(0),
            5 => b.uid.fill(255),
            6 => b.flash[131071] ^= 1,
            7 => b.flash[9] ^= 1,
            8 => b.commands[4] = 0,
            9 => b.commands[5] = 0x44,
            10 => b.options[8] = 0,
            _ => b.id = 0x420,
        }
        for restore in [false, true] {
            b.restart();
            assert!(run(&f, &mut b, restore).is_err(), "case {case}");
            assert!(b.erased.is_empty() && b.written.is_empty());
        }
    }
    let mut b = Board::new();
    let job = f.load(false, false).unwrap();
    assert!(job.run(&mut b, |_| Ok(false)).is_err());
    b.restart();
    assert!(job
        .run(&mut b, |_| {
            fs::write(f.0.join("original.bin"), b"lost").unwrap();
            Ok(true)
        })
        .is_err());
    assert!(b.erased.is_empty());
    assert!(!f.0.join("original.bin.recovery").exists());
}

#[test]
fn whole_page_padding_equal_page_skipped_and_restore() {
    let f = Files::new();
    let mut b = Board::new();
    let original = b.flash.clone();
    run(&f, &mut b, false).unwrap();
    assert_eq!(b.erased, [0, 1]);
    assert_eq!(b.written.last(), Some(&0));
    assert_eq!(&b.flash[..1051], binary(1051, SAFE));
    assert_eq!(&b.flash[1051..2048], [255; 997]);
    assert_eq!(b.flash[2048..], original[2048..]);
    run(&f, &mut b, false).unwrap();
    assert_eq!(b.erased, [0, 1]);
    run(&f, &mut b, true).unwrap();
    assert_eq!(b.flash, original);
    assert_eq!(b.erased, [0, 1, 0, 1]);
    assert_eq!(fs::read(f.0.join("original.bin")).unwrap(), original);
    b.flash[20] ^= 1;
    assert!(run(&f, &mut b, false).is_err());
}

#[test]
fn recovery_needs_the_same_chip_and_intact_files() {
    let f = Files::new();
    let mut b = Board::new();
    run(&f, &mut b, false).unwrap();
    b.erased.clear();
    b.uid[7] ^= 1;
    assert!(run(&f, &mut b, true).is_err());
    b.uid[7] ^= 1;
    let stock = binary(131072, b"stock");
    f.save("original.bin", &binary(131072, b"different"));
    assert!(run(&f, &mut b, true).is_err());
    f.save("original.bin", &stock);
    let path = f.0.join("original.bin.recovery");
    let proof = fs::read(&path).unwrap();
    assert!(proof.windows(stock.len()).any(|x| x == stock));
    fs::write(&path, &proof[1..]).unwrap();
    assert!(run(&f, &mut b, true).is_err());
    fs::remove_file(&path).unwrap();
    assert!(run(&f, &mut b, true).is_err());
    assert!(b.erased.is_empty());
}

#[test]
fn false_success_and_collateral_damage_are_detected() {
    for wrong_page in [false, true] {
        let f = Files::new();
        let mut b = Board::new();
        b.corrupt = wrong_page;
        b.ignore = !wrong_page;
        assert!(run(&f, &mut b, false).is_err());
        assert_eq!(
            fs::read(f.0.join("original.bin")).unwrap(),
            binary(131072, b"stock")
        );
        b.restart();
        run(&f, &mut b, true).unwrap();
        assert_eq!(b.flash, binary(131072, b"stock"));
    }
}

#[test]
fn cut_before_each_request_or_reply_then_restart_from_disk() {
    for restore in [false, true] {
        let prepare = || {
            let f = Files::new();
            let mut b = Board::new();
            if restore {
                run(&f, &mut b, false).unwrap();
            }
            b.frames = 0;
            b.trace.clear();
            (f, b)
        };
        let (f, mut good) = prepare();
        run(&f, &mut good, restore).unwrap();
        drop(f);
        println!("restore={restore}, {} cuts", good.trace.len() * 2);
        // All command phases. For repeated reads use first and last blocks of each pass.
        for frame in good.trace {
            for cut in [frame * 2, frame * 2 + 1] {
                let (f, mut b) = prepare();
                b.cut = cut;
                b.tear = true;
                assert!(run(&f, &mut b, restore).is_err(), "cut {cut}");
                b.restart();
                run(&f, &mut b, restore).unwrap_or_else(|e| panic!("cut {cut}: {e}"));
                assert_eq!(b.flash, good.flash);
                if !restore {
                    run(&f, &mut b, true).unwrap();
                }
                assert_eq!(b.flash, binary(131072, b"stock"));
            }
        }
    }
}

#[test]
fn confirmation_is_literal_and_cannot_come_from_a_pipe() {
    for line in [
        "",
        "yes\n",
        "WRITE MOTORS",
        "WRITE MOTORS \n",
        "WRITE NO MOTORS\n",
        "restore original\n",
    ] {
        assert!(!approved(true, "WRITE MOTORS", line));
    }
    assert!(!approved(false, "WRITE MOTORS", "WRITE MOTORS\n"));
    assert!(approved(true, "WRITE MOTORS", "WRITE MOTORS\n"));
    assert!(approved(true, "RESTORE ORIGINAL", "RESTORE ORIGINAL\n"));
}

#[test]
fn cli_rejects_bad_options_and_loads_before_opening_any_port() {
    let f = Files::new();
    let path = f.0.join("original.bin");
    let image = f.0.join("image.bin");
    let (path, image) = (path.to_str().unwrap(), image.to_str().unwrap());
    for bad in [
        vec!["restore", "dummy", path, "--allow-motors"],
        vec!["write", "dummy", path, image, "--force"],
        vec!["write", "dummy", path],
        vec!["go", "dummy", path],
    ] {
        assert!(parse(&bad).is_err());
    }
    assert_eq!(
        parse(&["restore", "dummy", path]).unwrap().1.action,
        "RESTORE ORIGINAL"
    );
    assert_eq!(
        parse(&["write", "dummy", path, image]).unwrap().1.action,
        "WRITE NO MOTORS"
    );
    f.save("image.bin", &binary(1024, LIVE));
    assert!(parse(&["write", "dummy", path, image]).is_err());
    assert_eq!(
        parse(&["write", "dummy", path, image, "--allow-motors"])
            .unwrap()
            .1
            .action,
        "WRITE MOTORS"
    );
}

#[test]
fn no_program_after_a_change_nack_or_silently_failed_erase() {
    for fault in 0..3 {
        let f = Files::new();
        let mut b = Board::new();
        b.change = fault == 0;
        b.refuse = fault == 1;
        b.stuck = fault == 2;
        assert!(run(&f, &mut b, false).is_err());
        assert!(b.written.is_empty());
        if fault != 2 {
            assert!(b.erased.is_empty());
        } else {
            assert_eq!(b.erased, [0]);
        }
    }
}

#[test]
fn damaged_or_unwritable_recovery_file_never_authorizes_an_erase() {
    let f = Files::new();
    let mut b = Board::new();
    let proof = f.0.join("original.bin.recovery");
    assert!(f
        .load(false, false)
        .unwrap()
        .run(&mut b, |_| {
            fs::write(&proof, b"another file").unwrap();
            Ok(true)
        })
        .is_err());
    assert_eq!(fs::read(&proof).unwrap(), b"another file");
    assert!(run(&f, &mut b, false).is_err());
    assert!(b.erased.is_empty());
}

#[test]
fn the_operator_sees_the_exact_image_and_pages_before_the_first_erase() {
    let f = Files::new();
    let mut b = Board::new();
    let job = f.load(false, false).unwrap();
    let mut shown = false;
    assert!(job
        .run(&mut b, |plan| {
            assert!(plan.contains("WRITE NO MOTORS"));
            assert!(plan.contains("image.bin") && plan.contains("1051 bytes"));
            assert!(plan.contains("[0, 1]"));
            assert!(plan.contains(&sha256::hex(&binary(1051, SAFE))));
            shown = true;
            Ok(false)
        })
        .is_err());
    assert!(shown && b.erased.is_empty());
}

/// Damage outside the image, for example in the settings of the original, does not stay.
#[test]
fn a_second_write_also_repairs_the_pages_of_the_original() {
    let f = Files::new();
    let mut b = Board::new();
    b.corrupt = true;
    assert!(run(&f, &mut b, false).is_err());
    b.restart();
    run(&f, &mut b, false).unwrap();
    assert_eq!(b.flash[2048..], binary(131072, b"stock")[2048..]);
}

/// The original firmware can save a setting after the backup. The way out must be in the message.
#[test]
fn a_changed_setting_asks_for_a_new_backup_and_a_lost_recovery_file_does_not() {
    let f = Files::new();
    let mut b = Board::new();
    b.flash[127 * 1024 + 3] ^= 1;
    let e = run(&f, &mut b, false).unwrap_err().to_string();
    assert!(
        e.contains("1 bytes differ, the first in page 127") && e.contains("save PORT second"),
        "{e}"
    );
    let mut half = Board::new();
    half.flash[..1024].fill(255);
    let mut ours = Board::new();
    ours.flash[100..100 + SAFE.len()].copy_from_slice(SAFE);
    for mut b in [half, ours] {
        let e = run(&f, &mut b, true).unwrap_err().to_string();
        assert!(
            e.contains("no recovery file") && !e.contains("second"),
            "{e}"
        );
        assert!(b.erased.is_empty());
    }
}
