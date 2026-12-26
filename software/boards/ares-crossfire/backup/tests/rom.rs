//! The whole work against a fake bootloader.
mod fake;
use backup::{
    files::{self, Check},
    rom, sha256, Error,
};
use fake::{files as count, folder, random, Fault, RomBoard};
use std::{fs, path::Path};

fn save(board: &mut RomBoard, folder: &Path) -> Result<files::Saved, Error> {
    files::save(board, folder, "original", &mut |_| {})
}

fn refused(mut board: RomBoard, name: &str, words: &str) {
    let folder = folder(name);
    let error = save(&mut board, &folder).unwrap_err().to_string();
    assert!(error.contains(words), "{error}");
    assert_eq!(count(&folder), 0);
}

#[test]
fn a_128_kb_flash_is_saved_and_checked() {
    let folder = folder("nominal");
    let mut board = RomBoard::new(0x410, 128);
    let mut last = 0;
    let saved = files::save(&mut board, &folder, "original", &mut |p| last = p).unwrap();
    assert_eq!(last, 100);
    assert_eq!(
        (saved.chip.id, saved.chip.kbytes, saved.chip.bootloader),
        (0x410, 128, 0x22)
    );
    assert_eq!(fs::read(&saved.path).unwrap(), board.flash);
    let sum = fs::read_to_string(folder.join("original.bin.sha256")).unwrap();
    assert_eq!(
        sum,
        format!("{}  original.bin\n", sha256::hex(&board.flash))
    );

    // The board is still awake: no need to unplug it between two commands.
    assert_eq!(
        files::check(&mut board, &saved.path, &mut |_| {}),
        Ok(Check::Same)
    );
    board.flash[70_000] ^= 1;
    board.flash[131_071] ^= 1;
    let different = Check::Different {
        bytes: 2,
        first: 70_000,
    };
    assert_eq!(
        files::check(&mut board, &saved.path, &mut |_| {}),
        Ok(different)
    );
}

#[test]
fn a_file_is_never_overwritten() {
    for existing in ["original.bin", "original.bin.sha256"] {
        let folder = folder(&format!("exists-{}", existing.len()));
        fs::create_dir_all(&folder).unwrap();
        fs::write(folder.join(existing), "old").unwrap();
        let mut board = RomBoard::new(0x410, 64);
        let error = save(&mut board, &folder).unwrap_err().to_string();
        assert!(error.contains("already exists"), "{error}");
        assert!(board.received.is_empty());
        assert_eq!(
            (count(&folder), fs::read(folder.join(existing)).unwrap()),
            (1, b"old".to_vec())
        );
    }
}

#[test]
fn a_name_cannot_leave_the_folder() {
    for name in ["", "../x", "a/b", "a.b", "é", &"a".repeat(61)] {
        let error = files::save(
            &mut RomBoard::new(0x410, 64),
            &folder("name"),
            name,
            &mut |_| {},
        )
        .unwrap_err();
        assert!(error.to_string().contains("only use letters"), "{name}");
    }
}

#[test]
fn a_protected_flash_stops_with_an_explanation() {
    let mut board = RomBoard::new(0x410, 128);
    board.protected = true;
    refused(board, "protected", "ERASES the whole flash");
    // Readable, but the option bytes say protected (PM0075 table 6).
    for rdp in [[0xFF, 0xFF], [0xA5, 0xA5], [0x00, 0xFF]] {
        let mut board = RomBoard::new(0x410, 128);
        board.options[..2].copy_from_slice(&rdp);
        refused(board, "option", "ERASES the whole flash");
    }
}

#[test]
fn an_empty_or_strange_flash_is_refused() {
    for byte in [0xFF, 0x00] {
        let mut board = RomBoard::new(0x410, 64);
        board.flash.fill(byte);
        refused(board, "empty", "Nothing is saved");
    }
    let mut board = RomBoard::new(0x410, 64);
    board.flash[4..8].copy_from_slice(&(0x0800_0001u32 + 64 * 1024).to_le_bytes());
    refused(board, "entry", "Nothing is saved");
}

#[test]
fn unknown_chips_and_impossible_sizes_are_refused() {
    refused(RomBoard::new(0x413, 128), "chip", "0x413");
    for kbytes in [0, 32, 63, 129, 256, 0xFFFF] {
        let mut board = RomBoard::new(0x410, 128);
        board.kbytes = kbytes;
        refused(board, "size", "impossible");
    }
    for (id, kbytes) in [(0x412, 16), (0x412, 32), (0x410, 64), (0x414, 512)] {
        assert!(save(&mut RomBoard::new(id, kbytes), &folder("sizes")).is_ok());
    }
}

#[test]
fn a_flash_shorter_than_announced_is_refused() {
    let mut board = RomBoard::new(0x410, 128);
    board.flash.truncate(64 * 1024);
    refused(board, "short", "refused the step 'address'");
}

/// Two equal readings of half the flash must not pass for a full copy.
#[test]
fn a_size_read_wrong_once_is_refused() {
    let mut board = RomBoard::new(0x410, 128);
    board.first_kbytes = Some(64);
    refused(board, "half", "two different identities");
}

#[test]
fn a_board_in_normal_mode_is_explained() {
    let mut board = RomBoard::new(0x410, 128);
    board.normal_mode = true;
    refused(board, "normal", "BOOT step");
}

#[test]
fn a_cable_pulled_out_leaves_no_file() {
    for n in [0, 1, 20, 5_000, 30_000] {
        let mut board = RomBoard::new(0x412, 16);
        board.fault = Fault::Unplug(n);
        refused(board, "unplug", "connection was lost");
    }
}

/// One fault anywhere: either a perfect copy or no file at all.
#[test]
fn a_fault_never_gives_a_bad_file() {
    let mut clean = RomBoard::new(0x412, 16);
    save(&mut clean, &folder("clean")).unwrap();
    let (received, sent) = (clean.received.len() as u32, clean.sent as u32);

    let mut seed = 214;
    let folder = folder("fuzz");
    let (mut good, mut bad) = (0, 0);
    for run in 0..3000 {
        let mask = 1 << (random(&mut seed) % 8);
        let noise = [0x79, 0x1F, 0x00, 0xFF, random(&mut seed) as u8][run % 5];
        // Half of the faults in the first exchanges, where the identity is read.
        let near = |all: u32| if run % 2 == 0 { all.min(80) } else { all };
        let (i, o) = (
            random(&mut seed) % near(received),
            random(&mut seed) % near(sent),
        );
        let (i, o) = (i as usize, o as usize);
        let fault = [
            Fault::LostIn(i),
            Fault::FlipIn(i, mask),
            Fault::LostOut(o),
            Fault::FlipOut(o, mask),
            Fault::Noise(o, noise),
            Fault::Unplug(o),
        ][run % 6];
        let mut board = RomBoard::new(0x412, 16);
        board.fault = fault;
        match save(&mut board, &folder) {
            Ok(saved) => {
                assert_eq!(fs::read(&saved.path).unwrap(), board.flash, "{fault:?}");
                fs::remove_dir_all(&folder).unwrap();
                good += 1;
            }
            Err(_) => {
                assert_eq!(count(&folder), 0, "{fault:?}");
                bad += 1;
            }
        }
    }
    assert!(good > 0 && bad > 2000, "{good} good, {bad} refused");
}

#[test]
fn a_damaged_or_orphan_file_is_refused_before_the_board_is_used() {
    let folder = folder("damaged");
    let mut board = RomBoard::new(0x410, 64);
    let path = save(&mut board, &folder).unwrap().path;
    let used = board.received.len();
    let good = fs::read(&path).unwrap();
    for bad in [&good[..good.len() - 1], &[][..], &[0; 65536][..]] {
        fs::write(&path, bad).unwrap();
        let error = files::check(&mut board, &path, &mut |_| {})
            .unwrap_err()
            .to_string();
        assert!(error.contains("damaged"), "{error}");
    }
    fs::write(&path, &good).unwrap();
    fs::remove_file(folder.join("original.bin.sha256")).unwrap();
    assert!(files::check(&mut board, &path, &mut |_| {}).is_err());
    assert_eq!(board.received.len(), used);
}

#[test]
fn check_refuses_a_board_of_another_size() {
    let folder = folder("other-size");
    let path = save(&mut RomBoard::new(0x410, 64), &folder).unwrap().path;
    let error = files::check(&mut RomBoard::new(0x410, 128), &path, &mut |_| {}).unwrap_err();
    assert!(error.to_string().contains("65536 bytes"), "{error}");
}

#[test]
fn a_bootloader_without_read_is_refused() {
    let mut board = RomBoard::new(0x410, 128);
    // Reply bytes: wake ACK, then ACK, N, version, 00, 01, 02, 11. Changes 11 into 10.
    board.fault = Fault::FlipOut(7, 0x01);
    assert!(rom::start(&mut board).is_ok());
    assert!(rom::identify(&mut board)
        .unwrap_err()
        .to_string()
        .contains("four read commands"));
}

/// Our own image talks all the time in normal mode, and its text can even contain the ACK byte.
#[test]
fn a_board_that_talks_in_normal_mode_is_explained() {
    for text in [&b"\0\0\0arm=ready"[..], b"xyz", b"yz"] {
        let mut board = RomBoard::new(0x410, 128);
        board.normal_mode = true;
        board.talk = text.to_vec();
        refused(board, "talks", "BOOT step");
    }
}

/// After our image is on the board, a new `save` must not make a false original.
#[test]
fn our_own_image_is_never_saved_as_the_original() {
    let mut board = RomBoard::new(0x410, 128);
    board.flash[5000..5010].copy_from_slice(b"DRONEQUAD:");
    let folder = folder("ours");
    let error = save(&mut board, &folder).unwrap_err().to_string();
    assert!(error.contains("our own program"), "{error}");
    assert_eq!(count(&folder), 0);
    assert!(files::save(&mut board, &folder, "ours", &mut |_| {}).is_ok());
}

/// A git worktree is deleted with its ignored files, without a question.
#[test]
fn nothing_is_saved_in_a_temporary_copy_of_the_project() {
    let root = folder("worktree");
    let saved = root.join("software/saved");
    fs::create_dir_all(&saved).unwrap();
    fs::write(root.join(".git"), "gitdir: elsewhere").unwrap();
    let error = files::lasting(&saved).unwrap_err().to_string();
    assert!(error.contains("temporary copy"), "{error}");
    fs::remove_file(root.join(".git")).unwrap();
    fs::create_dir(root.join(".git")).unwrap();
    assert!(files::lasting(&saved).is_ok());
}
