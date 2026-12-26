//! Every message that the tool can send, one by one.
mod fake;
use backup::{
    frame::{Frame, Place, MAX_BLOCKS, READS},
    sha256,
};
use fake::DANGEROUS;

fn places() -> Vec<Place> {
    (0..MAX_BLOCKS)
        .map(Place::Flash)
        .chain([Place::FlashSize, Place::Options, Place::UniqueId])
        .collect()
}

fn dangerous(bytes: &[u8]) -> bool {
    bytes
        .windows(2)
        .any(|w| w[0] == !w[1] && DANGEROUS.contains(&w[0]))
}

#[test]
fn no_message_contains_a_dangerous_command() {
    assert!(dangerous(&[0x00, 0x43, 0xBC]));
    let mut all = vec![
        Frame::wake(),
        Frame::get(),
        Frame::version(),
        Frame::id(),
        Frame::read_memory(),
    ];
    for place in places() {
        all.extend([Frame::address(place), Frame::length(place)]);
    }
    let msp = READS.iter().map(Frame::msp);
    // Even across two messages, in any order.
    let last: std::collections::BTreeSet<u8> =
        all.iter().map(|f| *f.bytes().last().unwrap()).collect();
    for frame in all.iter().cloned().chain(msp) {
        assert!(!dangerous(frame.bytes()), "{frame:02X?}");
        for &byte in &last {
            assert!(
                !dangerous(&[byte, frame.bytes()[0]]),
                "{byte:02X} then {frame:02X?}"
            );
        }
    }
}

#[test]
fn commands_are_the_four_of_an3155() {
    assert_eq!(Frame::wake().bytes(), [0x7F]);
    assert_eq!(Frame::get().bytes(), [0x00, 0xFF]);
    assert_eq!(Frame::version().bytes(), [0x01, 0xFE]);
    assert_eq!(Frame::id().bytes(), [0x02, 0xFD]);
    assert_eq!(Frame::read_memory().bytes(), [0x11, 0xEE]);
    assert_eq!(
        Frame::address(Place::Flash(1)).bytes(),
        [0x08, 0x00, 0x01, 0x00, 0x09]
    );
    assert_eq!(
        Frame::address(Place::Options).bytes(),
        [0x1F, 0xFF, 0xF8, 0x00, 0x18]
    );
    assert_eq!(Frame::length(Place::Flash(0)).bytes(), [0xFF, 0x00]);
}

#[test]
#[should_panic(expected = "outside the flash")]
fn an_address_outside_the_flash_is_impossible() {
    Frame::address(Place::Flash(MAX_BLOCKS));
}

/// Cleanflight 1.14.1, msp_protocol.h: every request that changes something, restarts, or opens a passthrough.
#[test]
fn settings_requests_only_read() {
    let writes = [
        11, 33, 35, 37, 39, 41, 43, 45, 47, 49, 51, 53, 55, 57, 60, 62, 65, 68, 72, 74, 76, 78, 81,
        83, 85, 87, 89, 91, 93, 95, 97, 181, 185, 200, 201, 202, 203, 204, 205, 206, 207, 208, 209,
        210, 211, 212, 214, 215, 217, 218, 219, 220, 221, 222, 239, 242, 243, 244, 245, 250,
    ];
    for read in &READS {
        let n = read.number();
        assert!(!writes.contains(&n), "{n} writes");
        assert_eq!(Frame::msp(read).bytes(), [b'$', b'M', b'<', 0, n, n]);
        // Alone after a lost byte, `#` opens the command line and `R` restarts the board.
        assert!(
            !Frame::msp(read).bytes().iter().any(|b| b"#R".contains(b)),
            "{n}"
        );
        assert_eq!(READS.iter().filter(|r| r.number() == n).count(), 1);
    }
}

/// FIPS 180-4 examples of NIST, plus the lengths around one block (checked with sha256sum).
#[test]
fn sha256_is_right() {
    let same = |data: &[u8], hash| assert_eq!(sha256::hex(data), hash, "{} bytes", data.len());
    same(
        b"",
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
    );
    same(
        b"abc",
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
    );
    same(
        &[b'a'; 1_000_000],
        "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
    );
    same(
        &[b'a'; 55],
        "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318",
    );
    same(
        &[b'a'; 56],
        "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a",
    );
    same(
        &[b'a'; 63],
        "7d3e74a05d7db15bce4ad9ec0658ea98e3f06eeecf16b4c6fff2da457ddc2f34",
    );
    same(
        &[b'a'; 64],
        "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb",
    );
}

#[test]
fn saved_files_are_ignored_by_git() {
    assert_eq!(include_str!("../.gitignore"), "/saved/\n");
}

#[test]
fn the_shared_reader_still_has_no_way_to_send_arbitrary_data() {
    assert_eq!(Frame::length(Place::UniqueId).bytes(), [11, 244]);
    assert_eq!(
        Frame::address(Place::UniqueId).bytes(),
        [0x1f, 0xff, 0xf7, 0xe8, 0xff]
    );
    // Adding a public constructor requires extending the exhaustive command test.
    let constructors: Vec<_> = include_str!("../src/frame.rs")
        .lines()
        .filter(|s| s.contains("pub fn") && s.contains("-> Self"))
        .map(|s| s.split('(').next().unwrap().trim())
        .collect();
    assert_eq!(
        constructors,
        [
            "pub fn wake",
            "pub fn get",
            "pub fn version",
            "pub fn id",
            "pub fn read_memory",
            "pub fn address",
            "pub fn length",
            "pub fn msp"
        ]
    );
}
