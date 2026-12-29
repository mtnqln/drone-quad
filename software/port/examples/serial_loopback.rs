//! Simulated byte-stream loopback example for `port::transport::SerialLink`.
//!
//! Reads COBS-framed `port` bytes from stdin (for example piped from `uno_q_sender.py`),
//! steps `SerialLink`, emits any COBS-framed replies (capabilities and drone state) to stdout,
//! and prints a short summary to stderr. Never opens a serial port.

use std::io::{self, Read, Write};

use controle::{guard::Mode, Sortie};
use port::transport::SerialLink;

fn main() -> io::Result<()> {
    let mut input = Vec::new();
    io::stdin().read_to_end(&mut input)?;

    let mut link = SerialLink::new();
    let mut out = io::stdout().lock();
    let mut t = 0u64;
    let mut assist_seen = 0u32;

    // Feed 1 byte per simulated 125 us tick to emulate a serial byte stream.
    for &b in &input {
        link.push_rx(t, &[b]);
        if link.step(t).is_some() {
            assist_seen += 1;
        }
        if let Some(reply) = link.port_mut().reponse() {
            link.queue_tx(&reply);
            drain_tx(&mut link, &mut out)?;
        }
        t += 125;
    }
    // Drain any remaining bytes staged in the last decoded frame.
    for _ in 0..8 {
        if link.step(t).is_some() {
            assist_seen += 1;
        }
        if let Some(reply) = link.port_mut().reponse() {
            link.queue_tx(&reply);
            drain_tx(&mut link, &mut out)?;
        }
        t += 125;
    }

    // Emit one simulated idle state frame so the Linux side can verify RX decoding too.
    let idle = Sortie {
        mode: Mode::Idle,
        assisted: false,
        angles: [0.0; 3],
        gyro: [0.0; 3],
        moteurs: [0.0; 4],
        regime_suivi: false,
    };
    if let Some(state) = link.port().etat(&idle) {
        link.queue_tx(&state);
        drain_tx(&mut link, &mut out)?;
    }
    out.flush()?;

    let stats = link.stats();
    eprintln!(
        "rx_frames={} bad_framing={} overflow={} refus={} last={:?} assist_ticks={}",
        stats.rx_frames,
        stats.rx_bad_framing,
        stats.rx_overflow,
        link.port().refus(),
        link.port().derniere(),
        assist_seen,
    );
    Ok(())
}

fn drain_tx(link: &mut SerialLink, out: &mut impl Write) -> io::Result<()> {
    let mut buf = [0u8; 16];
    while link.tx_pending() {
        let n = link.poll_tx(&mut buf);
        out.write_all(&buf[..n])?;
    }
    Ok(())
}
