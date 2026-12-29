//! Generic, `no_std` COBS byte-stream framing and bounded serial transport for [`Port`].
//!
//! Each [`Trame`] (13..=45 bytes) is encoded with COBS and terminated by a `0x00` delimiter
//! (at most [`MAX_WIRE`] = 47 bytes on the wire). Because `0x00` never appears inside an encoded
//! body, a single delimiter unambiguously terminates any corrupted or truncated run and allows
//! immediate resynchronization on the next frame.
//!
//! The transport validates COBS and [`Port`] frame framing/CRC before queueing, records each
//! frame's arrival timestamp so delayed frames cannot receive a fresh TTL, finishes draining
//! the active frame before switching (preventing starvation under back-to-back traffic), and
//! buffers distinct waiting commands while coalescing consecutive waiting assist frames.
//! It delegates all command decoding and authority to [`Port`], which can never arm the drone
//! or command motors.

use controle::guard::Request;

use crate::{Port, Trame};

/// Maximum raw [`Trame`] length in bytes (13 header/CRC + 32 payload).
pub const MAX_RAW: usize = 45;
/// Maximum COBS-encoded length for `MAX_RAW` bytes (1 overhead byte since `MAX_RAW < 254`).
pub const MAX_ENCODED: usize = MAX_RAW + 1;
/// Maximum wire frame length including the trailing `0x00` delimiter.
pub const MAX_WIRE: usize = MAX_ENCODED + 1;
/// Unambiguous wire frame delimiter.
pub const DELIMITER: u8 = 0x00;
/// Number of complete decoded frames buffered while [`Port`] drains the active frame.
pub const RX_QUEUE_CAP: usize = 4;

const KIND_ASSIST: u8 = 1;
const KIND_REMOVE: u8 = 2;

/// Encodes `input` (`1..=MAX_RAW` bytes) using COBS plus a trailing [`DELIMITER`] into `out`.
///
/// Returns the total wire length (`input.len() + 2`), or `None` if `input` is empty,
/// exceeds [`MAX_RAW`], or `out` is smaller than `input.len() + 2`.
pub fn cobs_encode(input: &[u8], out: &mut [u8]) -> Option<usize> {
    if input.is_empty() || input.len() > MAX_RAW || out.len() < input.len() + 2 {
        return None;
    }
    let mut code_idx = 0usize;
    let mut write_idx = 1usize;
    let mut code: u8 = 1;
    for &b in input {
        if b == DELIMITER {
            out[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            code = 1;
        } else {
            out[write_idx] = b;
            write_idx += 1;
            code += 1;
        }
    }
    out[code_idx] = code;
    out[write_idx] = DELIMITER;
    Some(write_idx + 1)
}

/// Decodes a single COBS frame (without the trailing [`DELIMITER`]) into `out`.
///
/// Returns the decoded byte count, or `None` if `encoded` is empty, exceeds [`MAX_ENCODED`],
/// contains [`DELIMITER`], has an out-of-bounds code byte, decodes to 0 bytes, or exceeds `out`.
pub fn cobs_decode(encoded: &[u8], out: &mut [u8]) -> Option<usize> {
    if encoded.is_empty() || encoded.len() > MAX_ENCODED {
        return None;
    }
    let mut read_idx = 0usize;
    let mut write_idx = 0usize;
    while read_idx < encoded.len() {
        let code = encoded[read_idx];
        if code == 0 {
            return None;
        }
        read_idx += 1;
        let count = usize::from(code - 1);
        if read_idx + count > encoded.len() {
            return None;
        }
        for _ in 0..count {
            let b = encoded[read_idx];
            if b == DELIMITER || write_idx >= out.len() {
                return None;
            }
            out[write_idx] = b;
            read_idx += 1;
            write_idx += 1;
        }
        if code < 0xFF && read_idx < encoded.len() {
            if write_idx >= out.len() {
                return None;
            }
            out[write_idx] = DELIMITER;
            write_idx += 1;
        }
    }
    (write_idx > 0).then_some(write_idx)
}

/// Counters for the byte-stream transport layer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Complete valid COBS+Port frames decoded and queued for [`Port`].
    pub rx_frames: u32,
    /// Wire frames rejected by COBS decoding or Port sync/length/CRC checks.
    pub rx_bad_framing: u32,
    /// Runs of non-delimiter bytes exceeding [`MAX_ENCODED`].
    pub rx_overflow: u32,
    /// Hardware UART line errors reported via [`SerialLink::on_line_error`].
    pub rx_line_errors: u32,
    /// Queued frames coalesced or evicted when the receive queue was full.
    pub rx_replaced: u32,
    /// Staged frames discarded because their age exceeded the port validity limit before draining.
    pub rx_expired: u32,
    /// Outgoing wire frames queued via [`SerialLink::queue_tx`].
    pub tx_frames: u32,
    /// Outgoing frames dropped because the previous TX frame was still draining.
    pub tx_dropped: u32,
}

#[derive(Clone, Copy)]
struct StagedFrame {
    buf: [u8; MAX_RAW],
    len: usize,
    arrival_us: u64,
}

impl StagedFrame {
    const EMPTY: Self = Self {
        buf: [0; MAX_RAW],
        len: 0,
        arrival_us: 0,
    };

    const fn kind(&self) -> u8 {
        self.buf[3]
    }

    const fn is_remove(&self) -> bool {
        self.kind() == KIND_REMOVE && self.len == 13
    }
}

/// Generic, bounded, `no_std` serial transport wrapping [`Port`].
pub struct SerialLink {
    port: Port,
    rx_wire: [u8; MAX_ENCODED],
    rx_len: usize,
    rx_start_us: u64,
    rx_discard_until_delim: bool,
    active: StagedFrame,
    active_pos: usize,
    queue: [StagedFrame; RX_QUEUE_CAP],
    q_head: usize,
    q_len: usize,
    tx_wire: [u8; MAX_WIRE],
    tx_len: usize,
    tx_pos: usize,
    stats: LinkStats,
}

impl Default for SerialLink {
    fn default() -> Self {
        Self::new()
    }
}

impl SerialLink {
    /// Creates an idle serial link with an empty [`Port`].
    pub const fn new() -> Self {
        Self {
            port: Port {
                b: [0; 11],
                data: [0; crate::MAX],
                n: 0,
                c: 0,
                bas: 0,
                debut: 0,
                dernier: None,
                recu: 0,
                type_accepte: 0,
                erreur: 0,
                total: 0,
                active: None,
                version: None,
            },
            rx_wire: [0; MAX_ENCODED],
            rx_len: 0,
            rx_start_us: 0,
            rx_discard_until_delim: false,
            active: StagedFrame::EMPTY,
            active_pos: 0,
            queue: [StagedFrame::EMPTY; RX_QUEUE_CAP],
            q_head: 0,
            q_len: 0,
            tx_wire: [0; MAX_WIRE],
            tx_len: 0,
            tx_pos: 0,
            stats: LinkStats {
                rx_frames: 0,
                rx_bad_framing: 0,
                rx_overflow: 0,
                rx_line_errors: 0,
                rx_replaced: 0,
                rx_expired: 0,
                tx_frames: 0,
                tx_dropped: 0,
            },
        }
    }

    /// Returns the transport counters.
    pub const fn stats(&self) -> LinkStats {
        self.stats
    }

    /// Borrows the underlying [`Port`].
    pub const fn port(&self) -> &Port {
        &self.port
    }

    /// Mutably borrows the underlying [`Port`] (for [`Port::reponse`] or [`Port::etat`]).
    pub fn port_mut(&mut self) -> &mut Port {
        &mut self.port
    }

    /// Feeds raw bytes received from the UART (ISR, DMA, or polling) at time `t` (µs).
    ///
    /// The arrival timestamp of the first byte of each wire frame is preserved so a frame
    /// staged before [`SerialLink::step`] cannot receive a fresh TTL.
    ///
    /// **Time ordering rule:** Callers must pass timestamps such that a frame's arrival time
    /// satisfies `arrival_us <= step_t` (with standard `u64` wrapping). If `arrival_us` is
    /// ahead of `step_t`, `step_t.wrapping_sub(arrival_us)` exceeds the validity limit and the
    /// frame fails closed as expired ([`LinkStats::rx_expired`]).
    ///
    /// Empty delimiters (`0x00` with no preceding bytes) are silently ignored so senders may
    /// prepend a `0x00` sync byte before a frame.
    pub fn push_rx(&mut self, t: u64, bytes: &[u8]) {
        for &b in bytes {
            self.push_rx_byte(t, b);
        }
    }

    fn push_rx_byte(&mut self, t: u64, b: u8) {
        if b == DELIMITER {
            if self.rx_discard_until_delim {
                self.rx_discard_until_delim = false;
                self.rx_len = 0;
                return;
            }
            if self.rx_len == 0 {
                return;
            }
            let mut decoded = [0u8; MAX_RAW];
            match cobs_decode(&self.rx_wire[..self.rx_len], &mut decoded) {
                Some(n) if crate::valid_frame_format(&decoded[..n]) => {
                    let frame = StagedFrame {
                        buf: decoded,
                        len: n,
                        arrival_us: self.rx_start_us,
                    };
                    self.enqueue_frame(frame);
                    self.stats.rx_frames = self.stats.rx_frames.saturating_add(1);
                }
                _ => {
                    self.stats.rx_bad_framing = self.stats.rx_bad_framing.saturating_add(1);
                }
            }
            self.rx_len = 0;
            return;
        }

        if self.rx_discard_until_delim {
            return;
        }

        if self.rx_len == 0 {
            self.rx_start_us = t;
        }

        if self.rx_len < MAX_ENCODED {
            self.rx_wire[self.rx_len] = b;
            self.rx_len += 1;
        } else {
            self.rx_len = 0;
            self.rx_discard_until_delim = true;
            self.stats.rx_overflow = self.stats.rx_overflow.saturating_add(1);
        }
    }

    fn enqueue_frame(&mut self, frame: StagedFrame) {
        // Coalesce consecutive waiting assist frames so the freshest assist wins without
        // dropping distinct commands (such as remove or capabilities) or aborting the active frame.
        if frame.kind() == KIND_ASSIST && self.q_len > 0 {
            let tail_idx = (self.q_head + self.q_len - 1) % RX_QUEUE_CAP;
            if self.queue[tail_idx].kind() == KIND_ASSIST {
                self.queue[tail_idx] = frame;
                self.stats.rx_replaced = self.stats.rx_replaced.saturating_add(1);
                return;
            }
        }
        if self.q_len == RX_QUEUE_CAP {
            // Never evict a valid waiting remove frame when a non-remove frame can be dropped instead.
            let drop_offset = (0..self.q_len)
                .find(|&i| !self.queue[(self.q_head + i) % RX_QUEUE_CAP].is_remove())
                .unwrap_or(0);
            for i in drop_offset..self.q_len - 1 {
                let dst = (self.q_head + i) % RX_QUEUE_CAP;
                let src = (self.q_head + i + 1) % RX_QUEUE_CAP;
                self.queue[dst] = self.queue[src];
            }
            self.q_len -= 1;
            self.stats.rx_replaced = self.stats.rx_replaced.saturating_add(1);
        }
        let idx = (self.q_head + self.q_len) % RX_QUEUE_CAP;
        self.queue[idx] = frame;
        self.q_len += 1;
    }

    /// Signals a UART hardware error (framing, parity, overrun, or break).
    ///
    /// When mid-frame, discards the partial wire frame until the next [`DELIMITER`] so broken
    /// bytes cannot be merged with the next frame. When idle, records the error without
    /// discarding the next clean frame.
    pub fn on_line_error(&mut self) {
        self.stats.rx_line_errors = self.stats.rx_line_errors.saturating_add(1);
        if self.rx_len > 0 {
            self.rx_len = 0;
            self.rx_discard_until_delim = true;
        }
    }

    /// Runs one control-loop tick at time `t` (µs).
    ///
    /// Requires `t >= arrival_us` (with `u64` wrapping) for every frame staged via
    /// [`SerialLink::push_rx`]; a frame timestamped ahead of `t` fails closed as expired.
    ///
    /// Feeds up to [`crate::BUDGET`] bytes of the active decoded frame into [`Port::pas`] and
    /// returns the active assistance [`Request`], if any. Never arms or commands motors.
    pub fn step(&mut self, t: u64) -> Option<Request> {
        if self.active_pos < self.active.len
            && t.wrapping_sub(self.active.arrival_us) > crate::FRAME_TTL_LIMIT_US
        {
            self.port.fin();
            self.active_pos = 0;
            self.active.len = 0;
            self.stats.rx_expired = self.stats.rx_expired.saturating_add(1);
        }

        while self.active_pos >= self.active.len && self.q_len > 0 {
            let next = self.queue[self.q_head];
            self.q_head = (self.q_head + 1) % RX_QUEUE_CAP;
            self.q_len -= 1;
            if t.wrapping_sub(next.arrival_us) > crate::FRAME_TTL_LIMIT_US {
                self.stats.rx_expired = self.stats.rx_expired.saturating_add(1);
                continue;
            }
            self.active = next;
            self.active_pos = 0;
            break;
        }

        if self.active_pos < self.active.len {
            // Pass arrival_us on the first chunk (at most BUDGET = 8 bytes, always < min valid
            // frame length 13) so Port records the true arrival time as `debut`, and pass `t`
            // on all subsequent chunks so Port enforces the exact TTL and age at delivery time.
            let feed_t = if self.active_pos == 0 {
                self.active.arrival_us
            } else {
                t
            };
            let slice = &self.active.buf[self.active_pos..self.active.len];
            let used = self.port.pas(feed_t, slice);
            self.active_pos = (self.active_pos + used).min(self.active.len);
            if self.active_pos == self.active.len {
                self.active_pos = 0;
                self.active.len = 0;
                // Each COBS payload is one complete frame: flush any leftover Port state.
                self.port.fin();
            }
        } else {
            self.port.pas(t, &[]);
        }
        self.port.aide(t)
    }

    /// Queues an outgoing [`Trame`] as a COBS wire frame for non-blocking transmission.
    ///
    /// Returns `false` and increments [`LinkStats::tx_dropped`] if the previous TX frame has not
    /// finished draining or if encoding fails.
    pub fn queue_tx(&mut self, frame: &Trame) -> bool {
        if self.tx_pending() {
            self.stats.tx_dropped = self.stats.tx_dropped.saturating_add(1);
            return false;
        }
        let Some(n) = cobs_encode(frame.octets(), &mut self.tx_wire) else {
            self.stats.tx_dropped = self.stats.tx_dropped.saturating_add(1);
            return false;
        };
        self.tx_len = n;
        self.tx_pos = 0;
        self.stats.tx_frames = self.stats.tx_frames.saturating_add(1);
        true
    }

    /// Copies up to `out.len()` pending TX wire bytes into `out` and returns the count written.
    pub fn poll_tx(&mut self, out: &mut [u8]) -> usize {
        let avail = self.tx_len.saturating_sub(self.tx_pos);
        let n = avail.min(out.len());
        if n > 0 {
            out[..n].copy_from_slice(&self.tx_wire[self.tx_pos..self.tx_pos + n]);
            self.tx_pos += n;
            if self.tx_pos == self.tx_len {
                self.tx_pos = 0;
                self.tx_len = 0;
            }
        }
        n
    }

    /// Returns `true` while encoded TX wire bytes remain to be drained.
    pub const fn tx_pending(&self) -> bool {
        self.tx_pos < self.tx_len
    }
}
