//! Generic, `no_std` COBS byte-stream framing and bounded serial transport for [`Port`].
//!
//! Each [`Trame`] (13..=45 bytes) is encoded with COBS and terminated by a `0x00` delimiter
//! (at most [`MAX_WIRE`] = 47 bytes on the wire). Because `0x00` never appears inside an encoded
//! body, a single delimiter unambiguously terminates any corrupted or truncated run and allows
//! immediate resynchronization on the next frame.
//!
//! The transport keeps at most one decoded receive frame (newest wins) so an overloaded link
//! cannot hide command age. It delegates all command decoding and authority to [`Port`], which
//! can never arm the drone or command motors.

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
    /// Complete COBS frames decoded and staged for [`Port`].
    pub rx_frames: u32,
    /// Wire frames rejected by COBS decoding.
    pub rx_bad_framing: u32,
    /// Runs of non-delimiter bytes exceeding [`MAX_ENCODED`].
    pub rx_overflow: u32,
    /// Hardware UART line errors reported via [`SerialLink::on_line_error`].
    pub rx_line_errors: u32,
    /// Staged frames overwritten by a newer frame before draining finished.
    pub rx_replaced: u32,
    /// Outgoing wire frames queued via [`SerialLink::queue_tx`].
    pub tx_frames: u32,
    /// Outgoing frames dropped because the previous TX frame was still draining.
    pub tx_dropped: u32,
}

/// Generic, bounded, `no_std` serial transport wrapping [`Port`].
pub struct SerialLink {
    port: Port,
    rx_wire: [u8; MAX_ENCODED],
    rx_len: usize,
    rx_discard_until_delim: bool,
    pending: [u8; MAX_RAW],
    pending_len: usize,
    pending_pos: usize,
    need_fin: bool,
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
            rx_discard_until_delim: false,
            pending: [0; MAX_RAW],
            pending_len: 0,
            pending_pos: 0,
            need_fin: false,
            tx_wire: [0; MAX_WIRE],
            tx_len: 0,
            tx_pos: 0,
            stats: LinkStats {
                rx_frames: 0,
                rx_bad_framing: 0,
                rx_overflow: 0,
                rx_line_errors: 0,
                rx_replaced: 0,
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

    /// Feeds raw bytes received from the UART (ISR, DMA, or polling).
    ///
    /// Empty delimiters (`0x00` with no preceding bytes) are silently ignored so senders may
    /// prepend a `0x00` sync byte before a frame.
    pub fn push_rx(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.push_rx_byte(b);
        }
    }

    fn push_rx_byte(&mut self, b: u8) {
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
                Some(n) => {
                    if self.pending_pos < self.pending_len {
                        self.stats.rx_replaced = self.stats.rx_replaced.saturating_add(1);
                        if self.pending_pos > 0 {
                            self.need_fin = true;
                        }
                    }
                    self.pending[..n].copy_from_slice(&decoded[..n]);
                    self.pending_len = n;
                    self.pending_pos = 0;
                    self.stats.rx_frames = self.stats.rx_frames.saturating_add(1);
                }
                None => {
                    self.stats.rx_bad_framing = self.stats.rx_bad_framing.saturating_add(1);
                }
            }
            self.rx_len = 0;
            return;
        }

        if self.rx_discard_until_delim {
            return;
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

    /// Signals a UART hardware error (framing, parity, overrun, or break).
    ///
    /// Discards the in-progress wire frame until the next [`DELIMITER`] so broken bytes cannot
    /// be merged with the next frame.
    pub fn on_line_error(&mut self) {
        self.stats.rx_line_errors = self.stats.rx_line_errors.saturating_add(1);
        self.rx_len = 0;
        self.rx_discard_until_delim = true;
    }

    /// Runs one control-loop tick at time `t` (µs).
    ///
    /// Feeds up to [`crate::BUDGET`] bytes of the staged decoded frame into [`Port::pas`] and
    /// returns the active assistance [`Request`], if any. Never arms or commands motors.
    pub fn step(&mut self, t: u64) -> Option<Request> {
        if self.need_fin {
            self.port.fin();
            self.need_fin = false;
        }
        if self.pending_pos < self.pending_len {
            let slice = &self.pending[self.pending_pos..self.pending_len];
            let used = self.port.pas(t, slice);
            self.pending_pos = (self.pending_pos + used).min(self.pending_len);
            if self.pending_pos == self.pending_len {
                self.pending_pos = 0;
                self.pending_len = 0;
                // Each COBS payload is one complete frame: flush any truncated Port state.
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
