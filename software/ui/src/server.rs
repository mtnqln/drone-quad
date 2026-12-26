//! Local read-only HTTP server on 127.0.0.1 (std only).
use crate::state::Source;
use std::{
    io::{self, ErrorKind, Read, Write},
    net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream},
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

pub const MAX_REQUEST_BYTES: usize = 4096;
pub const STREAM_INTERVAL: Duration = Duration::from_millis(50);

const MAX_PENDING_CONNS: usize = 16;
const MAX_SSE_CLIENTS: usize = 16;
const MAX_CLIENT_QUEUE: usize = 64 * 1024;
const REQUEST_TIMEOUT: Duration = Duration::from_secs(2);
const POLL_SLEEP: Duration = Duration::from_millis(5);

const INDEX_HTML: &str = include_str!("index.html");
const NONCE_PLACEHOLDER: &str = "__CSP_NONCE__";

static NONCE_COUNTER: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    Index,
    Events,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HttpError {
    BadRequest,
    ForbiddenHost,
    NotFound,
    MethodNotAllowed,
    RequestTooLarge,
}

pub fn page_html() -> &'static str {
    INDEX_HTML
}

/// Strictly validates a raw HTTP request buffer. Never panics on any input.
pub fn parse_request(raw: &[u8], expected_port: u16) -> Result<Route, HttpError> {
    if raw.len() > MAX_REQUEST_BYTES {
        return Err(HttpError::RequestTooLarge);
    }
    let header_end = find_header_end(raw).ok_or(HttpError::BadRequest)?;
    let head = std::str::from_utf8(&raw[..header_end]).map_err(|_| HttpError::BadRequest)?;
    if head.bytes().any(|b| b == 0) {
        return Err(HttpError::BadRequest);
    }

    let mut lines = head.split("\r\n");
    let req_line = lines.next().ok_or(HttpError::BadRequest)?;
    let mut parts = req_line.split(' ');
    let method = parts.next().ok_or(HttpError::BadRequest)?;
    let target = parts.next().ok_or(HttpError::BadRequest)?;
    let version = parts.next().ok_or(HttpError::BadRequest)?;
    if parts.next().is_some()
        || method.is_empty()
        || target.is_empty()
        || !matches!(version, "HTTP/1.1" | "HTTP/1.0")
        || !method.bytes().all(is_token_byte)
    {
        return Err(HttpError::BadRequest);
    }

    if method != "GET" {
        return Err(HttpError::MethodNotAllowed);
    }
    if raw.len() > header_end + 4 {
        return Err(HttpError::BadRequest);
    }

    let mut host_value: Option<&str> = None;
    for line in lines {
        if line.is_empty() {
            return Err(HttpError::BadRequest);
        }
        let (name, value) = line.split_once(':').ok_or(HttpError::BadRequest)?;
        if name.is_empty() || !name.bytes().all(is_token_byte) {
            return Err(HttpError::BadRequest);
        }
        let value = value.trim_matches(|c| c == ' ' || c == '\t');
        if name.eq_ignore_ascii_case("host") {
            if host_value.is_some() {
                return Err(HttpError::ForbiddenHost);
            }
            host_value = Some(value);
        } else if name.eq_ignore_ascii_case("content-length") {
            if value != "0" {
                return Err(HttpError::BadRequest);
            }
        } else if name.eq_ignore_ascii_case("transfer-encoding") {
            return Err(HttpError::BadRequest);
        }
    }

    let Some(host) = host_value else {
        return Err(HttpError::ForbiddenHost);
    };
    if !host_matches_loopback(host, expected_port) {
        return Err(HttpError::ForbiddenHost);
    }

    match target {
        "/" => Ok(Route::Index),
        "/events" => Ok(Route::Events),
        _ => Err(HttpError::NotFound),
    }
}

fn find_header_end(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

fn is_token_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric()
        || matches!(
            b,
            b'!' | b'#'
                | b'$'
                | b'%'
                | b'&'
                | b'\''
                | b'*'
                | b'+'
                | b'-'
                | b'.'
                | b'^'
                | b'_'
                | b'`'
                | b'|'
                | b'~'
        )
}

fn host_matches_loopback(host: &str, expected_port: u16) -> bool {
    if expected_port == 80 && host == "127.0.0.1" {
        return true;
    }
    let Some((ip, port_str)) = host.split_once(':') else {
        return false;
    };
    ip == "127.0.0.1" && port_str.parse::<u16>().ok() == Some(expected_port)
}

fn generate_nonce() -> String {
    let count = NONCE_COUNTER.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let hi = (nanos >> 64) as u64 ^ count.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let lo = (nanos as u64)
        .wrapping_mul(0xBF58_476D_1CE4_E5B9)
        .rotate_left(27)
        ^ count.wrapping_mul(0x94D0_49BB_1331_11EB);
    format!("{hi:016x}{lo:016x}")
}

fn security_headers(nonce: Option<&str>) -> String {
    let csp = match nonce {
        Some(n) => format!(
            "default-src 'none'; script-src 'nonce-{n}'; style-src 'nonce-{n}'; connect-src 'self'; img-src 'none'; font-src 'none'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
        ),
        None => String::from(
            "default-src 'none'; connect-src 'self'; img-src 'none'; font-src 'none'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
        ),
    };
    format!(
        "Content-Security-Policy: {csp}\r\n\
         X-Content-Type-Options: nosniff\r\n\
         X-Frame-Options: DENY\r\n\
         Referrer-Policy: no-referrer\r\n\
         Cache-Control: no-store\r\n"
    )
}

fn error_response(err: HttpError) -> Vec<u8> {
    let (status, extra, body) = match err {
        HttpError::BadRequest => ("400 Bad Request", "", "Bad Request\n"),
        HttpError::ForbiddenHost => (
            "403 Forbidden",
            "",
            "Forbidden: only Host 127.0.0.1 is allowed\n",
        ),
        HttpError::NotFound => ("404 Not Found", "", "Not Found\n"),
        HttpError::MethodNotAllowed => (
            "405 Method Not Allowed",
            "Allow: GET\r\n",
            "Method Not Allowed (read-only: GET only)\n",
        ),
        HttpError::RequestTooLarge => (
            "431 Request Header Fields Too Large",
            "",
            "Request Header Fields Too Large\n",
        ),
    };
    format!(
        "HTTP/1.1 {status}\r\n\
         {extra}\
         Content-Type: text/plain; charset=utf-8\r\n\
         Content-Length: {}\r\n\
         {}\
         Connection: close\r\n\r\n\
         {body}",
        body.len(),
        security_headers(None)
    )
    .into_bytes()
}

fn index_response() -> Vec<u8> {
    let nonce = generate_nonce();
    let body = INDEX_HTML.replace(NONCE_PLACEHOLDER, &nonce);
    let headers = security_headers(Some(&nonce));
    format!(
        "HTTP/1.1 200 OK\r\n\
         Content-Type: text/html; charset=utf-8\r\n\
         Content-Length: {}\r\n\
         {headers}\
         Connection: close\r\n\r\n\
         {body}",
        body.len()
    )
    .into_bytes()
}

fn sse_headers() -> Vec<u8> {
    format!(
        "HTTP/1.1 200 OK\r\n\
         Content-Type: text/event-stream; charset=utf-8\r\n\
         {}\
         Connection: keep-alive\r\n\r\n\
         retry: 1000\n\n",
        security_headers(None)
    )
    .into_bytes()
}

fn sse_frame(seq: u64, json: &str) -> Vec<u8> {
    format!("id: {seq}\ndata: {json}\n\n").into_bytes()
}

struct PendingConn {
    stream: TcpStream,
    buf: Vec<u8>,
    deadline: Instant,
}

struct OutgoingConn {
    stream: TcpStream,
    queue: Vec<u8>,
    offset: usize,
    keep_alive: bool,
}

impl OutgoingConn {
    fn enqueue(&mut self, bytes: &[u8]) -> bool {
        if self.queue.len().saturating_sub(self.offset) + bytes.len() > MAX_CLIENT_QUEUE {
            return false;
        }
        if self.offset > 0 && self.offset == self.queue.len() {
            self.queue.clear();
            self.offset = 0;
        }
        self.queue.extend_from_slice(bytes);
        true
    }

    /// Flushes pending bytes. Returns `false` if the client disconnected or errored.
    fn flush(&mut self) -> bool {
        while self.offset < self.queue.len() {
            match self.stream.write(&self.queue[self.offset..]) {
                Ok(0) => return false,
                Ok(n) => self.offset += n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(_) => return false,
            }
        }
        if self.offset == self.queue.len() {
            self.queue.clear();
            self.offset = 0;
            self.keep_alive
        } else {
            true
        }
    }
}

pub struct ServerHandle {
    addr: SocketAddr,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

impl ServerHandle {
    pub fn addr(&self) -> SocketAddr {
        self.addr
    }

    pub fn stop(mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

impl Drop for ServerHandle {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

/// Binds strictly on `127.0.0.1:<port>` and runs the server loop in one background thread.
pub fn spawn<S: Source + Send + 'static>(
    port: u16,
    source: S,
    interval: Duration,
) -> io::Result<ServerHandle> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
    let addr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    let stop = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::clone(&stop);
    let join = thread::Builder::new()
        .name("ui-http".into())
        .spawn(move || serve_loop(listener, addr.port(), source, interval, &stop_flag))?;
    Ok(ServerHandle {
        addr,
        stop,
        join: Some(join),
    })
}

/// Binds strictly on `127.0.0.1:<port>`, calls `on_ready(addr)`, and serves until `stop` is set.
pub fn run_blocking<S: Source>(
    port: u16,
    source: S,
    interval: Duration,
    stop: &AtomicBool,
    on_ready: impl FnOnce(SocketAddr),
) -> io::Result<()> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
    let addr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    on_ready(addr);
    serve_loop(listener, addr.port(), source, interval, stop);
    Ok(())
}

fn serve_loop<S: Source>(
    listener: TcpListener,
    port: u16,
    mut source: S,
    interval: Duration,
    stop: &AtomicBool,
) {
    let mut pending: Vec<PendingConn> = Vec::new();
    let mut active: Vec<OutgoingConn> = Vec::new();

    let mut latest = source.next();
    let mut latest_frame = sse_frame(latest.seq, &latest.to_json());
    let mut next_tick = Instant::now() + interval;

    while !stop.load(Ordering::Relaxed) {
        // 1. Accept new connections on 127.0.0.1 only.
        while pending.len() < MAX_PENDING_CONNS {
            match listener.accept() {
                Ok((stream, _peer)) => {
                    if stream.set_nonblocking(true).is_ok() {
                        pending.push(PendingConn {
                            stream,
                            buf: Vec::with_capacity(512),
                            deadline: Instant::now() + REQUEST_TIMEOUT,
                        });
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        // 2. Read pending HTTP requests with strict size & timeout caps.
        let now = Instant::now();
        let mut i = 0;
        while i < pending.len() {
            let mut chunk = [0u8; 1024];
            let mut done = false;
            let mut drop_conn = false;

            loop {
                match pending[i].stream.read(&mut chunk) {
                    Ok(0) => {
                        done = true;
                        break;
                    }
                    Ok(n) => {
                        pending[i].buf.extend_from_slice(&chunk[..n]);
                        if pending[i].buf.len() > MAX_REQUEST_BYTES
                            || find_header_end(&pending[i].buf).is_some()
                        {
                            done = true;
                            break;
                        }
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => {
                        drop_conn = true;
                        break;
                    }
                }
            }

            if drop_conn || (!done && now >= pending[i].deadline) {
                pending.swap_remove(i);
                continue;
            }
            if !done {
                i += 1;
                continue;
            }

            let conn = pending.swap_remove(i);
            if conn.buf.is_empty() {
                continue;
            }

            let sse_count = active.iter().filter(|c| c.keep_alive).count();
            match parse_request(&conn.buf, port) {
                Ok(Route::Index) => {
                    active.push(OutgoingConn {
                        stream: conn.stream,
                        queue: index_response(),
                        offset: 0,
                        keep_alive: false,
                    });
                }
                Ok(Route::Events) if sse_count < MAX_SSE_CLIENTS => {
                    let mut queue = sse_headers();
                    queue.extend_from_slice(&latest_frame);
                    active.push(OutgoingConn {
                        stream: conn.stream,
                        queue,
                        offset: 0,
                        keep_alive: true,
                    });
                }
                Ok(Route::Events) => {
                    let body = "Too many open streams\n";
                    let resp = format!(
                        "HTTP/1.1 503 Service Unavailable\r\n\
                         Content-Type: text/plain; charset=utf-8\r\n\
                         Content-Length: {}\r\n\
                         {}\
                         Connection: close\r\n\r\n\
                         {body}",
                        body.len(),
                        security_headers(None)
                    )
                    .into_bytes();
                    active.push(OutgoingConn {
                        stream: conn.stream,
                        queue: resp,
                        offset: 0,
                        keep_alive: false,
                    });
                }
                Err(err) => {
                    active.push(OutgoingConn {
                        stream: conn.stream,
                        queue: error_response(err),
                        offset: 0,
                        keep_alive: false,
                    });
                }
            }
        }

        // 3. Produce next state snapshot at the configured cadence (~20 Hz).
        let now = Instant::now();
        if now >= next_tick {
            latest = source.next();
            latest_frame = sse_frame(latest.seq, &latest.to_json());
            next_tick = now + interval;
            active.retain_mut(|client| !client.keep_alive || client.enqueue(&latest_frame));
        }

        // 4. Flush outgoing responses and SSE frames.
        active.retain_mut(OutgoingConn::flush);

        let until_tick = next_tick.saturating_duration_since(Instant::now());
        thread::sleep(until_tick.min(POLL_SLEEP));
    }
}
