//! Local HTTP server on 127.0.0.1 (std only). Read-only unless settings mode is enabled.
use crate::{
    settings::{self, SettingsService},
    state::Source,
};
use std::{
    fs::File,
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
    ForbiddenOrigin,
    ForbiddenToken,
    NotFound,
    MethodNotAllowed,
    MethodNotAllowedPost,
    UnsupportedMediaType,
    PayloadTooLarge,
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

fn origin_matches_loopback(origin: &str, expected_port: u16) -> bool {
    if origin == format!("http://127.0.0.1:{expected_port}") {
        return true;
    }
    expected_port == 80 && origin == "http://127.0.0.1"
}

fn content_type_allowed(value: &str) -> bool {
    let mut parts = value.split(';');
    let Some(main) = parts.next() else {
        return false;
    };
    let main = main.trim().to_ascii_lowercase();
    if main != "application/json" && main != "text/plain" {
        return false;
    }
    for param in parts {
        let param = param.trim().to_ascii_lowercase();
        if param.is_empty() {
            continue;
        }
        if param != "charset=utf-8" {
            return false;
        }
    }
    true
}

fn constant_time_eq(a: &str, b: &str) -> bool {
    let a = a.as_bytes();
    let b = b.as_bytes();
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for i in 0..a.len() {
        diff |= a[i] ^ b[i];
    }
    diff == 0
}

/// One request recognised by the optional settings mode.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SettingsRequest {
    Index,
    Events,
    Post(Vec<u8>),
}

/// Strict parser for settings mode: exact loopback Host, exact Origin, per-start token,
/// checked Content-Type and a bounded body. Only `POST /api/settings` can change settings.
pub fn parse_settings_request(
    raw: &[u8],
    expected_port: u16,
    token: &str,
) -> Result<SettingsRequest, HttpError> {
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

    let mut host_value: Option<&str> = None;
    let mut origin: Option<&str> = None;
    let mut token_value: Option<&str> = None;
    let mut content_type: Option<&str> = None;
    let mut content_length: Option<&str> = None;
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
        } else if name.eq_ignore_ascii_case("origin") {
            if origin.is_some() {
                return Err(HttpError::ForbiddenOrigin);
            }
            origin = Some(value);
        } else if name.eq_ignore_ascii_case(settings::TOKEN_HEADER) {
            if token_value.is_some() {
                return Err(HttpError::ForbiddenToken);
            }
            token_value = Some(value);
        } else if name.eq_ignore_ascii_case("content-type") {
            if content_type.is_some() {
                return Err(HttpError::UnsupportedMediaType);
            }
            content_type = Some(value);
        } else if name.eq_ignore_ascii_case("content-length") {
            if content_length.is_some() {
                return Err(HttpError::BadRequest);
            }
            content_length = Some(value);
        } else if name.eq_ignore_ascii_case("transfer-encoding") {
            return Err(HttpError::BadRequest);
        }
    }

    enum Kind {
        Index,
        Events,
        PostApi,
    }
    let kind = match (method, target) {
        ("GET", "/") => Kind::Index,
        ("GET", "/events") => Kind::Events,
        ("POST", settings::API_PATH) => Kind::PostApi,
        (_, "/") | (_, "/events") => return Err(HttpError::MethodNotAllowed),
        (_, settings::API_PATH) => return Err(HttpError::MethodNotAllowedPost),
        _ => return Err(HttpError::NotFound),
    };

    let Some(host) = host_value else {
        return Err(HttpError::ForbiddenHost);
    };
    if !host_matches_loopback(host, expected_port) {
        return Err(HttpError::ForbiddenHost);
    }

    match kind {
        Kind::Index | Kind::Events => {
            if raw.len() != header_end + 4 {
                return Err(HttpError::BadRequest);
            }
            if let Some(value) = content_length {
                if value != "0" {
                    return Err(HttpError::BadRequest);
                }
            }
            Ok(match kind {
                Kind::Index => SettingsRequest::Index,
                Kind::Events => SettingsRequest::Events,
                Kind::PostApi => unreachable!(),
            })
        }
        Kind::PostApi => {
            let Some(origin) = origin else {
                return Err(HttpError::ForbiddenOrigin);
            };
            if !origin_matches_loopback(origin, expected_port) {
                return Err(HttpError::ForbiddenOrigin);
            }
            let Some(actual_token) = token_value else {
                return Err(HttpError::ForbiddenToken);
            };
            if token.is_empty() || !constant_time_eq(actual_token, token) {
                return Err(HttpError::ForbiddenToken);
            }
            let Some(content_type) = content_type else {
                return Err(HttpError::UnsupportedMediaType);
            };
            if !content_type_allowed(content_type) {
                return Err(HttpError::UnsupportedMediaType);
            }
            let Some(raw_len) = content_length else {
                return Err(HttpError::BadRequest);
            };
            if raw_len.is_empty() || !raw_len.bytes().all(|b| b.is_ascii_digit()) {
                return Err(HttpError::BadRequest);
            }
            let len = raw_len
                .parse::<usize>()
                .map_err(|_| HttpError::PayloadTooLarge)?;
            if len > settings::MAX_BODY_BYTES {
                return Err(HttpError::PayloadTooLarge);
            }
            let total = header_end
                .checked_add(4)
                .and_then(|n| n.checked_add(len))
                .ok_or(HttpError::PayloadTooLarge)?;
            if total > MAX_REQUEST_BYTES {
                return Err(HttpError::RequestTooLarge);
            }
            if raw.len() != total {
                return Err(HttpError::BadRequest);
            }
            Ok(SettingsRequest::Post(raw[header_end + 4..].to_vec()))
        }
    }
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
        HttpError::ForbiddenOrigin => (
            "403 Forbidden",
            "",
            "Forbidden: Origin must be the local page of this server\n",
        ),
        HttpError::ForbiddenToken => (
            "403 Forbidden",
            "",
            "Forbidden: missing or wrong settings token\n",
        ),
        HttpError::NotFound => ("404 Not Found", "", "Not Found\n"),
        HttpError::MethodNotAllowed => (
            "405 Method Not Allowed",
            "Allow: GET\r\n",
            "Method Not Allowed (read-only: GET only)\n",
        ),
        HttpError::MethodNotAllowedPost => (
            "405 Method Not Allowed",
            "Allow: POST\r\n",
            "Method Not Allowed (POST only for this path)\n",
        ),
        HttpError::UnsupportedMediaType => (
            "415 Unsupported Media Type",
            "",
            "Unsupported Media Type: use application/json or text/plain\n",
        ),
        HttpError::PayloadTooLarge => (
            "413 Payload Too Large",
            "",
            "Payload Too Large: request body is too large\n",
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

fn render_index(settings_token: Option<&str>) -> Vec<u8> {
    let nonce = generate_nonce();
    let (mode, token) = match settings_token {
        Some(token) => ("on", token),
        None => ("off", ""),
    };
    let body = INDEX_HTML
        .replace(NONCE_PLACEHOLDER, &nonce)
        .replace("__SETTINGS_MODE__", mode)
        .replace("__SETTINGS_TOKEN__", token);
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

fn index_response() -> Vec<u8> {
    render_index(None)
}

fn read_secret() -> io::Result<String> {
    let mut bytes = [0u8; 32];
    let mut file = File::open("/dev/urandom")?;
    file.read_exact(&mut bytes)?;
    let mut out = String::with_capacity(64);
    for byte in bytes {
        out.push_str(&format!("{byte:02x}"));
    }
    Ok(out)
}

fn status_reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        413 => "Payload Too Large",
        415 => "Unsupported Media Type",
        431 => "Request Header Fields Too Large",
        500 => "Internal Server Error",
        503 => "Service Unavailable",
        _ => "OK",
    }
}

fn json_response(status: u16, body: &str) -> Vec<u8> {
    format!(
        "HTTP/1.1 {status} {}\r\n\
         Content-Type: application/json; charset=utf-8\r\n\
         Content-Length: {}\r\n\
         {}\
         Connection: close\r\n\r\n\
         {body}",
        status_reason(status),
        body.len(),
        security_headers(None)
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
    settings_token: Option<String>,
}

impl ServerHandle {
    pub fn addr(&self) -> SocketAddr {
        self.addr
    }

    /// Per-start secret embedded in the settings page when settings mode is on.
    pub fn settings_token(&self) -> Option<&str> {
        self.settings_token.as_deref()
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

struct SettingsContext {
    token: String,
    service: SettingsService,
}

/// Binds strictly on `127.0.0.1:<port>` and runs the read-only server loop in one background thread.
pub fn spawn<S: Source + Send + 'static>(
    port: u16,
    source: S,
    interval: Duration,
) -> io::Result<ServerHandle> {
    spawn_inner(port, source, interval, None, None)
}

/// Same as [`spawn`], with the optional settings editor enabled on one POST route.
pub fn spawn_with_settings<S: Source + Send + 'static>(
    port: u16,
    source: S,
    interval: Duration,
    service: SettingsService,
) -> io::Result<ServerHandle> {
    let token = read_secret()?;
    let context = SettingsContext {
        token: token.clone(),
        service,
    };
    spawn_inner(port, source, interval, Some(context), Some(token))
}

fn spawn_inner<S: Source + Send + 'static>(
    port: u16,
    source: S,
    interval: Duration,
    settings: Option<SettingsContext>,
    token: Option<String>,
) -> io::Result<ServerHandle> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
    let addr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    let stop = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::clone(&stop);
    let join = thread::Builder::new()
        .name("ui-http".into())
        .spawn(move || {
            serve_loop(
                listener,
                addr.port(),
                source,
                interval,
                &stop_flag,
                settings,
            )
        })?;
    Ok(ServerHandle {
        addr,
        stop,
        join: Some(join),
        settings_token: token,
    })
}

/// Binds strictly on `127.0.0.1:<port>`, calls `on_ready(addr)`, and serves read-only until `stop` is set.
pub fn run_blocking<S: Source>(
    port: u16,
    source: S,
    interval: Duration,
    stop: &AtomicBool,
    on_ready: impl FnOnce(SocketAddr),
) -> io::Result<()> {
    run_inner(port, source, interval, stop, on_ready, None)
}

/// Same as [`run_blocking`], with the optional settings editor enabled on one POST route.
pub fn run_blocking_with_settings<S: Source>(
    port: u16,
    source: S,
    interval: Duration,
    stop: &AtomicBool,
    on_ready: impl FnOnce(SocketAddr),
    service: SettingsService,
) -> io::Result<()> {
    let token = read_secret()?;
    let context = SettingsContext { token, service };
    run_inner(port, source, interval, stop, on_ready, Some(context))
}

fn run_inner<S: Source>(
    port: u16,
    source: S,
    interval: Duration,
    stop: &AtomicBool,
    on_ready: impl FnOnce(SocketAddr),
    settings: Option<SettingsContext>,
) -> io::Result<()> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
    let addr = listener.local_addr()?;
    listener.set_nonblocking(true)?;
    on_ready(addr);
    serve_loop(listener, addr.port(), source, interval, stop, settings);
    Ok(())
}

struct PendingSettings {
    stream: TcpStream,
    job: settings::SettingsJob,
}

/// In settings mode, wait for the announced body length before parsing a POST.
fn settings_request_ready(buf: &[u8]) -> bool {
    let Some(header_end) = find_header_end(buf) else {
        return false;
    };
    if buf.len() > MAX_REQUEST_BYTES {
        return true;
    }
    let Ok(head) = std::str::from_utf8(&buf[..header_end]) else {
        return true;
    };
    let mut content_length: Option<usize> = None;
    for line in head.split("\r\n").skip(1) {
        if let Some((name, value)) = line.split_once(':') {
            if name.eq_ignore_ascii_case("content-length") {
                if content_length.is_some() {
                    return true;
                }
                let value = value.trim();
                if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) {
                    return true;
                }
                content_length = value.parse::<usize>().ok();
            }
        }
    }
    match content_length {
        Some(len) => match header_end.checked_add(4).and_then(|n| n.checked_add(len)) {
            Some(total) if total > MAX_REQUEST_BYTES => true,
            Some(total) if buf.len() >= total => true,
            Some(_) => false,
            None => true,
        },
        None => true,
    }
}

fn too_many_streams_response() -> Vec<u8> {
    let body = "Too many open streams\n";
    format!(
        "HTTP/1.1 503 Service Unavailable\r\n\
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

fn serve_loop<S: Source>(
    listener: TcpListener,
    port: u16,
    mut source: S,
    interval: Duration,
    stop: &AtomicBool,
    settings: Option<SettingsContext>,
) {
    let mut pending: Vec<PendingConn> = Vec::new();
    let mut active: Vec<OutgoingConn> = Vec::new();
    let mut settings_pending: Vec<PendingSettings> = Vec::new();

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
                        let ready = if settings.is_some() {
                            settings_request_ready(&pending[i].buf)
                        } else {
                            find_header_end(&pending[i].buf).is_some()
                        };
                        if pending[i].buf.len() > MAX_REQUEST_BYTES || ready {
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
            if let Some(ctx) = settings.as_ref() {
                match parse_settings_request(&conn.buf, port, &ctx.token) {
                    Ok(SettingsRequest::Index) => {
                        active.push(OutgoingConn {
                            stream: conn.stream,
                            queue: render_index(Some(&ctx.token)),
                            offset: 0,
                            keep_alive: false,
                        });
                    }
                    Ok(SettingsRequest::Events) if sse_count < MAX_SSE_CLIENTS => {
                        let mut queue = sse_headers();
                        queue.extend_from_slice(&latest_frame);
                        active.push(OutgoingConn {
                            stream: conn.stream,
                            queue,
                            offset: 0,
                            keep_alive: true,
                        });
                    }
                    Ok(SettingsRequest::Events) => {
                        active.push(OutgoingConn {
                            stream: conn.stream,
                            queue: too_many_streams_response(),
                            offset: 0,
                            keep_alive: false,
                        });
                    }
                    Ok(SettingsRequest::Post(body)) => match settings::parse_action(&body) {
                        Err(reason) => {
                            active.push(OutgoingConn {
                                stream: conn.stream,
                                queue: json_response(400, &settings::error_json(&reason)),
                                offset: 0,
                                keep_alive: false,
                            });
                        }
                        Ok(action) => match ctx.service.start(action) {
                            Ok(job) => {
                                settings_pending.push(PendingSettings {
                                    stream: conn.stream,
                                    job,
                                });
                            }
                            Err(reply) => {
                                active.push(OutgoingConn {
                                    stream: conn.stream,
                                    queue: json_response(reply.status, &reply.body()),
                                    offset: 0,
                                    keep_alive: false,
                                });
                            }
                        },
                    },
                    Err(err) => {
                        active.push(OutgoingConn {
                            stream: conn.stream,
                            queue: error_response(err),
                            offset: 0,
                            keep_alive: false,
                        });
                    }
                }
            } else {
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
                        active.push(OutgoingConn {
                            stream: conn.stream,
                            queue: too_many_streams_response(),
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
        }

        // 2b. Collect finished settings replies without ever blocking the live stream.
        if !settings_pending.is_empty() {
            let now = Instant::now();
            let mut i = 0;
            while i < settings_pending.len() {
                if let Some(reply) = settings_pending[i].job.poll(now) {
                    let item = settings_pending.swap_remove(i);
                    active.push(OutgoingConn {
                        stream: item.stream,
                        queue: json_response(reply.status, &reply.body()),
                        offset: 0,
                        keep_alive: false,
                    });
                } else {
                    i += 1;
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
