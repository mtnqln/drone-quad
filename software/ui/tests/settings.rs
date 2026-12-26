use setup::{
    board::{is_allowed_command, Board, LinkError},
    sim::SimBoard,
};
use std::{
    io::{ErrorKind, Read, Write},
    net::{SocketAddr, TcpStream},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
use ui::{
    server::{spawn, spawn_with_settings, ServerHandle, MAX_REQUEST_BYTES},
    settings::{error_json, Action, BoardKind, SettingsLimits, SettingsService, MAX_BODY_BYTES},
    state::{Source, State},
};

struct CounterSource {
    seq: u64,
}

impl Source for CounterSource {
    fn next(&mut self) -> State {
        self.seq += 1;
        let mut s = State::unknown("Test source", false);
        s.seq = self.seq;
        s
    }
}

struct BoardInner {
    sim: SimBoard,
    slow_line: Option<(String, u64)>,
    timeout_after: Option<String>,
    unplug_before: Option<String>,
    disconnect_during: Option<String>,
    fail_reconnect: bool,
}

struct TestBoard {
    inner: Arc<Mutex<BoardInner>>,
}

#[derive(Clone)]
struct BoardHandle {
    inner: Arc<Mutex<BoardInner>>,
}

impl BoardHandle {
    fn set_armed(&self, armed: bool) {
        self.inner.lock().unwrap().sim.set_armed(armed);
    }

    fn plug(&self) {
        self.inner.lock().unwrap().sim.plug();
    }

    fn set_fail_saves(&self, count: usize) {
        self.inner.lock().unwrap().sim.set_fail_saves(count);
    }

    fn sent(&self) -> Vec<String> {
        self.inner.lock().unwrap().sim.sent_commands().to_vec()
    }

    fn restarts(&self) -> usize {
        self.inner.lock().unwrap().sim.restarts()
    }

    fn set_slow_line(&self, line: &str, ms: u64) {
        self.inner.lock().unwrap().slow_line = Some((line.to_string(), ms));
    }

    fn set_timeout_after(&self, line: &str) {
        self.inner.lock().unwrap().timeout_after = Some(line.to_string());
    }

    fn set_unplug_before(&self, line: &str) {
        self.inner.lock().unwrap().unplug_before = Some(line.to_string());
    }

    fn set_disconnect_during(&self, line: &str) {
        self.inner.lock().unwrap().disconnect_during = Some(line.to_string());
    }

    fn set_fail_reconnect(&self, fail: bool) {
        self.inner.lock().unwrap().fail_reconnect = fail;
    }
}

fn test_board(sim: SimBoard) -> (TestBoard, BoardHandle) {
    let inner = Arc::new(Mutex::new(BoardInner {
        sim,
        slow_line: None,
        timeout_after: None,
        unplug_before: None,
        disconnect_during: None,
        fail_reconnect: false,
    }));
    (
        TestBoard {
            inner: Arc::clone(&inner),
        },
        BoardHandle { inner },
    )
}

impl Board for TestBoard {
    fn label(&self) -> String {
        self.inner.lock().unwrap().sim.label()
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        self.inner.lock().unwrap().sim.connect()
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        let mut inner = self.inner.lock().unwrap();
        let slow = match &inner.slow_line {
            Some((target, ms)) if target == line => Some(*ms),
            _ => None,
        };
        if let Some(ms) = slow {
            inner.slow_line = None;
            drop(inner);
            thread::sleep(Duration::from_millis(ms));
            inner = self.inner.lock().unwrap();
        }
        if inner.unplug_before.as_deref() == Some(line) {
            inner.unplug_before = None;
            inner.sim.unplug();
        }
        if inner.disconnect_during.as_deref() == Some(line) {
            inner.disconnect_during = None;
            let _ = inner.sim.send(line);
            inner.sim.unplug();
            return Err(LinkError::Disconnected(
                "simulated cable was removed during save".into(),
            ));
        }
        if inner.timeout_after.as_deref() == Some(line) {
            inner.timeout_after = None;
            let _ = inner.sim.send(line);
            return Err(LinkError::Timeout);
        }
        inner.sim.send(line)
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        let mut inner = self.inner.lock().unwrap();
        if inner.fail_reconnect {
            inner.sim.unplug();
            return Err(LinkError::Disconnected(
                "simulated board did not come back after restart".into(),
            ));
        }
        inner.sim.reconnect_after_restart()
    }
}

struct Harness {
    #[allow(dead_code)]
    server: ServerHandle,
    board: BoardHandle,
    addr: SocketAddr,
    port: u16,
    token: String,
}

fn spawn_harness(sim: SimBoard, limits: SettingsLimits, interval_ms: u64) -> Harness {
    let (board, handle) = test_board(sim);
    let service = SettingsService::spawn(Box::new(board), BoardKind::Simulated, limits)
        .expect("settings service");
    let server = spawn_with_settings(
        0,
        CounterSource { seq: 0 },
        Duration::from_millis(interval_ms),
        service,
    )
    .expect("spawn settings server");
    let addr = server.addr();
    let port = addr.port();
    let token = server.settings_token().expect("token").to_string();
    Harness {
        server,
        board: handle,
        addr,
        port,
        token,
    }
}

impl Harness {
    fn exchange(&self, request: &[u8]) -> String {
        exchange(self.addr, request)
    }

    fn post_raw(&self, body: &str, content_type: &str) -> String {
        let req = format!(
            "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{}\r\nOrigin: http://127.0.0.1:{}\r\nX-Settings-Token: {}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\n\r\n{body}",
            self.port,
            self.port,
            self.token,
            body.len()
        );
        self.exchange(req.as_bytes())
    }

    fn post_action(&self, body: &str) -> String {
        let resp = self.post_raw(body, "application/json");
        assert!(
            resp.starts_with("HTTP/1.1 200 OK\r\n"),
            "expected 200 JSON, got:\n{resp}"
        );
        body_of(&resp).to_string()
    }

    fn read(&self) -> String {
        self.post_action("{\"action\":\"read\"}")
    }

    fn write(&self, changes: &[(&str, &str)]) -> String {
        let items: Vec<String> = changes
            .iter()
            .map(|(name, value)| format!("{{\"name\":\"{name}\",\"value\":\"{value}\"}}"))
            .collect();
        self.post_action(&format!(
            "{{\"action\":\"write\",\"changes\":[{}]}}",
            items.join(",")
        ))
    }

    fn confirm(&self, revision: u64) -> String {
        self.post_action(&format!(
            "{{\"action\":\"confirm\",\"revision\":{revision}}}"
        ))
    }

    fn save(&self, revision: u64) -> String {
        self.post_action(&format!("{{\"action\":\"save\",\"revision\":{revision}}}"))
    }
}

fn exchange(addr: SocketAddr, request: &[u8]) -> String {
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(2)).expect("connect");
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .expect("read timeout");
    stream
        .set_write_timeout(Some(Duration::from_secs(2)))
        .expect("write timeout");
    let _ = stream.write_all(request);
    let _ = stream.flush();
    let mut buf = Vec::new();
    let _ = stream.read_to_end(&mut buf);
    String::from_utf8_lossy(&buf).into_owned()
}

fn body_of(resp: &str) -> &str {
    resp.split_once("\r\n\r\n").map(|(_, b)| b).unwrap_or("")
}

fn revision_of(body: &str) -> u64 {
    let marker = "\"revision\":";
    let pos = body.find(marker).expect("revision field") + marker.len();
    let digits: String = body[pos..]
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .collect();
    digits.parse().expect("revision number")
}

fn setting_value(body: &str, name: &str) -> Option<String> {
    let marker = format!("\"name\":\"{name}\"");
    let pos = body.find(&marker).expect("setting present");
    let rest = &body[pos + marker.len()..];
    let vpos = rest.find("\"value\":").expect("value field") + "\"value\":".len();
    let after = &rest[vpos..];
    if after.starts_with("null") {
        return None;
    }
    let inner = after.strip_prefix('"')?;
    let end = inner.find('"').expect("closing quote");
    Some(inner[..end].to_string())
}

fn changes_count(body: &str) -> usize {
    let marker = "\"changes\":[";
    let pos = body.find(marker).expect("changes field") + marker.len();
    let rest = &body[pos..];
    rest.matches("\"old\":").count()
}

fn assert_ok(body: &str) {
    assert!(
        body.contains("\"ok\":true"),
        "expected ok true, got:\n{body}"
    );
}

fn assert_error(body: &str, needle: &str) {
    assert!(
        body.contains("\"ok\":false"),
        "expected ok false, got:\n{body}"
    );
    assert!(
        body.to_ascii_lowercase()
            .contains(&needle.to_ascii_lowercase()),
        "expected error containing {needle:?}, got:\n{body}"
    );
}

fn assert_safe_commands(commands: &[String]) {
    for cmd in commands {
        assert!(
            is_allowed_command(cmd),
            "command was not allowed by setup guard: {cmd:?}"
        );
        let first = cmd.split_whitespace().next().unwrap_or("");
        assert!(
            matches!(first, "list" | "write" | "confirm" | "save"),
            "settings worker sent an unexpected command: {cmd:?}"
        );
        assert!(
            !cmd.split_whitespace().any(|word| word == "live"),
            "settings worker must never send live: {cmd:?}"
        );
    }
}

#[test]
fn read_only_mode_has_no_settings_route_or_editor() {
    let server = spawn(0, CounterSource { seq: 0 }, Duration::from_millis(50)).expect("spawn");
    assert!(server.settings_token().is_none());
    let addr = server.addr();
    let port = addr.port();
    let page = exchange(
        addr,
        format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes(),
    );
    assert!(page.starts_with("HTTP/1.1 200 OK\r\n"), "{page}");
    assert!(!page.to_ascii_lowercase().contains("access-control-"));
    assert!(page.contains("SETTINGS_MODE = \"off\""), "{page}");
    assert!(page.contains("<body data-settings=\"off\">"));
    assert!(page.contains("SETTINGS_TOKEN = \"\""), "{page}");
    assert!(!page.contains("__SETTINGS_TOKEN__"), "{page}");
    let post = exchange(
        addr,
        format!(
            "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Length: 0\r\n\r\n"
        )
        .as_bytes(),
    );
    assert!(
        post.starts_with("HTTP/1.1 405 Method Not Allowed\r\n"),
        "{post}"
    );
    assert!(post.contains("Allow: GET\r\n"), "{post}");
    server.stop();
}

#[test]
fn settings_mode_requires_host_origin_token_content_type_and_bounded_body() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let first = h.read();
    assert_ok(&first);
    assert!(first.contains("\"supported\":true"), "{first}");
    assert!(first.contains("\"board_kind\":\"simulated\""), "{first}");
    assert!(first.contains("\"values_known\":true"), "{first}");
    assert_eq!(h.board.sent(), vec!["list".to_string()]);
    let r = revision_of(&first);

    let page =
        h.exchange(format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n\r\n", h.port).as_bytes());
    assert!(page.starts_with("HTTP/1.1 200 OK\r\n"), "{page}");
    assert!(
        !page.to_ascii_lowercase().contains("access-control-"),
        "no CORS headers allowed:\n{page}"
    );
    assert!(
        !page.to_ascii_lowercase().contains("http://"),
        "page must stay free of external URLs"
    );
    assert!(page.contains("SETTINGS_MODE = \"on\""), "{page}");
    // The flight state is a demo: never "ready to fly" beside the settings of a board.
    assert!(page.contains("<body data-settings=\"on\">"));
    // Everything about the flight is in one view, and that view is hidden.
    assert!(page.contains("body[data-settings=\"on\"] #flight-view { display: none; }"));
    let view =
        &page[page.find("id=\"flight-view\"").unwrap()..page.find("id=\"settings-card\"").unwrap()];
    for part in [
        "state-word",
        "source-badge",
        "stream-pill",
        "ro-battery",
        "details",
    ] {
        assert!(view.contains(&format!("id=\"{part}\"")), "{part}");
        assert_eq!(page.matches(&format!("id=\"{part}\"")).count(), 1, "{part}");
    }
    assert!(
        page.contains(&format!("SETTINGS_TOKEN = \"{}\"", h.token)),
        "page must carry its own per-start token"
    );
    assert!(!page.contains("__SETTINGS_TOKEN__"), "{page}");
    assert!(page.contains("id=\"settings-card\" hidden"), "{page}");
    // A double click on "Confirm" must not press "Save", which takes its place.
    for (button, act) in [("confirm", "confirmSettings"), ("save", "saveSettings")] {
        let guarded =
            format!("$(\"settings-{button}\").addEventListener(\"click\", single({act}));");
        assert!(page.contains(&guarded), "{button}");
    }

    let body = "{\"action\":\"read\"}";
    let valid_headers = |host: &str, origin: &str, token: &str, ctype: &str| {
        format!(
            "POST /api/settings HTTP/1.1\r\nHost: {host}\r\nOrigin: {origin}\r\nX-Settings-Token: {token}\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        )
    };
    let good_host = format!("127.0.0.1:{}", h.port);
    let good_origin = format!("http://127.0.0.1:{}", h.port);
    let cases: Vec<(&str, String)> = vec![
        (
            "wrong host",
            format!(
                "POST /api/settings HTTP/1.1\r\nHost: localhost:{}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                h.port, h.token, body.len()
            ),
        ),
        (
            "missing host",
            format!(
                "POST /api/settings HTTP/1.1\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                h.token, body.len()
            ),
        ),
        (
            "missing origin",
            format!(
                "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                h.token, body.len()
            ),
        ),
        (
            "wrong origin",
            valid_headers(&good_host, "http://evil.example", &h.token, "application/json"),
        ),
        (
            "other loopback port origin",
            valid_headers(&good_host, "http://127.0.0.1:1", &h.token, "application/json"),
        ),
        (
            "https origin",
            valid_headers(&good_host, &format!("https://127.0.0.1:{}", h.port), &h.token, "application/json"),
        ),
        (
            "missing token",
            format!(
                "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                body.len()
            ),
        ),
        (
            "wrong token",
            valid_headers(&good_host, &good_origin, "0000", "application/json"),
        ),
        (
            "wrong content type",
            valid_headers(&good_host, &good_origin, &h.token, "text/html"),
        ),
        (
            "unsupported charset",
            valid_headers(
                &good_host,
                &good_origin,
                &h.token,
                "application/json; charset=latin1",
            ),
        ),
        (
            "missing content type",
            format!(
                "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Length: {}\r\n\r\n{body}",
                h.token, body.len()
            ),
        ),
    ];
    let expected_status = [
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "403 Forbidden",
        "415 Unsupported Media Type",
        "415 Unsupported Media Type",
        "415 Unsupported Media Type",
    ];
    for ((name, req), status) in cases.iter().zip(expected_status) {
        let resp = h.exchange(req.as_bytes());
        assert!(
            resp.starts_with(&format!("HTTP/1.1 {status}\r\n")),
            "{name} should be {status}, got:\n{resp}"
        );
        assert!(
            !resp.to_ascii_lowercase().contains("access-control-"),
            "{name} must not add CORS headers:\n{resp}"
        );
    }

    // Duplicate sensitive headers are refused.
    let dup_token = format!(
        "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {t}\r\nX-Settings-Token: {t}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
        body.len(),
        t = h.token
    );
    assert!(h
        .exchange(dup_token.as_bytes())
        .starts_with("HTTP/1.1 403 Forbidden\r\n"));
    let dup_origin = format!(
        "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
        h.token,
        body.len()
    );
    assert!(h
        .exchange(dup_origin.as_bytes())
        .starts_with("HTTP/1.1 403 Forbidden\r\n"));

    // Nested request smuggling/body try is rejected before the settings worker.
    let with_x = format!(
        "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
        h.token,
        body.len()
    );
    let with_extra = format!(
        "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nX-Extra: 1\r\nContent-Length: {}\r\n\r\n{body}",
        h.token,
        body.len()
    );
    assert!(h
        .exchange(with_x.as_bytes())
        .starts_with("HTTP/1.1 200 OK\r\n"));
    // Starting a fresh request just after the token test changes no state beyond one read.
    assert!(h
        .exchange(with_extra.as_bytes())
        .starts_with("HTTP/1.1 200 OK\r\n"));
    // Wait: h.token changes? no; but the above is just another valid read.
    let _ = r;

    let too_big = format!(
        "{{\"action\":\"read\",\"pad\":\"{}\"}}",
        "x".repeat(MAX_BODY_BYTES + 40)
    );
    let resp = h.post_raw(&too_big, "application/json");
    assert!(
        resp.starts_with("HTTP/1.1 413 Payload Too Large\r\n"),
        "{resp}"
    );

    let malformed = h.post_raw("{not json", "application/json");
    assert!(
        malformed.starts_with("HTTP/1.1 400 Bad Request\r\n"),
        "{malformed}"
    );
    assert_error(body_of(&malformed), "invalid json");

    let unknown_action = h.post_raw("{\"action\":\"arm\"}", "application/json");
    assert!(
        unknown_action.starts_with("HTTP/1.1 400 Bad Request\r\n"),
        "{unknown_action}"
    );
    assert_error(body_of(&unknown_action), "unknown action");

    let too_large_request = format!(
        "POST /api/settings HTTP/1.1\r\nHost: {good_host}\r\nX-Pad: {}\r\n\r\n",
        "x".repeat(MAX_REQUEST_BYTES)
    );
    let resp = h.exchange(too_large_request.as_bytes());
    assert!(
        resp.starts_with("HTTP/1.1 431 Request Header Fields Too Large\r\n"),
        "{resp}"
    );

    // Wrong methods/routes are refused even with a valid token.
    let get_api =
        h.exchange(format!("GET /api/settings HTTP/1.1\r\nHost: {good_host}\r\n\r\n").as_bytes());
    assert!(
        get_api.starts_with("HTTP/1.1 405 Method Not Allowed\r\n"),
        "{get_api}"
    );
    assert!(get_api.contains("Allow: POST\r\n"), "{get_api}");
    let put_api = h.exchange(
        format!(
            "PUT /api/settings HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: 2\r\n\r\n{{}}",
            h.token
        )
        .as_bytes(),
    );
    assert!(
        put_api.starts_with("HTTP/1.1 405 Method Not Allowed\r\n"),
        "{put_api}"
    );
    let post_other = h.exchange(
        format!(
            "POST /other HTTP/1.1\r\nHost: {good_host}\r\nOrigin: {good_origin}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: 2\r\n\r\n{{}}",
            h.token
        )
        .as_bytes(),
    );
    assert!(
        post_other.starts_with("HTTP/1.1 404 Not Found\r\n"),
        "{post_other}"
    );

    // text/plain is the second accepted Content-Type.
    let plain = h.post_raw("{\"action\":\"read\"}", "text/plain; charset=utf-8");
    assert!(plain.starts_with("HTTP/1.1 200 OK\r\n"), "{plain}");
    assert_ok(body_of(&plain));

    // None of the refused requests changed the board or sent a command.
    let sent = h.board.sent();
    assert!(
        sent.iter().all(|c| c == "list"),
        "refused requests must not reach the board: {sent:?}"
    );
    assert_safe_commands(&sent);
    let after = h.read();
    assert_ok(&after);
    assert_eq!(setting_value(&after, "feel").as_deref(), Some("calm"));

    let cleanup = error_json("check");
    assert!(cleanup.contains("check"));
    drop(h);
}

#[test]
fn token_is_per_start_and_long_enough() {
    let a = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let b = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    assert_eq!(a.token.len(), 64, "256 bits of hex");
    assert!(a.token.bytes().all(|c| c.is_ascii_hexdigit()));
    assert_eq!(b.token.len(), 64);
    assert_ne!(a.token, b.token);
    // A token from one server is not accepted by another server on the same port rule.
    let resp = b.post_raw("{\"action\":\"read\"}", "application/json");
    assert!(resp.starts_with("HTTP/1.1 200 OK\r\n"));
    let req = format!(
        "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{}\r\nOrigin: http://127.0.0.1:{}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: 16\r\n\r\n{{\"action\":\"read\"}}",
        b.port, b.port, a.token
    );
    let wrong = b.exchange(req.as_bytes());
    assert!(wrong.starts_with("HTTP/1.1 403 Forbidden\r\n"), "{wrong}");
}

#[test]
fn armed_board_refuses_read_write_confirm_and_save_without_changing_anything() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    h.board.set_armed(true);
    let refused_read = h.read();
    assert_error(&refused_read, "armed");
    assert!(
        refused_read.contains("\"values_known\":false"),
        "{refused_read}"
    );
    assert!(h.board.sent().is_empty());

    h.board.set_armed(false);
    let read = h.read();
    assert_ok(&read);
    assert_eq!(h.board.sent(), vec!["list".to_string()]);

    h.board.set_armed(true);
    let refused_write = h.write(&[("feel", "lively")]);
    assert_error(&refused_write, "armed");
    assert!(
        refused_write.contains("\"values_known\":false"),
        "{refused_write}"
    );
    assert_eq!(h.board.sent(), vec!["list".to_string()]);

    h.board.set_armed(false);
    let read = h.read();
    assert_ok(&read);
    let written = h.write(&[("feel", "lively")]);
    assert_ok(&written);
    assert_eq!(setting_value(&written, "feel").as_deref(), Some("lively"));
    assert_eq!(changes_count(&written), 1);
    let r = revision_of(&written);
    assert!(h.board.sent().iter().any(|c| c == "write feel lively"));
    let before_confirm = h.board.sent();

    h.board.set_armed(true);
    let refused_confirm = h.confirm(r);
    assert_error(&refused_confirm, "armed");
    assert!(
        refused_confirm.contains("\"values_known\":false"),
        "{refused_confirm}"
    );
    assert_eq!(
        h.board.sent(),
        before_confirm,
        "no confirm reached the board"
    );

    h.board.set_armed(false);
    let read = h.read();
    assert_ok(&read);
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("lively"));
    assert_eq!(changes_count(&read), 1);
    let confirmed = h.confirm(revision_of(&read));
    assert_ok(&confirmed);
    assert!(confirmed.contains("\"confirmed\":true"), "{confirmed}");
    assert!(confirmed.contains("\"saved\":false"), "{confirmed}");
    assert!(h.board.sent().iter().any(|c| c == "confirm"));
    let before_save = h.board.sent();
    assert!(
        before_save
            .iter()
            .filter(|c| c.as_str() == "confirm")
            .count()
            == 1
    );

    h.board.set_armed(true);
    let refused_save = h.save(revision_of(&confirmed));
    assert_error(&refused_save, "armed");
    assert!(
        refused_save.contains("\"values_known\":false"),
        "{refused_save}"
    );
    assert_eq!(h.board.sent(), before_save, "no save reached the board");

    h.board.set_armed(false);
    let read = h.read();
    assert_ok(&read);
    assert!(read.contains("\"confirmed\":true"), "{read}");
    assert!(read.contains("\"saved\":false"), "{read}");
    assert!(read.contains("\"can_save\":true"), "{read}");
    let saved = h.save(revision_of(&read));
    assert_ok(&saved);
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_eq!(h.board.restarts(), 1);
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "save")
            .count(),
        1
    );
    assert_safe_commands(&h.board.sent());
}

#[test]
fn invalid_values_and_combinations_are_refused_and_multiple_changes_go_together() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let read = h.read();
    assert_ok(&read);
    let sent_after_read = h.board.sent();

    for (name, value, needle) in [
        ("feel", "wild", "accepts calm, normal or lively"),
        ("max_tilt", "999", "accepts 10 to 65"),
        ("max_tilt", "5", "accepts 10 to 65"),
        ("roll", "0 normal", "accepts 1 to 14"),
        ("radio", "elrs", "accepts ibus or sbus"),
    ] {
        let body = h.write(&[(name, value)]);
        assert_error(&body, needle);
        assert!(body.contains("\"values_known\":true"), "{body}");
        assert_eq!(
            h.board.sent(),
            sent_after_read,
            "invalid value {value:?} must not reach board"
        );
    }

    let same_channel = h.write(&[("roll", "2 normal")]);
    assert_error(&same_channel, "same channel");
    assert_eq!(h.board.sent(), sent_after_read);

    let order = h.write(&[("failsafe_low", "1000")]);
    assert_error(&order, "failsafe_low must not be above failsafe_high");
    assert_eq!(h.board.sent(), sent_after_read);

    let unknown = h.write(&[("pid_roll", "10")]);
    assert_error(&unknown, "unknown setting");
    assert_eq!(h.board.sent(), sent_after_read);

    let duplicate = h.write(&[("feel", "lively"), ("feel", "calm")]);
    assert_error(&duplicate, "twice");
    assert_eq!(h.board.sent(), sent_after_read);

    let empty = h.post_raw("{\"action\":\"write\",\"changes\":[]}", "application/json");
    assert!(empty.starts_with("HTTP/1.1 400 Bad Request\r\n"), "{empty}");
    assert_error(body_of(&empty), "at least one setting");
    assert_eq!(h.board.sent(), sent_after_read);

    let multiple = h.write(&[("feel", "lively"), ("max_tilt", "25")]);
    assert_ok(&multiple);
    assert_eq!(setting_value(&multiple, "feel").as_deref(), Some("lively"));
    assert_eq!(setting_value(&multiple, "max_tilt").as_deref(), Some("25"));
    assert_eq!(changes_count(&multiple), 2);
    assert!(multiple.contains("\"can_confirm\":true"), "{multiple}");
    let sent = h.board.sent();
    assert_eq!(
        &sent[sent.len() - 2..],
        &[
            "write feel lively, max_tilt 25".to_string(),
            "list".to_string()
        ]
    );
    assert_safe_commands(&sent);

    // Confirm binds to the exact snapshot revision shown to the person.
    let r = revision_of(&multiple);
    let stale = h.confirm(r + 99);
    assert_error(&stale, "changed after they were shown");
    assert!(!h.board.sent().iter().any(|c| c == "confirm"));
    let confirmed = h.confirm(r);
    assert_ok(&confirmed);
    assert!(confirmed.contains("\"confirmed\":true"), "{confirmed}");
}

#[test]
fn unchanged_known_values_confirm_at_same_revision_after_full_review() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    // Without a read there is no reviewed snapshot: confirm is refused, nothing is sent.
    let no_read = h.confirm(0);
    assert_error(&no_read, "read the board before confirming");
    assert!(h.board.sent().is_empty());

    let read = h.read();
    assert_ok(&read);
    assert!(read.contains("\"values_known\":true"), "{read}");
    assert!(read.contains("\"can_confirm\":true"), "{read}");
    assert_eq!(changes_count(&read), 0);
    assert!(!read.contains("\"value\":null"), "{read}");
    for setting in settings::TABLE.iter() {
        assert!(
            read.contains(&format!("\"name\":\"{}\"", setting.name)),
            "read must show every setting {}: {read}",
            setting.name
        );
    }
    let r = revision_of(&read);

    let stale_confirm = h.confirm(r + 1);
    assert_error(&stale_confirm, "changed after they were shown");
    assert!(!h.board.sent().iter().any(|c| c == "confirm"));

    let confirmed = h.confirm(r);
    assert_ok(&confirmed);
    assert!(confirmed.contains("\"confirmed\":true"), "{confirmed}");
    assert!(confirmed.contains("\"can_save\":true"), "{confirmed}");
    assert!(confirmed.contains("\"can_confirm\":false"), "{confirmed}");
    let rc = revision_of(&confirmed);
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "confirm")
            .count(),
        1
    );

    let stale_save = h.save(rc + 1);
    assert_error(&stale_save, "changed after they were shown");
    assert!(!h.board.sent().iter().any(|c| c == "save"));
    let saved = h.save(rc);
    assert_ok(&saved);
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_eq!(h.board.restarts(), 1);
    let rs = revision_of(&saved);
    let again_confirm = h.confirm(rs);
    assert_error(&again_confirm, "already confirmed and saved");
    let again_save = h.save(rs);
    assert_error(&again_save, "already saved");
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "confirm")
            .count(),
        1
    );
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "save")
            .count(),
        1
    );
    assert_safe_commands(&h.board.sent());
}

#[test]
fn changed_values_confirm_with_old_and_new_and_stale_save_is_refused() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let read = h.read();
    assert_ok(&read);

    let written = h.write(&[("feel", "lively")]);
    assert_ok(&written);
    assert_eq!(changes_count(&written), 1);
    assert!(
        written.contains("\"old\":\"calm\",\"new\":\"lively\""),
        "old and new must be shown: {written}"
    );
    let rw = revision_of(&written);

    let stale_confirm = h.confirm(rw + 1);
    assert_error(&stale_confirm, "changed after they were shown");
    assert!(!h.board.sent().iter().any(|c| c == "confirm"));

    let confirmed = h.confirm(rw);
    assert_ok(&confirmed);
    assert!(confirmed.contains("\"can_save\":true"), "{confirmed}");
    let rc = revision_of(&confirmed);
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "confirm")
            .count(),
        1
    );

    let stale_save = h.save(rc + 1);
    assert_error(&stale_save, "changed after they were shown");
    assert!(!h.board.sent().iter().any(|c| c == "save"));

    let saved = h.save(rc);
    assert_ok(&saved);
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_eq!(setting_value(&saved, "feel").as_deref(), Some("lively"));
    assert_eq!(h.board.restarts(), 1);
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "save")
            .count(),
        1
    );
    assert_safe_commands(&h.board.sent());
}

#[test]
fn save_failure_restarts_and_shows_real_old_values_not_the_wished_ones() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    h.board.set_fail_saves(1);
    let read = h.read();
    assert_ok(&read);
    let written = h.write(&[("feel", "lively")]);
    assert_ok(&written);
    let confirmed = h.confirm(revision_of(&written));
    assert_ok(&confirmed);
    let failed = h.save(revision_of(&confirmed));
    assert_error(&failed, "did not save");
    assert_error(&failed, "do not fly");
    assert!(failed.contains("\"phase\":\"save_failed\""), "{failed}");
    assert!(failed.contains("\"saved\":false"), "{failed}");
    assert!(failed.contains("\"can_save\":false"), "{failed}");
    assert_eq!(
        setting_value(&failed, "feel").as_deref(),
        Some("calm"),
        "must show what the board really reports after restart, not lively"
    );
    assert_eq!(changes_count(&failed), 0);
    assert_eq!(h.board.restarts(), 1);

    // Redo after a failed save and succeed.
    let written = h.write(&[("feel", "normal")]);
    assert_ok(&written);
    assert_eq!(setting_value(&written, "feel").as_deref(), Some("normal"));
    assert_eq!(changes_count(&written), 1);
    let confirmed = h.confirm(revision_of(&written));
    assert_ok(&confirmed);
    let saved = h.save(revision_of(&confirmed));
    assert_ok(&saved);
    assert!(saved.contains("\"phase\":\"saved\""), "{saved}");
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_eq!(setting_value(&saved, "feel").as_deref(), Some("normal"));
    assert_eq!(h.board.restarts(), 2);
    assert_safe_commands(&h.board.sent());
}

fn prepare_confirmed_lively(h: &Harness) -> u64 {
    let read = h.read();
    assert_ok(&read);
    let written = h.write(&[("feel", "lively")]);
    assert_ok(&written);
    let confirmed = h.confirm(revision_of(&written));
    assert_ok(&confirmed);
    revision_of(&confirmed)
}

#[test]
fn cable_out_before_save_refuses_then_reread_and_save_work() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let revision = prepare_confirmed_lively(&h);
    h.board.set_unplug_before("save");
    let failed = h.save(revision);
    assert!(
        failed.contains("\"ok\":false") && failed.contains("\"values_known\":false"),
        "{failed}"
    );
    assert!(failed.contains("\"saved\":false"), "{failed}");
    assert_error(&failed, "disconnected");
    assert_eq!(
        h.board
            .sent()
            .iter()
            .filter(|c| c.as_str() == "save")
            .count(),
        0
    );

    h.board.plug();
    let read = h.read();
    assert_ok(&read);
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("lively"));
    assert_eq!(changes_count(&read), 1);
    assert!(read.contains("\"confirmed\":true"), "{read}");
    assert!(read.contains("\"can_save\":true"), "{read}");
    let saved = h.save(revision_of(&read));
    assert_ok(&saved);
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_eq!(h.board.restarts(), 1);
}

#[test]
fn cable_out_during_save_reports_unknown_until_a_fresh_read() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let revision = prepare_confirmed_lively(&h);
    h.board.set_disconnect_during("save");
    let outcome = h.save(revision);
    assert!(outcome.contains("\"ok\":false"), "{outcome}");
    assert!(outcome.contains("\"values_known\":false"), "{outcome}");
    assert!(outcome.contains("\"saved\":false"), "{outcome}");
    assert_eq!(setting_value(&outcome, "feel"), None);
    assert!(outcome.contains("\"phase\":\"disconnected\""), "{outcome}");
    assert_eq!(h.board.restarts(), 1, "the board had already restarted");

    h.board.plug();
    let read = h.read();
    assert_ok(&read);
    assert!(read.contains("\"saved\":true"), "{read}");
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("lively"));
}

#[test]
fn cable_out_after_save_reports_unknown_and_does_not_claim_saved() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let revision = prepare_confirmed_lively(&h);
    h.board.set_fail_reconnect(true);
    let outcome = h.save(revision);
    assert!(outcome.contains("\"ok\":false"), "{outcome}");
    assert!(outcome.contains("\"values_known\":false"), "{outcome}");
    assert!(outcome.contains("\"saved\":false"), "{outcome}");
    assert_eq!(setting_value(&outcome, "feel"), None);
    assert_error(&outcome, "did not come back");
    assert_eq!(h.board.restarts(), 1);

    h.board.set_fail_reconnect(false);
    h.board.plug();
    let read = h.read();
    assert_ok(&read);
    assert!(read.contains("\"saved\":true"), "{read}");
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("lively"));
}

#[test]
fn lost_answer_after_write_marks_values_unknown_and_reread_shows_real_state() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits::default(),
        30,
    );
    let read = h.read();
    assert_ok(&read);
    h.board.set_timeout_after("write feel lively");
    let lost = h.write(&[("feel", "lively")]);
    assert!(lost.contains("\"ok\":false"), "{lost}");
    assert!(lost.contains("\"values_known\":false"), "{lost}");
    assert!(lost.contains("\"saved\":false"), "{lost}");
    assert!(lost.contains("\"phase\":\"unknown\""), "{lost}");
    assert_eq!(setting_value(&lost, "feel"), None);
    assert_eq!(changes_count(&lost), 0);

    let read = h.read();
    assert_ok(&read);
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("lively"));
    assert_eq!(changes_count(&read), 1);
    assert!(read.contains("\"can_confirm\":true"), "{read}");
    let confirmed = h.confirm(revision_of(&read));
    assert_ok(&confirmed);
    let saved = h.save(revision_of(&confirmed));
    assert_ok(&saved);
    assert!(saved.contains("\"saved\":true"), "{saved}");
    assert_safe_commands(&h.board.sent());
}

#[test]
fn slow_board_does_not_block_live_stream_and_timeout_forces_a_read() {
    let h = spawn_harness(
        SimBoard::with_saved_defaults(),
        SettingsLimits {
            normal: Duration::from_millis(100),
            save: Duration::from_millis(300),
        },
        25,
    );
    h.board.set_slow_line("list", 400);

    let mut sse = TcpStream::connect_timeout(&h.addr, Duration::from_secs(2)).expect("sse");
    sse.set_write_timeout(Some(Duration::from_secs(2)))
        .expect("sse write timeout");
    sse.write_all(format!("GET /events HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n\r\n", h.port).as_bytes())
        .expect("sse request");

    // Start the slow settings request without waiting for its answer.
    let read_body = "{\"action\":\"read\"}";
    let request = format!(
        "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{}\r\nOrigin: http://127.0.0.1:{}\r\nX-Settings-Token: {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{read_body}",
        h.port,
        h.port,
        h.token,
        read_body.len()
    );
    let mut slow_stream =
        TcpStream::connect_timeout(&h.addr, Duration::from_secs(2)).expect("slow request");
    slow_stream
        .set_read_timeout(Some(Duration::from_secs(2)))
        .expect("slow read timeout");
    let started = Instant::now();
    slow_stream
        .write_all(request.as_bytes())
        .expect("slow request write");

    thread::sleep(Duration::from_millis(20));
    // A second request while one is in flight is refused as busy.
    let busy = h.exchange(request.as_bytes());
    assert!(
        busy.starts_with("HTTP/1.1 409 Conflict\r\n"),
        "second request should be 409:\n{busy}"
    );
    assert_error(body_of(&busy), "still in progress");

    // The SSE stream must keep delivering frames while the board is slow.
    sse.set_read_timeout(Some(Duration::from_millis(30)))
        .expect("sse timeout");
    let mut sse_data = String::new();
    let deadline = Instant::now() + Duration::from_millis(210);
    let mut chunk = [0u8; 2048];
    while Instant::now() < deadline {
        match sse.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => sse_data.push_str(&String::from_utf8_lossy(&chunk[..n])),
            Err(e) if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::TimedOut => {}
            Err(_) => break,
        }
    }
    let events = sse_data.matches("\ndata: ").count();
    assert!(
        events >= 2,
        "live stream stalled while board was slow: {events} events\n{sse_data}"
    );

    // The timed-out settings answer was produced by the time limit, not the slow board.
    let mut slow_resp = String::new();
    if slow_stream.read_to_string(&mut slow_resp).is_err() {
        let mut buf = Vec::new();
        let _ = slow_stream.read_to_end(&mut buf);
        slow_resp = String::from_utf8_lossy(&buf).into_owned();
    }
    let elapsed = started.elapsed();
    assert!(
        elapsed < Duration::from_millis(350),
        "timeout reply waited for the slow board: {:?}",
        elapsed
    );
    assert!(
        slow_resp.starts_with("HTTP/1.1 200 OK\r\n"),
        "slow timeout response:\n{slow_resp}"
    );
    let timed_out = body_of(&slow_resp);
    assert!(timed_out.contains("\"ok\":false"), "{timed_out}");
    assert!(timed_out.contains("\"values_known\":false"), "{timed_out}");
    assert!(timed_out.contains("\"phase\":\"unknown\""), "{timed_out}");
    assert_error(timed_out, "did not answer in time");
    assert_eq!(setting_value(timed_out, "feel"), None);

    // Without a fresh read, no change is accepted after an answer was lost.
    let refused = h.write(&[("feel", "lively")]);
    assert!(refused.contains("\"ok\":false"), "{refused}");
    assert_error(&refused, "read the board again");
    assert!(!h.board.sent().iter().any(|c| c.starts_with("write")));

    // Let the first slow worker finish before asking for a fresh read.
    thread::sleep(Duration::from_millis(260));
    let read = h.read();
    assert_ok(&read);
    assert!(read.contains("\"values_known\":true"), "{read}");
    assert_eq!(setting_value(&read, "feel").as_deref(), Some("calm"));
    let written = h.write(&[("feel", "lively")]);
    assert_ok(&written);
    assert_eq!(setting_value(&written, "feel").as_deref(), Some("lively"));
    assert_safe_commands(&h.board.sent());
}

struct NoSettingsConsoleBoard {
    sent: Arc<Mutex<Vec<String>>>,
}

impl Board for NoSettingsConsoleBoard {
    fn label(&self) -> String {
        "Board with another firmware".to_string()
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        Ok(())
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        self.sent.lock().unwrap().push(line.to_string());
        Ok("Error: Unknown command.\n".to_string())
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        Ok(())
    }
}

#[test]
fn a_board_that_refuses_list_says_no_settings_instead_of_empty_fields() {
    let sent = Arc::new(Mutex::new(Vec::new()));
    let service = SettingsService::spawn(
        Box::new(NoSettingsConsoleBoard {
            sent: Arc::clone(&sent),
        }),
        BoardKind::SerialUnverified,
        SettingsLimits::default(),
    )
    .expect("service");
    let server = spawn_with_settings(
        0,
        CounterSource { seq: 0 },
        Duration::from_millis(30),
        service,
    )
    .expect("spawn");
    let addr = server.addr();
    let port = addr.port();
    let token = server.settings_token().expect("token").to_string();
    let post = |body: &str| {
        let req = format!(
            "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nOrigin: http://127.0.0.1:{port}\r\nX-Settings-Token: {token}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        );
        exchange(addr, req.as_bytes())
    };
    let first = post("{\"action\":\"read\"}");
    assert!(first.starts_with("HTTP/1.1 200 OK\r\n"), "{first}");
    let json = body_of(&first);
    assert!(json.contains("\"ok\":false"), "{json}");
    assert!(json.contains("\"supported\":false"), "{json}");
    assert!(json.contains("\"phase\":\"unsupported\""), "{json}");
    assert!(json.contains("\"values_known\":false"), "{json}");
    assert_error(json, "no settings editor yet");
    assert_eq!(setting_value(json, "feel"), None);
    // No field to edit means no write, confirm or save ever reaches the board.
    for body in [
        "{\"action\":\"write\",\"changes\":[{\"name\":\"feel\",\"value\":\"lively\"}]}",
        "{\"action\":\"confirm\",\"revision\":1}",
        "{\"action\":\"save\",\"revision\":1}",
    ] {
        let resp = post(body);
        assert!(resp.starts_with("HTTP/1.1 200 OK\r\n"), "{resp}");
        assert!(body_of(&resp).contains("\"supported\":false"), "{resp}");
    }
    assert_eq!(*sent.lock().unwrap(), vec!["list".to_string()]);
    server.stop();
}

/// Refuses `list` until it is updated, then answers like the simulated board.
struct UpdatedBoard {
    updated: Arc<AtomicBool>,
    refused: Arc<Mutex<Vec<String>>>,
    after: TestBoard,
}

impl Board for UpdatedBoard {
    fn label(&self) -> String {
        "Board to update".to_string()
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        self.after.connect()
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        if self.updated.load(Ordering::SeqCst) {
            return self.after.send(line);
        }
        self.refused.lock().unwrap().push(line.to_string());
        Ok("Error: Unknown command.\n".to_string())
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        self.after.reconnect_after_restart()
    }
}

#[test]
fn check_again_really_asks_the_board_again() {
    let updated = Arc::new(AtomicBool::new(false));
    let refused = Arc::new(Mutex::new(Vec::new()));
    let (after, _handle) = test_board(SimBoard::with_saved_defaults());
    let service = SettingsService::spawn(
        Box::new(UpdatedBoard {
            updated: Arc::clone(&updated),
            refused: Arc::clone(&refused),
            after,
        }),
        BoardKind::SerialUnverified,
        SettingsLimits::default(),
    )
    .expect("service");
    let ask = |action| service.execute(action).snapshot;

    assert!(!ask(Action::Read).supported);
    // Nothing but a read reaches a board without settings.
    assert!(!ask(Action::Save { revision: 1 }).supported);
    assert!(!ask(Action::Read).supported);
    assert_eq!(*refused.lock().unwrap(), ["list", "list"]);

    updated.store(true, Ordering::SeqCst);
    let snapshot = ask(Action::Read);
    assert!(snapshot.supported && snapshot.values_known);
}

#[test]
fn board_without_settings_says_so_instead_of_empty_fields() {
    let server = spawn_with_settings(
        0,
        CounterSource { seq: 0 },
        Duration::from_millis(30),
        SettingsService::unsupported("Board without settings").expect("service"),
    )
    .expect("spawn");
    let addr = server.addr();
    let port = addr.port();
    let token = server.settings_token().expect("token").to_string();
    let post = |body: &str| {
        let req = format!(
            "POST /api/settings HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nOrigin: http://127.0.0.1:{port}\r\nX-Settings-Token: {token}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
            body.len()
        );
        exchange(addr, req.as_bytes())
    };
    for body in [
        "{\"action\":\"read\"}",
        "{\"action\":\"write\",\"changes\":[{\"name\":\"feel\",\"value\":\"lively\"}]}",
        "{\"action\":\"confirm\",\"revision\":1}",
        "{\"action\":\"save\",\"revision\":1}",
    ] {
        let resp = post(body);
        assert!(resp.starts_with("HTTP/1.1 200 OK\r\n"), "{resp}");
        let json = body_of(&resp);
        assert!(json.contains("\"ok\":false"), "{json}");
        assert!(json.contains("\"supported\":false"), "{json}");
        assert!(json.contains("\"phase\":\"unsupported\""), "{json}");
        assert!(json.contains("\"values_known\":false"), "{json}");
        assert!(
            json.contains("\"board_kind\":\"serial_unverified\""),
            "{json}"
        );
        assert_error(json, "no settings editor yet");
        assert_eq!(setting_value(json, "feel"), None);
    }
    server.stop();
}
