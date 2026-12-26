use std::{
    io::{Read, Write},
    net::{IpAddr, Ipv4Addr, TcpStream},
    time::{Duration, Instant},
};
use ui::{
    server::{page_html, parse_request, spawn, HttpError, Route, MAX_REQUEST_BYTES},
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

fn exchange(addr: std::net::SocketAddr, request: &[u8]) -> String {
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_secs(2)).expect("connect");
    stream
        .set_read_timeout(Some(Duration::from_secs(2)))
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

#[test]
fn parser_accepts_only_get_and_exact_loopback_host() {
    assert_eq!(
        parse_request(b"GET / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\n", 8765),
        Ok(Route::Index)
    );
    assert_eq!(
        parse_request(
            b"GET /events HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\n",
            8765
        ),
        Ok(Route::Events)
    );

    // Non-GET methods must all be refused.
    for method in [
        "POST", "PUT", "DELETE", "PATCH", "HEAD", "OPTIONS", "TRACE", "CONNECT", "ARM",
    ] {
        let req = format!("{method} / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\n");
        assert_eq!(
            parse_request(req.as_bytes(), 8765),
            Err(HttpError::MethodNotAllowed),
            "method {method} should be rejected"
        );
    }

    // Wrong or missing Host headers must all be refused.
    for bad_host in [
        "localhost:8765",
        "evil.example:8765",
        "127.0.0.1:9999",
        "127.0.0.1.evil.com:8765",
        "0.0.0.0:8765",
        "[::1]:8765",
        "127.0.0.1",
        "",
    ] {
        let req = format!("GET / HTTP/1.1\r\nHost: {bad_host}\r\n\r\n");
        assert_eq!(
            parse_request(req.as_bytes(), 8765),
            Err(HttpError::ForbiddenHost),
            "host {bad_host:?} should be rejected"
        );
    }

    // Missing Host header.
    assert_eq!(
        parse_request(b"GET / HTTP/1.1\r\nUser-Agent: test\r\n\r\n", 8765),
        Err(HttpError::ForbiddenHost)
    );
    // Duplicate Host headers.
    assert_eq!(
        parse_request(
            b"GET / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nHost: evil.com\r\n\r\n",
            8765
        ),
        Err(HttpError::ForbiddenHost)
    );
    // Unknown routes.
    assert_eq!(
        parse_request(b"GET /arm HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\n", 8765),
        Err(HttpError::NotFound)
    );
    // Oversized request.
    let huge = vec![b'A'; MAX_REQUEST_BYTES + 1];
    assert_eq!(parse_request(&huge, 8765), Err(HttpError::RequestTooLarge));
}

#[test]
fn parser_never_panics_on_bad_inputs() {
    let samples: &[&[u8]] = &[
        b"",
        b"\r\n\r\n",
        b"\0\0\0\0\r\n\r\n",
        b"\xff\xfe\xfd\xfc / HTTP/1.1\r\nHost: 127.0.0.1:80\r\n\r\n",
        b"GET /\xff HTTP/1.1\r\nHost: 127.0.0.1:80\r\n\r\n",
        b"GET\r\n\r\n",
        b"GET / \r\n\r\n",
        b"GET / HTTP/1.1\r\nBrokenHeaderWithoutColon\r\nHost: 127.0.0.1:80\r\n\r\n",
        b"GET / HTTP/1.1\r\nHost: 127.0.0.1:80\r\nContent-Length: 10\r\n\r\n",
        b"GET / HTTP/1.1\r\nHost: 127.0.0.1:80\r\nTransfer-Encoding: chunked\r\n\r\n",
    ];
    for sample in samples {
        let res = parse_request(sample, 80);
        assert!(res.is_err(), "bad sample should be rejected: {sample:?}");
    }
}

#[test]
fn server_binds_loopback_enforces_get_only_host_csp_size_and_sse() {
    let server = spawn(0, CounterSource { seq: 0 }, Duration::from_millis(50)).expect("spawn");
    let addr = server.addr();
    assert_eq!(addr.ip(), IpAddr::V4(Ipv4Addr::LOCALHOST));
    let port = addr.port();

    // 1. Valid GET / returns HTML with strict CSP and no unsafe-inline.
    let resp = exchange(
        addr,
        format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes(),
    );
    assert!(resp.starts_with("HTTP/1.1 200 OK\r\n"), "{resp}");
    assert!(resp.contains("Content-Security-Policy:"), "{resp}");
    assert!(resp.contains("default-src 'none'"), "{resp}");
    assert!(resp.contains("connect-src 'self'"), "{resp}");
    assert!(resp.contains("frame-ancestors 'none'"), "{resp}");
    assert!(
        !resp.contains("unsafe-inline"),
        "CSP must not allow unsafe-inline: {resp}"
    );
    assert!(
        !resp.contains("__CSP_NONCE__"),
        "nonce placeholder must be replaced"
    );
    assert!(resp.contains("X-Content-Type-Options: nosniff"), "{resp}");

    // 2. Every non-GET method is refused over TCP with 405.
    for method in ["POST", "PUT", "DELETE", "PATCH", "HEAD", "OPTIONS"] {
        let r = exchange(
            addr,
            format!("{method} / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes(),
        );
        assert!(
            r.starts_with("HTTP/1.1 405 Method Not Allowed\r\n"),
            "method {method} got: {r}"
        );
        assert!(r.contains("Allow: GET\r\n"), "{r}");
    }

    // 3. Invalid Host is refused over TCP with 403.
    for host in ["localhost", &format!("localhost:{port}"), "evil.com"] {
        let r = exchange(
            addr,
            format!("GET / HTTP/1.1\r\nHost: {host}\r\n\r\n").as_bytes(),
        );
        assert!(
            r.starts_with("HTTP/1.1 403 Forbidden\r\n"),
            "host {host} got: {r}"
        );
    }

    // 4. Oversized request is refused with 431 and server stays alive.
    let mut big = format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nX-Pad: ").into_bytes();
    big.resize(MAX_REQUEST_BYTES + 256, b'x');
    big.extend_from_slice(b"\r\n\r\n");
    let r = exchange(addr, &big);
    assert!(
        r.starts_with("HTTP/1.1 431 Request Header Fields Too Large\r\n"),
        "{r}"
    );

    // 5. Garbage binary input does not crash the server.
    let _ = exchange(
        addr,
        &[0xff, 0x00, 0xfe, 0x13, 0x37, b'\r', b'\n', b'\r', b'\n'],
    );

    // 6. SSE stream delivers multiple JSON events at ~20 Hz.
    let mut sse = TcpStream::connect_timeout(&addr, Duration::from_secs(2)).expect("sse connect");
    sse.set_read_timeout(Some(Duration::from_secs(2)))
        .expect("sse timeout");
    sse.write_all(format!("GET /events HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n").as_bytes())
        .expect("sse write");
    let mut received = String::new();
    let mut chunk = [0u8; 2048];
    let deadline = Instant::now() + Duration::from_millis(800);
    while Instant::now() < deadline && received.matches("\ndata: ").count() < 3 {
        match sse.read(&mut chunk) {
            Ok(0) => break,
            Ok(n) => received.push_str(&String::from_utf8_lossy(&chunk[..n])),
            Err(_) => break,
        }
    }
    assert!(
        received.starts_with("HTTP/1.1 200 OK\r\n")
            && received.contains("Content-Type: text/event-stream"),
        "{received}"
    );
    let event_count = received.matches("\ndata: ").count();
    assert!(
        event_count >= 3,
        "expected >=3 SSE events, got {event_count}:\n{received}"
    );
    assert!(
        received.contains("\"source_name\":\"Test source\""),
        "{received}"
    );

    drop(sse);
    server.stop();
}

#[test]
fn embedded_html_has_no_external_network_references() {
    let html = page_html();
    assert!(!html.is_empty(), "page_html must not be empty");
    assert!(
        html.contains("const STALE_MS = 450;"),
        "the page must call data old after 450 ms"
    );
    let lower = html.to_ascii_lowercase();
    assert!(!lower.contains("http://"), "no http:// links allowed");
    assert!(!lower.contains("https://"), "no https:// links allowed");
    assert!(!lower.contains("<script src="), "no external scripts");
    assert!(!lower.contains("<link "), "no external stylesheets/fonts");
    assert!(!lower.contains("@import"), "no CSS @import");
    // Ensure arming refusal sentences are NOT duplicated in HTML; they come from drivers::arming::REASONS.
    for info in &drivers::arming::REASONS {
        assert!(
            !html.contains(info.sentence),
            "HTML must not duplicate arming reason sentence: {}",
            info.sentence
        );
    }
}

#[test]
fn get_with_trailing_body_and_post_with_body_are_rejected() {
    assert_eq!(
        parse_request(b"GET / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\n\r\narm=1", 8765),
        Err(HttpError::BadRequest)
    );
    assert_eq!(
        parse_request(
            b"POST / HTTP/1.1\r\nHost: 127.0.0.1:8765\r\nContent-Length: 5\r\n\r\narm=1",
            8765
        ),
        Err(HttpError::MethodNotAllowed)
    );
}
