"""Fake Cleanflight board on a pseudo terminal. Never opens a real port. Argument: ok, noise, lost, other, unplug."""
import os, pty, sys, tty

mode = sys.argv[1]
KNOWN = {2: b"CLFL", 3: bytes([1, 14, 1]), 4: b"AFNA\x01\x00\x00", 34: bytes(80)}
if mode == "other":
    KNOWN[2] = b"BTFL"
master, slave = pty.openpty()
tty.setraw(slave)
print(os.ttyname(slave), flush=True)
os.close(slave)
buf, asked = b"", []


def frame(kind, cmd, body):
    data = bytes([len(body), cmd]) + body
    x = 0
    for b in data:
        x ^= b
    return b"$M" + kind + data + bytes([x])


while True:
    try:
        buf += os.read(master, 256)
    except OSError:
        continue
    while len(buf) >= 6:
        request, buf = buf[:6], buf[6:]
        cmd = request[4]
        assert request == b"$M<" + bytes([0, cmd, cmd]), request
        asked.append(cmd)
        if mode == "unplug" and len(asked) == 5:
            sys.exit()
        if mode == "lost" and len(asked) in (1, 4, 5):
            os.write(master, frame(b">", cmd, KNOWN.get(cmd, b"\x01"))[:-1])
            continue
        if mode == "noise":
            os.write(master, b"\x00$M>$M\xff")
        os.write(master, frame(b">", cmd, KNOWN[cmd]) if cmd in KNOWN else frame(b"!", cmd, b""))
