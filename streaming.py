#!/usr/bin/env python3
# Copyright (c) 2026 arryndoestech
# SPDX-License-Identifier: GPL-3.0-or-later
"""Viewer for Telescope3DS: watch, hear and control a New 3DS over Wi-Fi.

  streaming.py                         # finds the console; both screens, next to each other
  streaming.py --ip 192.168.1.20       # if it is not found: the address that the app shows
  streaming.py --screens top           # only the top screen
  streaming.py --stacked               # top above bottom, as on the console
  streaming.py -q 70                   # quality 70 (default: top 85, bottom 75)
  streaming.py -q 70 --bottom-quality 50
  streaming.py --bottom-fps 15         # a map: leaves more room for the top screen
  streaming.py --no-control            # only watch: keyboard, mouse, controllers don't reach the console
  streaming.py --no-audio              # without sound (key M)
  streaming.py --expert --help         # also the advanced options

Quality: -q and the settings are the upper limit. When the Wi-Fi link is the
bottleneck, the console lowers the quality of the images so that they fit the speed of the link at
the frame rate limit: a lower --top-fps gives sharper images.

Frame rate limits: --top-fps (default 60) and --bottom-fps (default 30), at most; 60 = no limit.
A still screen costs nothing at any setting.

Remote control (default; --no-control or key Tab turns it off): the keyboard works as the console's
buttons and the mouse on the bottom screen as the stylus. The console's own buttons keep working.
      WASD circle pad, I/J/K/L = X/Y/B/A (placed as on the console), arrows D-pad,
      Shift + arrows C-stick, Q/E = L/R, 1/3 = ZL/ZR, Return START, Backspace SELECT, Home HOME.
      These are places on a US keyboard: other layouts use the keys at the same
      places (AZERTY: ZQSD circle pad); Shift+H shows them with your letters.
      Game controllers work as well, the buttons at the same places as on the console:
        console      A       B      X         Y       L/R    ZL/ZR  START    SELECT  HOME
        Xbox         B       A      Y         X       LB/RB  LT/RT  Menu     View    Xbox
        PlayStation  Circle  Cross  Triangle  Square  L1/R1  L2/R2  Options  Share   PS
        Nintendo     A       B      X         Y       L/R    ZL/ZR  +        -       Home
      Left stick circle pad, right stick C-stick. Shift+H shows the names of the detected kind
      (wrong: --controller xbox|playstation|nintendo).
      F3 or --swap-dpad swaps the D-pad and the circle pad, on the keyboard and on controllers.

Settings: H, F1 or the gear (move the mouse to the top of the top screen; --no-gear hides it) opens a panel to
change them with the mouse, Shift+H shows the button mapping, Esc closes both. The mouse is
not the stylus while the panel is open.

Keys (also listed in that panel). They always work, also during remote control: none
of them is a button of the console, on QWERTY, QWERTZ and AZERTY.
      R/T top screen: frame rate limit / quality higher, F/G below them: the same for the bottom
      screen, V volume up, B bigger window; with Shift lower, down, smaller.
      M sound on/off, X both screens/top/bottom, N next layout (side by side, separate windows,
      stacked), Tab remote control on/off,
      F3 swap D-pad and circle pad, Esc quit.

Sound (default; --no-audio or key M turns it off): the mix of the console's sound processor,
compressed to about 35 KB/s. Old sound hardware that a few
programs use directly (CSND) is not in it.

Image format, for each screen (--top-codec, --bottom-codec or the settings): h264 (by far the smallest for 3D games
and moving maps, but more work for the console; the default for the bottom screen) or jpeg+ (larger, less work).
For the top screen also auto, its default: jpeg+, or h264 while the Wi-Fi is too slow for it. The older jpeg is larger and more work than jpeg+; the
settings only offer it with --expert.

Needs pygame (pygame-ce is recommended), and for h264 also PyAV: pip install av
"""
import argparse, array, collections, ctypes, io, ipaddress, os, re, select, socket, struct, sys, threading, time

# With --expert --help, after the text above
EXPERT_DOC = """
Advanced (--expert). The options work without --expert, too, but its settings and keys do not:
      Y automatic quality, P smooth motion, C core 2 (when free), U toggle UDP/TCP, O status texts,
      F2 console info in the terminal.

  streaming.py --chroma-quality 65     # less color detail, ~8% smaller frames
  streaming.py --no-auto-quality       # fixed quality
  streaming.py --no-smooth             # images as soon as they arrive: about 10 ms less delay, uneven
  streaming.py --min-quality 50        # automatic quality, but never below 50
  streaming.py --no-delta              # always send whole frames
  streaming.py --no-split              # never split the top screen between two encoders
  streaming.py --udp                   # frames over UDP (lossy)
  streaming.py --bench                 # headless: link + streaming benchmarks

With jpeg+ and h264 the console splits every image between its cores 3, 2 (while it is free) and 0 (in the
time that the game leaves; --no-core0: never). They need TCP and changed blocks (not --udp, --no-delta).

The console pushes JPEG frames (see the protocol description at the top of
module/source/streamer.c), over TCP by default or over UDP. By default (TCP) it sends only the
16x16 blocks that changed, plus regular full frames; the viewer pastes them onto its copy of each screen.

Automatic quality picks the quality of every frame between --min-quality and the quality you set.
--quality-steps brings back the older way (steps every 500 ms). With both screens, the bottom screen
gets priority while it is below --bottom-min-fps (default 15, 0 = off).

Sound: --audio pcm sends it uncompressed (131 KB/s).

Core 2 (default; --no-core2 or key C): with both screens, the bottom screen is
encoded on the New 3DS's core 2 while no other thread uses that core (games
made for the old 3DS); otherwise, or once a game starts using it, on core 1.
Split mode (default; --no-split): while core 2 is free, a second encoder runs
there and the two share the top screen, each encoding one half (the console
sends the halves as separate frames, the viewer pastes them together); with
both screens they also share the bottom screen.
--bench needs Pillow for decoding (optional).
"""

PORT = 4957
WELCOME = b"Connection was accepted!\x00"
FRAME_HDR = struct.Struct("<BBBBIHHIII")  # 0x13, type, screen, q, frameNo, idx, count, total, capUs, encUs
SNDBUF_STEPS = [0, 16, 32, 48, 64]  # KiB, 0 = socket's default (8); the console refuses >= 96


# Only 10, 15, 20, 30 and 60 divide the console's 60 Hz evenly, the others are slightly uneven
FPS_STEPS = [5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60]

# Remote control: bits of the HID button register, of the C-stick/ZL/ZR word
PAD_BITS = {"A": 0, "B": 1, "SELECT": 2, "START": 3, "RIGHT": 4, "LEFT": 5, "UP": 6, "DOWN": 7,
            "R": 8, "L": 9, "X": 10, "Y": 11}
IR_BITS = {"ZR": 1, "ZL": 2}


def input_state(buttons=(), touch=None, circle=(0, 0), cstick=(0, 0), home=False):
    """The 20 bytes of InputRedirection. touch: (x, y) on the 320x240 bottom screen; sticks: -1..1, up positive."""
    pad = 0xFFF
    ir = 0
    for b in buttons:
        if b in PAD_BITS:
            pad &= ~(1 << PAD_BITS[b])
        else:
            ir |= 1 << IR_BITS[b]
    ts = 0x2000000
    if touch is not None:
        x, y = max(0, min(319, int(touch[0]))), max(0, min(239, int(touch[1])))
        ts = 1 << 24 | (y * 0xFFF // 240) << 12 | (x * 0xFFF // 320)
    cp = 0x7FF7FF
    if circle != (0, 0):
        cp = int(circle[1] * 0x5D0 + 0x800) << 12 | int(circle[0] * 0x5D0 + 0x800)
    c = 0x80800081
    if cstick != (0, 0) or ir:
        s = 0.7071 * 0x7F  # the C-stick's axes are rotated by 45 degrees
        cx, cy = int((cstick[0] + cstick[1]) * s + 0x80), int((cstick[1] - cstick[0]) * s + 0x80)
        c = max(0, min(255, cy)) << 24 | max(0, min(255, cx)) << 16 | ir << 8 | 0x81
    return struct.pack("<5I", pad, ts, cp, c, 1 if home else 0)


def swap_dpad(buttons, circle):
    """The D-pad's directions on the circle pad and the other way round: (buttons, circle pad)"""
    x = ("RIGHT" in buttons) - ("LEFT" in buttons)
    y = ("UP" in buttons) - ("DOWN" in buttons)
    others = [b for b in buttons if b not in ("LEFT", "RIGHT", "UP", "DOWN")]
    # 8 directions of 45 degrees each. Not from the first touch on: a D-pad knows no "a little"
    size = (circle[0] ** 2 + circle[1] ** 2) ** 0.5
    if size >= 0.4:
        for value, low, high in ((circle[0], "LEFT", "RIGHT"), (circle[1], "DOWN", "UP")):
            if abs(value) > 0.3827 * size:
                others.append(high if value > 0 else low)
    return others, (x * 0.7071, y * 0.7071) if x and y else (x, y)


def local_addresses():
    """This computer's private IPv4 addresses. Nothing is sent: connecting a UDP socket only picks a route."""
    found = []
    for target in ("192.0.2.1", "192.168.0.1", "192.168.1.1", "10.0.0.1", "172.16.0.1"):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.connect((target, 9))
                found.append(s.getsockname()[0])
            except OSError:
                pass
    try:
        found += socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        pass
    usable = lambda ip: ipaddress.ip_address(ip).is_private and not ipaddress.ip_address(ip).is_loopback
    return [ip for ip in dict.fromkeys(found) if usable(ip) and ip != "0.0.0.0"]


def discover(seconds=5.0):
    """Asks the network for consoles that run Telescope3DS: {address: a viewer is connected}

    First by broadcast. Some routers don't pass that on to Wi-Fi, so later every address that starts
    like ours (a.b.c.*) is asked, too."""
    token = os.urandom(2)
    question = b"T3DS?\x01" + token
    sources = local_addresses() or [""]
    socks = []
    for ip in sources:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.bind((ip, 0))
            s.setblocking(False)
            socks.append((s, ip))
        except OSError:
            s.close()
    found = {}

    def ask(s, targets):
        for target in targets:
            try:
                s.sendto(question, (target, PORT))
            except OSError:  # no route, nobody there, queue full
                pass
    start = time.monotonic()
    end, next_broadcast, sweeps = start + seconds, start, [start + 1.0, start + 2.5]
    try:
        while socks and time.monotonic() < end:
            now = time.monotonic()
            if now >= next_broadcast:
                next_broadcast = now + 0.5
                for s, ip in socks:
                    ask(s, ["255.255.255.255"] + ([ip.rsplit(".", 1)[0] + ".255"] if ip else []))
            if sweeps and now >= sweeps[0] and not found:
                sweeps.pop(0)
                for s, ip in socks:
                    if ip:
                        ask(s, [f"{ip.rsplit('.', 1)[0]}.{n}" for n in range(1, 255)])
            for s in select.select([s for s, _ in socks], [], [], 0.05)[0]:
                try:
                    data, peer = s.recvfrom(64)
                except OSError:  # Windows reports unreachable addresses here
                    continue
                if len(data) == 8 and data[:5] == b"T3DS!" and data[6:] == token:
                    if not found:
                        end = min(end, time.monotonic() + 0.7)  # is there a second one?
                    found[peer[0]] = data[5] != 0
    finally:
        for s, _ in socks:
            s.close()
    return found


def find_console():
    """The address of the only console in the network, or ends the program with an explanation."""
    print("searching for the console...")
    found = discover()
    if not found:
        sys.exit("No console found. Is the server running (Telescope3DS app on the console), and is this computer in\n"
                 "the same network? Otherwise use the address that the app shows: --ip ADDRESS")
    free = [ip for ip, in_use in found.items() if not in_use]
    if not free:
        sys.exit(f"The console ({', '.join(found)}) is in use: another viewer is connected to it.")
    if len(free) > 1:
        sys.exit("Several consoles found, choose one:\n" + "\n".join(f"  --ip {ip}" for ip in sorted(free)))
    print("console found:", free[0])
    return free[0]


CODECS = ["jpeg", "jpeg+", "h264", "auto"]  # as in the protocol (0x38); auto: top screen, jpeg+ or h264


class JpegPlus:
    """Decoder of JPEG+ (module/codecs/jpegplus.c): JPEGs without their headers, and a map of the blocks
    that changed. Returns (JPEG or None, None: the whole image or [(to x, to y, from x, from y)])."""

    def __init__(self, height):
        self.height, self.tables = height, [{}, {}]

    def decode(self, d):
        if d[0] == 0:
            return None, []
        kind, flags, row, rows, restart, key = struct.unpack_from("<BBBBHB", d)
        at, packed = 8, flags & 1
        if key:
            self.tables = [{}, {}]
        tables = self.tables[packed]
        for bit, name in ((4, "dqt"), (8, "dht")):
            if flags & bit:
                size = 2 + int.from_bytes(d[at + 2:at + 4], "big")
                tables[name] = d[at:at + size]
                at += size
        blocks, n = None, 15 * self.height // 16
        if kind == 2:
            modes = bytearray()
            if flags & 64:
                raise ValueError("JPEG+: unknown block")
            if flags & 16:  # run-length coded
                while len(modes) < n:
                    modes += bytes([d[at] >> 6]) * ((d[at] & 63) + 1)
                    at += 1
            else:
                modes += bytes(d[at + (i >> 2)] >> (i & 3) * 2 & 3 for i in range(n))
                at += (n + 3) // 4
            blocks = []
            for i, mode in enumerate(modes):
                if mode == 2:
                    k, x, y = len(blocks), i % 15 * 16, i // 15 * 16
                    blocks.append((x, y, k % 15 * 16, k // 15 * 16) if packed else (x, y, x, y - row * 16))
                elif mode:
                    raise ValueError("JPEG+: unknown block")
        if not flags & 2:
            return None, blocks
        jpeg = b"\xff\xd8" + tables["dqt"] + tables["dht"] + struct.pack(
            ">HHBHHB9B", 0xFFC0, 17, 8, self.height if kind == 1 else rows * 16, 240, 3,
            1, 0x11 if packed else 0x22, 0, 2, 0x11, 1, 3, 0x11, 1)
        if restart:
            jpeg += struct.pack(">HHH", 0xFFDD, 4, restart)
        return jpeg + bytes([0xFF, 0xDA, 0, 12, 3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0]) + d[at:] + b"\xff\xd9", blocks


class H264:
    """Decoder of H.264, by PyAV (FFmpeg). Every packet gives its image at once."""

    def __init__(self):
        import av
        self.av = av
        self.codec = av.CodecContext.create("h264", "r")
        self.codec.thread_count = 1  # more threads hold images back
        self.codec.options = {"flags": "low_delay"}

    def decode(self, d):
        """Returns (width, height, RGB bytes)."""
        frames = self.codec.decode(self.av.Packet(d))
        if not frames:
            raise ValueError("H.264: no image")
        # Full range BT.601, as in JPEG
        f = frames[-1].reformat(format="rgb24", src_colorspace="ITU601", dst_colorspace="ITU601", src_color_range="JPEG", dst_color_range="JPEG")
        plane = f.planes[0]
        data = bytes(plane)
        if plane.line_size != 3 * f.width:
            data = b"".join(data[y * plane.line_size:][:3 * f.width] for y in range(f.height))
        return f.width, f.height, data


class Link:
    """TCP control connection (+ optional UDP frame socket)."""

    def __init__(self, ip, udp_port):
        self.ip = ip
        self.ctrl = socket.create_connection((ip, PORT), timeout=10)
        self.ctrl.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.ctrl.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        welcome = self._recv_exact(len(WELCOME))
        if welcome != WELCOME:
            raise RuntimeError("unexpected welcome: %r" % welcome)
        self.udp_port = udp_port
        self.udp = None
        self.send_lock = threading.Lock()
        self.remote_state = 0  # remote control: 0 off, 1 active, 2 blocked (older firmware: always 0)

    # -- helpers ---------------------------------------------------------
    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.ctrl.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("connection closed")
            buf += chunk
        return bytes(buf)

    def send(self, data):
        with self.send_lock:
            self.ctrl.sendall(data)

    def open_udp(self):
        if self.udp is None:
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
            self.udp.bind(("0.0.0.0", self.udp_port))
            self.udp.settimeout(0.2)
        return self.udp

    # -- commands --------------------------------------------------------
    def start(self, screens, quality, udp, boost=True, profile=False, delta=True, bottom_quality=None,
              single_encoder=False, split=True, keep_alive=True):
        if udp:
            self.open_udp()
        flags = (1 if boost else 0) | (2 if profile else 0) | (16 if delta else 0) | (64 if single_encoder else 0) \
            | (128 | (8 if delta else 0) if split and not udp else 0) | (32 if keep_alive and delta and not udp else 0)
        self.send(struct.pack("<BBBBHB", 0x20, screens, quality, 1 if udp else 0,
                              self.udp_port, flags))
        if bottom_quality is not None and bottom_quality != quality:
            self.set_quality(bottom_quality, screen=0)

    def stop(self):
        """Asks the console to stop; the receiver thread exits at the end-of-stream marker."""
        self.send(b"\x21")

    def set_quality(self, q, screen=None):
        """screen: None both, 1 top, 0 bottom."""
        if screen is None:
            self.send(struct.pack("<BB", 0x22, q))
        else:
            self.send(struct.pack("<BBB", 0x29, screen, q))

    def set_auto_quality(self, enabled, min_quality=30, steps=False):
        """steps: change the quality every 500 ms instead of choosing it for every frame."""
        self.send(struct.pack("<BBB", 0x2B, (1 if steps else 2) if enabled else 0, min_quality))

    def set_audio(self, mode):
        """0 off, 1 compressed (IMA ADPCM), 2 PCM; reset by every start."""
        self.send(struct.pack("<BB", 0x36, mode))

    def set_codecs(self, top, bottom, core0=True):
        """Numbers of CODECS; kept until the connection ends. Older firmware ignores it and sends JPEG."""
        self.send(struct.pack("<BBBB", 0x38, top, bottom, 1 if core0 else 0))

    def set_core2(self, enabled):
        """Both screens: bottom screen encoder on core 2 while nothing else uses it."""
        self.send(struct.pack("<BB", 0x2F, 1 if enabled else 0))

    def set_chroma_quality(self, q):
        """Color (chroma) channels at most quality q (0 = same as the image)."""
        self.send(struct.pack("<BB", 0x33, max(0, min(100, q))))

    def set_dma(self, enabled):
        """Capture by DMA from the game's process (default) or by CPU copy only."""
        self.send(struct.pack("<BB", 0x31, 1 if enabled else 0))

    def set_bottom_min_fps(self, fps):
        self.send(struct.pack("<BB", 0x2C, max(0, min(60, fps))))

    def set_max_fps(self, screen, fps):
        """screen: 1 top, 0 bottom. At most fps frames/s (60 or more, or 0: no limit)."""
        self.send(struct.pack("<BBB", 0x34, screen, 0 if fps >= 60 else fps))

    def send_input(self, state):
        """Remote control: state from input_state(). Repeat it: the console releases everything after 1 s."""
        self.send(b"\x35" + state)

    def report_remote_control(self):
        """While streaming, the console tells when the state of remote control changes: see remote_state."""
        self.send(b"\x37")

    def request_full_frames(self):
        self.send(b"\x2a")

    def set_screens(self, screens):
        self.send(struct.pack("<BB", 0x23, screens))

    def set_sndbuf(self, kib):
        self.send(struct.pack("<BH", 0x24, kib))

    def ack(self, frame_no):
        self.send(struct.pack("<BI", 0x30, frame_no))

    def bye(self):
        try:
            self.send(b"\x06")
        except OSError:
            pass
        self.ctrl.close()
        if self.udp:
            self.udp.close()

    # -- synchronous requests (only while not streaming over TCP) --------
    def info(self):
        self.send(b"\x26")
        hdr = self._recv_exact(4)
        assert hdr[:2] == b"\x13\x3a", hdr
        return self._recv_exact(struct.unpack("<H", hdr[2:])[0]).decode()

    def tcp_throughput(self, mib):
        self.send(struct.pack("<BB", 0x25, mib))
        hdr = self._recv_exact(6)
        assert hdr[:2] == b"\x13\x3b", hdr
        total = struct.unpack("<I", hdr[2:])[0]
        t0 = time.time()
        left = total
        while left:
            left -= len(self.ctrl.recv(min(left, 1 << 20)))
        dt = time.time() - t0
        tail = self._recv_exact(6)
        server_us = struct.unpack("<I", tail[2:])[0]
        return total / dt, total / (server_us / 1e6)

    def udp_throughput(self, mib, rate_kbps=0):
        """rate_kbps: console paces the datagrams to this rate (0 = as fast as possible)."""
        u = self.open_udp()
        while True:  # drain stale datagrams
            try:
                u.recv(65536)
            except socket.timeout:
                break
        if rate_kbps:
            self.send(struct.pack("<BBHH", 0x2D, mib, self.udp_port, rate_kbps))
        else:
            self.send(struct.pack("<BBH", 0x27, mib, self.udp_port))
        got, nbytes, t_first, t_last = 0, 0, None, None
        result = None
        u.setblocking(False)
        try:
            while result is None:
                # wait on both sockets; drain every queued datagram at once
                readable, _, _ = select.select([u, self.ctrl], [], [], 0.2)
                if u in readable:
                    while True:
                        try:
                            d = u.recv(65536)
                        except BlockingIOError:
                            break
                        now = time.time()
                        t_first = t_first or now
                        t_last = now
                        got += 1
                        nbytes += len(d)
                if self.ctrl in readable:
                    self.ctrl.settimeout(10)
                    result = self._recv_exact(14)
        finally:
            u.settimeout(0.2)
        self.ctrl.settimeout(10)
        while True:  # datagrams still queued locally
            try:
                d = u.recv(65536)
                t_last = time.time()
                got += 1
                nbytes += len(d)
            except socket.timeout:
                break
        sent, retries, us = struct.unpack("<III", result[2:])
        rate = nbytes / (t_last - t_first) if got > 1 else 0
        return sent, got, retries, us, rate


class AudioPlayer:
    """Plays the console's sound (message 0x42) with a small buffer against Wi-Fi's unevenness.

    The buffer starts at 60 ms and grows when it ran empty. The clocks of the console and of the
    sound card differ slightly and stalls make the sound late: it is played up to 1% faster or
    slower to get back to the wanted buffer, and only skipped when it is far behind."""

    RATE, CHUNK, MIN_BUFFER, MAX_BUFFER = 32728, 512, 0.06, 0.25
    STEPS = [7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
             73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408,
             449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
             2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
             9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767]
    ADPCM = None  # [step index][code] -> (difference, next step index)

    def __init__(self, volume=100):
        if AudioPlayer.ADPCM is None:
            AudioPlayer.ADPCM = [[self._code(i, c) for c in range(16)] for i in range(89)]
        self.lock = threading.Lock()
        self.samples = array.array("h")  # left, right, left, ...
        self.pos = 0.0                   # next stereo sample to play, in samples
        self.wanted = self.MIN_BUFFER
        self.volume = volume             # percent
        self.playing = False
        self.last_frame = None
        self.bytes = self.lost = self.underruns = self.skips = 0
        self.device = None

    @classmethod
    def _code(cls, index, code):
        step = cls.STEPS[index]
        d = (step >> 3) + (step if code & 4 else 0) + (step >> 1 if code & 2 else 0) + (step >> 2 if code & 1 else 0)
        return -d if code & 8 else d, max(0, min(88, index + (-1, -1, -1, -1, 2, 4, 6, 8)[code & 7]))

    def open(self):
        import pygame._sdl2.audio as sdl
        self.device = sdl.AudioDevice(None, False, self.RATE, sdl.AUDIO_S16, 2, self.CHUNK, 0, self._callback)
        self.device.pause(0)

    def close(self):
        if self.device:
            self._pause()
            self.device.close()
            self.device = None

    def _pause(self):
        """Stops the callbacks. pygame's own pause() waits for a running callback without letting
        go of Python's lock, which that callback may be waiting for: the viewer would hang.
        Calls through ctypes do let go of it."""
        import pygame._sdl2.audio as sdl
        for library in (sdl.__file__, "SDL2.dll"):  # finds SDL through the module that uses it
            try:
                pause = ctypes.CDLL(library).SDL_PauseAudioDevice
            except (OSError, AttributeError):
                continue
            pause.argtypes, pause.restype = [ctypes.c_uint32, ctypes.c_int], None
            pause(self.device.deviceid, 1)
            return
        self.device.pause(1)

    def buffered(self):
        """Seconds of sound waiting."""
        return max(0.0, len(self.samples) / 2 - self.pos) / self.RATE

    @classmethod
    def decode(cls, mode, count, data):
        if mode == 2:
            out = array.array("h", data[:count * 4])
            if sys.byteorder == "big":
                out.byteswap()
            return out
        left, li, _, right, ri, _ = struct.unpack_from("<hBBhBB", data)
        table, out = cls.ADPCM, []
        add = out.append
        for b in data[8:8 + count]:
            d, li = table[li][b & 15]
            left += d
            if not -32768 <= left <= 32767:
                left = -32768 if left < 0 else 32767
            add(left)
            d, ri = table[ri][b >> 4]
            right += d
            if not -32768 <= right <= 32767:
                right = -32768 if right < 0 else 32767
            add(right)
        return array.array("h", out)

    def feed(self, mode, count, frame, data):
        new = self.decode(mode, count, data)
        self.bytes += len(data)
        if self.last_frame is not None:
            gap = frame - self.last_frame & 0xFFFF
            if 0 < gap < 0x8000:
                self.lost += gap
                if gap <= 4:  # short: silence keeps the timing
                    new = array.array("h", bytes(gap * 160 * 4)) + new
        self.last_frame = frame + count // 160 & 0xFFFF
        with self.lock:
            self.samples += new
            if self.buffered() > self.wanted + 0.15:  # far behind, e.g. after a Wi-Fi stall
                self.pos = len(self.samples) / 2 - self.wanted * self.RATE
                self.skips += 1

    def pull(self, n):
        """The next n stereo samples."""
        with self.lock:
            have = self.buffered()
            if not self.playing:
                if have < self.wanted:
                    return bytes(n * 4)
                self.playing = True
            speed = 1.0
            if abs(have - self.wanted) > 0.02:
                speed += max(-0.01, min(0.01, (have - self.wanted) * 0.1))
            s, i = self.samples, int(self.pos)
            if i + int(n * speed) + 2 > len(s) // 2:  # ran empty: collect a buffer again
                out = s[2 * i:2 * (i + n)]
                self.samples, self.pos, self.playing = array.array("h"), 0.0, False
                self.underruns += 1
                self.wanted = min(self.MAX_BUFFER, self.wanted + 0.02)
                return out.tobytes().ljust(n * 4, b"\0")
            if speed == 1.0:
                out = s[2 * i:2 * (i + n)]
                self.pos = i + n
            else:
                values, p = [], self.pos
                for _ in range(n):
                    i = int(p)
                    f = p - i
                    i *= 2
                    values.append(int(s[i] + (s[i + 2] - s[i]) * f))
                    values.append(int(s[i + 1] + (s[i + 3] - s[i + 1]) * f))
                    p += speed
                out, self.pos = array.array("h", values), p
            if self.pos > self.RATE:  # forget what was played, now and then
                cut = int(self.pos)
                del s[:2 * cut]
                self.pos -= cut
            return out.tobytes()

    def _callback(self, device, memory):
        try:  # an exception must not leave a callback of SDL
            data = self.pull(len(memory) // 4)
            if self.volume < 100:  # squared: even steps to the ear
                f = (self.volume / 100) ** 2
                data = array.array("h", [int(v * f) for v in array.array("h", data)]).tobytes()
            memory[:] = data
        except Exception as e:
            print("sound:", e)


class Gamepads:
    """All connected game controllers together, as controls of the console."""

    DEAD_ZONE = 0.15
    # What is printed on the controllers, in the order of the console's A B X Y L R ZL ZR START SELECT HOME
    NAMES = {
        "xbox": ("Xbox controller", "B A Y X LB RB LT RT Menu View Xbox"),
        "playstation": ("PlayStation controller", "Circle Cross Triangle Square L1 R1 L2 R2 Options Share PS"),
        "playstation5": ("PlayStation 5 controller", "Circle Cross Triangle Square L1 R1 L2 R2 Options Create PS"),
        "nintendo": ("Nintendo controller", "A B X Y L R ZL ZR + - Home"),
    }

    @staticmethod
    def detect(name, guid):
        """Which NAMES fit, from the name and SDL's GUID (USB vendor and product IDs in it)."""
        name = name.lower()
        has = lambda *words: any(w in name for w in words)
        vendor, product = guid[10:12] + guid[8:10], guid[18:20] + guid[16:18]
        if has("dualsense", "ps5") or vendor == "054c" and product in ("0ce6", "0df2"):
            return "playstation5"
        if vendor == "054c" or has("playstation", "dualshock", "ps3", "ps4", "sony"):
            return "playstation"
        if vendor == "057e" or has("nintendo", "switch", "joy-con", "pro controller"):
            return "nintendo"
        return "xbox"  # also what most other controllers imitate

    def __init__(self, pygame, kind=None):
        import pygame._sdl2.controller as controller
        controller.init()
        self.pg, self.api, self.pads, self.count = pygame, controller, [], -1
        self.kind = kind      # from the command line, None: detect
        self.kinds = []       # of each pad
        self.last_used = 0    # index of the pad whose names the help shows
        b = lambda name: getattr(pygame, "CONTROLLER_BUTTON_" + name)
        # By position: SDL's A is the lower button, on the console that is B
        self.buttons = [(b("A"), "B"), (b("B"), "A"), (b("X"), "Y"), (b("Y"), "X"),
                        (b("LEFTSHOULDER"), "L"), (b("RIGHTSHOULDER"), "R"), (b("BACK"), "SELECT"),
                        (b("START"), "START"), (b("DPAD_UP"), "UP"), (b("DPAD_DOWN"), "DOWN"),
                        (b("DPAD_LEFT"), "LEFT"), (b("DPAD_RIGHT"), "RIGHT")]

    def refresh(self):
        """Call when a controller was plugged in or out."""
        self.pads, self.kinds, self.last_used = [], [], 0
        for i in range(self.api.get_count()):
            if self.api.is_controller(i):
                try:
                    pad = self.api.Controller(i)
                    self.kinds.append(self.kind or self.detect(pad.name, pad.as_joystick().get_guid()))
                    self.pads.append(pad)
                except self.pg.error as e:
                    print("controller:", e)
        if len(self.pads) != self.count:
            self.count = len(self.pads)
            if self.pads:
                print("controller:", ", ".join(f"{p.name} ({self.NAMES[k][0]})" for p, k in zip(self.pads, self.kinds)))

    def names(self):
        """(kind of controller, {console button: name on it}) of the controller used last, or None"""
        if not self.pads:
            return None
        title, names = self.NAMES[self.kinds[self.last_used]]
        return title, dict(zip("A B X Y L R ZL ZR START SELECT HOME".split(), names.split()))

    @classmethod
    def stick(cls, x, y):
        """Raw axes (down positive) -> -1..1, up positive, with a round dead zone."""
        x, y = x / 32767, -y / 32767
        size = (x * x + y * y) ** 0.5
        if size <= cls.DEAD_ZONE:
            return 0, 0
        f = min(1, (size - cls.DEAD_ZONE) / (0.95 - cls.DEAD_ZONE)) / size
        return x * f, y * f

    def read(self):
        """(buttons, circle pad, C-stick, HOME)"""
        pg, buttons, circle, cstick, home = self.pg, [], (0, 0), (0, 0), False
        for i, p in enumerate(self.pads):
            if not p.attached():
                continue
            pressed = [name for b, name in self.buttons if p.get_button(b)]
            pressed += [name for axis, name in ((pg.CONTROLLER_AXIS_TRIGGERLEFT, "ZL"),
                                                (pg.CONTROLLER_AXIS_TRIGGERRIGHT, "ZR")) if p.get_axis(axis) > 12000]
            left = self.stick(p.get_axis(pg.CONTROLLER_AXIS_LEFTX), p.get_axis(pg.CONTROLLER_AXIS_LEFTY))
            right = self.stick(p.get_axis(pg.CONTROLLER_AXIS_RIGHTX), p.get_axis(pg.CONTROLLER_AXIS_RIGHTY))
            circle, cstick = left if left != (0, 0) else circle, right if right != (0, 0) else cstick
            guide = bool(p.get_button(pg.CONTROLLER_BUTTON_GUIDE))
            buttons, home = buttons + pressed, home or guide
            if pressed or guide:
                self.last_used = i
        return buttons, circle, cstick, home


class Playout:
    """When to show each image, so that they appear in the rhythm of the console's own screen
    although Wi-Fi and encoding deliver them unevenly: at the time the console displayed them plus
    a delay that 90% of the recent images arrive within (at most MAX_DELAY after the fastest one)."""

    MAX_DELAY, WINDOW = 0.030, 3.0

    def __init__(self):
        self.last_ms, self.clock, self.offsets, self.delay = None, 0, [], None

    def due(self, shown_ms, now):
        if not shown_ms:
            return 0
        if self.last_ms is not None:
            step = (shown_ms - self.last_ms + 0x8000 & 0xFFFF) - 0x8000  # the clock wraps after 65 s
            self.clock += step
        self.last_ms = shown_ms
        shown = self.clock / 1000
        self.offsets.append((now, now - shown))
        while self.offsets[0][0] < now - self.WINDOW:
            self.offsets.pop(0)
        s = sorted(o for _, o in self.offsets)
        target = min(s[int(len(s) * 0.9)], s[0] + self.MAX_DELAY)
        # Change slowly, or the delay itself would make the motion uneven
        if self.delay is None or abs(target - self.delay) > 0.2:
            self.delay = target
        else:
            self.delay += max(-0.0005, min(0.0005, target - self.delay))
        return shown + self.delay


class Receiver(threading.Thread):
    """Receives frames (UDP or TCP), keeps the newest decoded one per screen."""

    def __init__(self, link, udp, decode):
        super().__init__(daemon=True)
        self.link, self.udp, self.decode = link, udp, decode
        self.lock = threading.Lock()
        self.latest = {}          # screen -> (decoded, header tuple)
        self.playout = None       # Playout: show images evenly
        self.audio = None         # AudioPlayer
        self.waiting = []         # (time to show, screen, decoded, header), in order
        self.running = True
        self.frames = 0
        self.bytes = 0
        self.screen_frames = {0: 0, 1: 0}  # per screen (1 top, 0 bottom)
        self.screen_bytes = {0: 0, 1: 0}
        self.delta_frames = 0
        self.dropped = 0
        self.last_hdr = None
        self.info_text = None
        self.last_frame_time = time.time()

    def run(self):
        try:
            if self.udp:
                self._run_udp()
            else:
                self._run_tcp()
        except (OSError, ConnectionError) as e:
            print("receiver stopped:", e)
        self.running = False

    def _ctrl_message(self):
        """Reads one message from the control socket. Returns False at end of stream."""
        rx = self.link._recv_exact
        head = rx(2)
        if head in (b"\x13\x38", b"\x13\x40", b"\x13\x44"):
            hdr = FRAME_HDR.unpack(head + rx(FRAME_HDR.size - 2))
            # captureUs: low 16 bits; high: when the console displayed the image (ms, 0 = unknown)
            hdr = hdr[:8] + (hdr[8] & 0xFFFF,) + hdr[9:] + (hdr[8] >> 16,)
            self._deliver(hdr, rx(hdr[7]), delta=head[1] == 0x40)
        elif head == b"\x13\x3a":
            n = struct.unpack("<H", rx(2))[0]
            self.info_text = rx(n).decode()
        elif head == b"\x13\x41":  # keep-alive: nothing changed on the screens
            self.last_frame_time = time.time()
        elif head == b"\x13\x43":  # remote control
            self.link.remote_state = rx(1)[0]
        elif head == b"\x13\x42":  # sound
            mode, _, count, frame, _ = struct.unpack("<BBHHH", rx(8))
            data = rx(count * 4 if mode == 2 else 8 + count)
            audio = self.audio  # the main loop may switch it off meanwhile
            if audio:
                audio.feed(mode, count, frame, data)
        elif head == b"\x13\x3e":
            return False
        else:
            raise ConnectionError("bad message %r" % head)
        return True

    def _deliver(self, hdr, data, delta=False):
        self.last_frame_time = time.time()
        self.frames += 1
        self.bytes += len(data)
        scr = hdr[2] & 1
        # A part of the top screen (split mode) counts as the share of the screen it covers
        self.screen_frames[scr] += (hdr[5] >> 8) / 25 if hdr[2] & 2 else 1
        self.screen_bytes[scr] += len(data)
        self.delta_frames += delta
        self.last_hdr = hdr
        img = self.decode(data, hdr, delta) if self.decode else None
        if img is None and self.decode:
            return
        due = self.playout.due(hdr[10] if len(hdr) > 10 else 0, time.time()) if self.playout else 0
        with self.lock:
            if due:
                self.waiting.append((due, scr, img, hdr))
                self.waiting.sort(key=lambda w: w[0])
            else:
                self.latest[scr] = (img, hdr)

    def show_due(self, now):
        """Moves the images whose time has come to `latest`; returns when the next one is due."""
        with self.lock:
            while self.waiting and self.waiting[0][0] <= now:
                _, scr, img, hdr = self.waiting.pop(0)
                self.latest[scr] = (img, hdr)
            return self.waiting[0][0] if self.waiting else None

    def _run_tcp(self):
        while self._ctrl_message():
            pass

    def _run_udp(self):
        u = self.link.udp
        pending = {}  # frameNo -> [header, chunks list, received count]
        newest_done = -1
        ctrl = self.link.ctrl
        while True:
            readable, _, _ = select.select([u, ctrl], [], [], 0.2)
            if ctrl in readable and not self._ctrl_message():
                return  # end of stream
            if u not in readable:
                continue
            d = u.recv(2048)
            if len(d) < FRAME_HDR.size or d[:2] != b"\x13\x39":
                continue
            hdr = FRAME_HDR.unpack_from(d)
            fno, idx, count = hdr[4], hdr[5], hdr[6]
            if fno <= newest_done:
                continue
            ent = pending.get(fno)
            if ent is None:
                ent = pending[fno] = [hdr, [None] * count, 0]
            if ent[1][idx] is None:
                ent[1][idx] = d[FRAME_HDR.size:]
                ent[2] += 1
            if ent[2] == count:
                del pending[fno]
                for old in [f for f in pending if f < fno]:  # older incomplete: lost
                    del pending[old]
                    self.dropped += 1
                newest_done = fno
                self.link.ack(fno)
                self._deliver(hdr, b"".join(ent[1]))


def bench(args):
    try:
        from PIL import Image
    except ImportError:
        Image = None

    def decode(data, hdr, delta=False):
        if Image is None:
            return None
        if delta:
            rows = hdr[5] >> 8 if hdr[2] & 2 else (25 if hdr[2] & 1 else 20)
            data = data[(15 * rows + 7) // 8:]
        img = Image.open(io.BytesIO(data))
        img.load()
        return img.size

    link = Link(args.ip, args.udp_port)
    print("info:", link.info())

    print("\n== raw link throughput ==")
    rates = {}
    for kib in SNDBUF_STEPS:
        link.set_sndbuf(kib)
        client, server = link.tcp_throughput(4)
        rates[kib] = client
        print(f"TCP SO_SNDBUF={kib or 'default':>7} KiB: {client/1e6:5.2f} MB/s "
              f"(console side {server/1e6:5.2f} MB/s)")
    best = max(rates, key=rates.get)
    for kib in (0, best):
        link.set_sndbuf(kib)
        sent, got, retries, us, rate = link.udp_throughput(4)
        print(f"UDP SO_SNDBUF={kib or 'default':>7} KiB: sent {sent} datagrams in {us/1e3:.0f} ms "
              f"({sent*1400/us:.2f} MB/s), received {got} ({100*got/max(sent,1):.1f}%), "
              f"send retries {retries}, rx rate {rate/1e6:.2f} MB/s")
    link.set_sndbuf(best)
    print("using SO_SNDBUF", best, "KiB")

    print("\n== streaming (top screen, %d s each) ==" % args.seconds)
    for udp in (True, False):
        for q in (50, 70, 85):
            rx = Receiver(link, udp, decode)
            link.start(1, q, udp, boost=not args.no_boost)
            rx.start()
            time.sleep(args.seconds)
            frames, nbytes = rx.frames, rx.bytes  # count only the timed window
            link.stop()
            rx.join(10)
            h = rx.last_hdr
            fps = frames / args.seconds
            print(f"{'UDP' if udp else 'TCP'} q{q}: {fps:5.1f} fps, "
                  f"{nbytes / max(frames, 1) / 1024:5.1f} KiB/frame, "
                  f"{nbytes / args.seconds / 1e6:4.2f} MB/s"
                  + (f", capture {h[8]/1e3:.1f} ms, encode {h[9]/1e3:.1f} ms" if h else "")
                  + (f", dropped {rx.dropped}" if udp else ""))
    print("\ninfo:", link.info())
    link.bye()


def draw_help(pygame, surface, font, title, rows):
    """Draws a box with (keys, what they do, current value) rows, shrunk to fit a small window.
    Returns its place."""
    text = lambda s, color=(255, 255, 255): font.render(s, True, color)
    cells = [(text(k, (255, 220, 120)), text(what), text(value, (140, 220, 255))) for k, what, value in rows]
    head = text(title)
    pad, gap, line = 12, 18, font.get_linesize() + 2
    widths = [max(c[i].get_width() for c in cells) for i in range(3)]
    box = pygame.Surface((max(sum(widths) + 2 * gap, head.get_width()) + 2 * pad,
                          line * (len(cells) + 1) + 6 + 2 * pad))
    box.fill((25, 25, 30))
    pygame.draw.rect(box, (110, 110, 120), box.get_rect(), 1)
    box.blit(head, (pad, pad))
    for i, row in enumerate(cells):
        x = pad
        for cell, width in zip(row, widths):
            box.blit(cell, (x, pad + 6 + line * (i + 1)))
            x += width + gap
    w, h = surface.get_size()
    f = min(1, w / box.get_width(), h / box.get_height())
    if f < 1:
        box = pygame.transform.smoothscale(box, (int(box.get_width() * f), int(box.get_height() * f)))
    return surface.blit(box, ((w - box.get_width()) // 2, (h - box.get_height()) // 2))


class Panel:
    """The settings as a panel to click on. It keeps no settings: every frame draws the rows it is
    given and remembers where their controls are, clicks go to those.

    A row is (label, control, key, hint), a control one of
      ("switch", on, click)                   click()
      ("steps", text, step, less, more)       step(-1), step(1); less/more: whether that is possible
      ("list", value, [(value, text), ...], set) set(value), a list that opens on a click
      ("slider", value, low, high, step, set) set(value), also while dragging
      ("button", text, click)"""

    BACK, LINE, TEXT, DIM = (25, 25, 30), (110, 110, 120), (255, 255, 255), (150, 150, 160)
    KEY, ON, OFF, HOVER = (255, 220, 120), (70, 140, 210), (70, 70, 80), (45, 45, 54)
    SIZES = (22, 20, 18, 16)  # of the text; a smaller window than the last one needs is scrolled

    def __init__(self, pygame):
        self.pg, self.fonts, self.texts = pygame, {}, {}
        self.rect = pygame.Rect(0, 0, 0, 0)
        self.hits = []       # (place, function(position), a slider?)
        self.drag = None     # function(position) of the slider being moved
        self.pressed = None  # (place, function) of the button being pressed
        self.scroll = 0
        self.open = None     # label of the row whose list is open

    def text(self, size, s, color):
        key = size, s, color
        if key not in self.texts:
            if len(self.texts) > 500:
                self.texts.clear()
            if size not in self.fonts:
                self.fonts[size] = self.pg.font.SysFont(None, size)
            self.texts[key] = self.fonts[size].render(s, True, color)
        return self.texts[key]

    def press(self, pos):
        """Mouse button down: sliders move at once, buttons act when the mouse button goes up.
        (Changing the window while it is down loses mouse events.)"""
        self.drag = self.pressed = None
        for place, action, slider in self.hits:
            if place.collidepoint(pos):
                if slider:
                    action(pos)
                else:
                    self.pressed = place, action
                break

    def release(self, pos):
        """Mouse button up."""
        pressed, self.pressed, self.drag = self.pressed, None, None
        if pressed and pos and pressed[0].collidepoint(pos):
            pressed[1](pos)

    def draw(self, surface, title, rows, close, mouse):
        """mouse: position or None if it is elsewhere"""
        pg, (width, height) = self.pg, surface.get_size()
        mouse = mouse or (-1, -1)
        over, popup = mouse, None
        if self.open:
            mouse = (-1, -1)  # only the list reacts
        for size in self.SIZES:
            pad, line = size // 2, size + 5
            label_w = max(self.text(size, row[0], self.TEXT).get_width() for row in rows)
            key_w = max(self.text(size, row[2], self.KEY).get_width() for row in rows)
            control_w = size * 7
            w = label_w + control_w + key_w + 4 * pad
            h = line * (len(rows) + 2) + 2 * pad  # with the title and the hint
            if w <= width and h <= height:
                break
        w, h = min(w, width), min(h, height)
        box = self.rect = pg.Rect((width - w) // 2, (height - h) // 2, w, h)
        self.hits = []
        surface.fill(self.BACK, box)
        surface.blit(self.text(size, title, self.TEXT), (box.x + pad, box.y + pad))
        cross = pg.Rect(box.right - line - 2, box.y + 2, line, line)
        color = self.TEXT if cross.collidepoint(mouse) else self.DIM
        for a, b in ((cross.topleft, cross.bottomright), (cross.bottomleft, cross.topright)):
            a, b = (a[0] + (b[0] - a[0]) * 0.3, a[1] + (b[1] - a[1]) * 0.3), (a[0] + (b[0] - a[0]) * 0.7, a[1] + (b[1] - a[1]) * 0.7)
            pg.draw.line(surface, color, a, b, 2)
        self.hits.append((cross, lambda pos: close(), False))

        view = pg.Rect(box.x, box.y + pad + line, w, h - 2 * line - 2 * pad)
        overflow = max(0, line * len(rows) - view.h)
        self.scroll = max(0, min(overflow, self.scroll))
        hint = "more: mouse wheel" if overflow else ""
        surface.set_clip(view)
        for i, (label, control, key, about) in enumerate(rows):
            row = pg.Rect(view.x, view.y + i * line - self.scroll, w, line)
            if not row.colliderect(view):
                continue
            if row.collidepoint(mouse) and view.collidepoint(mouse):
                surface.fill(self.HOVER, row)
                hint = about
            for s, color, x in ((label, self.TEXT, row.x + pad), (key, self.KEY, row.right - pad - key_w)):
                img = self.text(size, s, color)
                surface.blit(img, img.get_rect(midleft=(x, row.centery)))
            place = pg.Rect(row.x + 2 * pad + label_w, row.y + 2, control_w, line - 4)
            self.control(surface, control, place, view, size, mouse, label)
            if label == self.open:
                popup, hint = (control, place), about
        surface.set_clip(None)
        if popup:
            self.draw_list(surface, *popup, line, size, over)
        else:
            self.open = None  # scrolled away, or the panel shows other rows
        if overflow:
            bar = max(10, view.h * view.h // (view.h + overflow))
            surface.fill(self.LINE, (box.right - 4, view.y + (view.h - bar) * self.scroll // overflow, 3, bar))
        surface.blit(self.text(size, hint, self.DIM), (box.x + pad, box.bottom - pad - line + 5))
        pg.draw.rect(surface, self.LINE, box, 1)

    def draw_list(self, surface, control, place, line, size, mouse):
        """The open list, over everything else: a click beside it only closes it."""
        pg, (_, value, choices, change) = self.pg, control
        box = pg.Rect(place.x, place.bottom + 1, place.w, line * len(choices))
        if box.bottom > surface.get_height():
            box.bottom = place.y - 1
        surface.fill(self.OFF, box)

        def pick(new):
            self.open = None
            if new != value:
                change(new)
        del self.hits[1:]  # the first one closes the panel
        for i, (new, s) in enumerate(choices):
            item = pg.Rect(box.x, box.y + i * line, box.w, line)
            if item.collidepoint(mouse) or new == value:
                surface.fill(self.LINE if item.collidepoint(mouse) else self.ON, item)
            img = self.text(size, s, self.TEXT)
            surface.blit(img, img.get_rect(midleft=(item.x + size // 2, item.centery)))
            self.hits.append((item, lambda pos, new=new: pick(new), False))
        self.hits.append((surface.get_rect(), lambda pos: pick(value), False))
        pg.draw.rect(surface, self.LINE, box, 1)

    def control(self, surface, control, place, view, size, mouse, label):
        pg, kind = self.pg, control[0]
        hit = lambda rect, action, slider=False: self.hits.append((rect.clip(view), action, slider))
        lighter = lambda color, rect: tuple(min(255, c + 25) for c in color) if rect.collidepoint(mouse) else color

        def centered(s, rect, color=self.TEXT):
            img = self.text(size, s, color)
            surface.blit(img, img.get_rect(center=rect.center))
        if kind == "switch":
            _, on, click = control
            knob = place.h
            track = pg.Rect(place.x, place.y, knob * 2, place.h)
            pg.draw.rect(surface, lighter(self.ON if on else self.OFF, place), track, border_radius=knob // 2)
            pg.draw.circle(surface, self.TEXT, (track.right - knob // 2 if on else track.x + knob // 2, track.centery), knob // 2 - 3)
            img = self.text(size, "on" if on else "off", self.TEXT if on else self.DIM)
            surface.blit(img, img.get_rect(midleft=(track.right + size // 2, place.centery)))
            hit(place, lambda pos: click())
        elif kind == "steps":
            _, s, step, less, more = control
            for rect, d, possible in ((pg.Rect(place.x, place.y, place.h, place.h), -1, less),
                                      (pg.Rect(place.right - place.h, place.y, place.h, place.h), 1, more)):
                pg.draw.rect(surface, lighter(self.OFF, rect) if possible else self.HOVER, rect, border_radius=4)
                centered("<" if d < 0 else ">", rect, self.TEXT if possible else self.LINE)
                if possible:
                    hit(rect, lambda pos, d=d: step(d))
            centered(s, place)
        elif kind == "list":
            _, value, choices, _ = control
            pg.draw.rect(surface, lighter(self.OFF, place), place, border_radius=4)
            img = self.text(size, dict(choices)[value], self.TEXT)
            surface.blit(img, img.get_rect(midleft=(place.x + size // 2, place.centery)))
            x, y, a = place.right - place.h // 2 - 2, place.centery, place.h // 5
            pg.draw.polygon(surface, self.TEXT, ((x - a, y - a // 2), (x + a, y - a // 2), (x, y + a // 2 + 1)))

            def open_list(pos):
                self.open = label
            hit(place, open_list)
        elif kind == "slider":
            _, value, low, high, step, change = control
            number = size * 2
            track = pg.Rect(place.x + 6, place.centery - 2, place.w - number - 12, 4)
            x = track.x + track.w * (value - low) // (high - low)
            pg.draw.rect(surface, self.OFF, track, border_radius=2)
            pg.draw.rect(surface, self.ON, (track.x, track.y, x - track.x, track.h), border_radius=2)
            pg.draw.circle(surface, self.TEXT, (x, track.centery), place.h // 3)
            img = self.text(size, str(value), self.TEXT)
            surface.blit(img, img.get_rect(midright=place.midright))

            def move(pos):
                f = max(0, min(1, (pos[0] - track.x) / track.w))
                new = low + round(f * (high - low) / step) * step
                if new != self.sent:
                    self.sent = new
                    change(new)

            def grab(pos):
                self.drag, self.sent = move, value
                move(pos)
            hit(pg.Rect(place.x, place.y, place.w - number, place.h), grab, True)
        elif kind == "button":
            _, s, click = control
            pg.draw.rect(surface, lighter(self.OFF, place), place, border_radius=4)
            centered(s, place)
            hit(place, lambda pos: click())


def draw_notice(pygame, surface, font, lines, area):
    """A message at the lower edge of area. Returns its place."""
    images = [font.render(s, True, (255, 220, 120) if i == 0 else (255, 255, 255)) for i, s in enumerate(lines)]
    line = font.get_linesize() + 2
    box = pygame.Surface((max(i.get_width() for i in images) + 24, line * len(images) + 20))
    box.fill((25, 25, 30))
    pygame.draw.rect(box, (110, 110, 120), box.get_rect(), 1)
    for i, image in enumerate(images):
        box.blit(image, (12, 10 + i * line))
    f = min(1, (area.w - 8) / box.get_width())
    if f < 1:
        box = pygame.transform.smoothscale(box, (int(box.get_width() * f), int(box.get_height() * f)))
    return surface.blit(box, box.get_rect(midbottom=(area.centerx, area.bottom - 4)))


def draw_gear(pygame, surface, rect, bright):
    """The button that opens the settings."""
    import math
    icon = pygame.Surface(rect.size, pygame.SRCALPHA)
    c, r = rect.w / 2, rect.w / 2
    pygame.draw.rect(icon, (25, 25, 30, 200), icon.get_rect(), border_radius=6)
    color = (255, 255, 255, 255) if bright else (200, 200, 205, 255)
    for i in range(8):
        x, y = math.cos(i * math.pi / 4), math.sin(i * math.pi / 4)
        pygame.draw.line(icon, color, (c + x * r * 0.4, c + y * r * 0.4), (c + x * r * 0.72, c + y * r * 0.72), 4)
    pygame.draw.circle(icon, color, (c, c), r * 0.52, max(3, int(r * 0.27)))
    surface.blit(icon, rect)


def viewer(args):
    try:
        import pygame
    except ImportError:
        python, folder = ("python", "venv\\Scripts\\") if os.name == "nt" else ("python3", "./venv/bin/")
        sys.exit("The viewer needs pygame-ce. Install it once in a virtual environment:\n\n"
                 f"  {python} -m venv venv\n  {folder}pip install pygame-ce\n\n"
                 f"Then always start the viewer like this:\n\n  {folder}python streaming.py")

    # Controller buttons by position, also on controllers with Nintendo's layout
    os.environ.setdefault("SDL_GAMECONTROLLER_USE_BUTTON_LABELS", "0")
    pygame.init()
    try:
        gamepads = Gamepads(pygame, args.controller)
    except (ImportError, AttributeError, pygame.error) as e:  # e.g. pygame instead of pygame-ce
        print("no controller support:", e)
        gamepads = None
    audio, audio_failed = None, False
    audio_mode = 2 if args.audio == "pcm" else 1
    volume = max(0, min(100, args.volume))

    def open_audio():
        nonlocal audio, audio_failed
        try:
            player = AudioPlayer(volume)
            player.open()
            audio, audio_failed = player, False
        except (ImportError, RuntimeError) as e:  # pygame.error and its _sdl2 relative
            print("no sound:", e)
            audio_failed = True

    if not args.no_audio:
        open_audio()
    scale = args.scale
    if not scale:
        width = 720 if args.screens == "both" and not (args.stacked or args.separate_windows) else 400
        scale = 2 if max(w for w, _ in pygame.display.get_desktop_sizes()) >= 2 * width else 1
    screens = {"top": 1, "bottom": 2, "both": 3}[args.screens]
    quality = {1: args.quality or 85, 0: args.bottom_quality or args.quality or 75}  # per screen (1 top, 0 bottom)
    udp = args.udp
    sndbuf_idx = SNDBUF_STEPS.index(args.sndbuf) if args.sndbuf in SNDBUF_STEPS else 0
    show_overlay = False
    swapped = args.swap_dpad  # D-pad <-> circle pad
    help_page = 0  # 0 none, 1 settings, 2 buttons of the console
    panel = Panel(pygame)
    help_rect = None        # place of page 2
    notice, notice_until, notice_rect = [], 0.0, None  # a message at the lower edge
    SURROUND = ["The console's sound is set to Surround", "For the best experience set the console to Stereo:",
              "System Settings > Other Settings > Sound", "(click to close)"]
    BLOCKED = ["Remote control is not available", "InputRedirection is probably on. Turn it off on the console:",
               "Rosalina menu > Miscellaneous options", "(click to close)"]
    remote_state = 0        # as last seen: 0 off, 1 active, 2 blocked
    mouse_taken = False     # the pressed mouse button belongs to the panel, it is not the stylus
    show_gear = not args.no_gear
    mouse_moved = 0.0       # when, near the top of the top screen: the gear shows for a while
    codecs = {1: CODECS.index(args.top_codec), 0: CODECS.index(args.bottom_codec)}
    try:
        import av  # noqa: F401
        have_h264 = True
    except ImportError:
        have_h264 = False
        if max(codecs.values()) >= 2:
            print("H.264 needs PyAV (pip install av): using JPEG+ instead")
            codecs = {scr: min(c, 1) for scr, c in codecs.items()}
    auto_q = not args.no_auto_quality
    core2 = not args.no_core2
    max_fps = {1: args.top_fps, 0: args.bottom_fps}
    control = not args.no_control
    smooth = not args.no_smooth
    neutral = input_state()
    last_input, last_input_time = neutral, 0.0

    # Both screens: "stacked", "side" (side by side) or "separate" (one window each)
    arrangement = "separate" if args.separate_windows else ("stacked" if args.stacked else "side")
    ARRANGEMENTS = ["side", "separate", "stacked"]
    bottom_win = None  # (Window, Renderer) of the bottom screen in "separate" mode

    def set_caption():
        pygame.display.set_caption(("Telescope3DS - top screen" if bottom_win else "Telescope3DS") +
                                   " - H: help" + ("" if control else ", remote control off (Tab)"))

    def focus_main_window():
        try:
            from pygame._sdl2.video import Window
            Window.from_display_module().focus()
        except (ImportError, AttributeError, pygame.error):
            pass

    def layout():
        nonlocal bottom_win
        separate = screens == 3 and arrangement == "separate"
        merged = bottom_win is not None and not separate
        if separate and bottom_win is None:
            from pygame._sdl2.video import Window, Renderer
            win = Window("3DS bottom screen", size=(320 * scale, 240 * scale))
            bottom_win = (win, Renderer(win))
        elif bottom_win is not None:
            if not separate:
                # It may have the keyboard focus: without a window that has it, keys are lost (and macOS beeps)
                focus_main_window()
                bottom_win[0].destroy()
                bottom_win = None
            else:
                bottom_win[0].size = (320 * scale, 240 * scale)
        if screens == 3 and arrangement == "side":
            w, h = 720, 240
        elif screens == 3 and arrangement == "stacked":
            w, h = 400, 480
        else:
            w, h = (400 if screens != 2 else 320), 240
        set_caption()
        surface = pygame.display.set_mode((w * scale, h * scale))
        if merged:
            focus_main_window()
        return surface

    canvases = {}  # screen -> unrotated image (240 x 400|320) the changed blocks are pasted onto
    # Split mode: a screen is shown once both parts of an image (same image number) arrived, so
    # a late part (e.g. a Wi-Fi stall between the two) never shows half an old and half a new
    # image. The console always completes an image (a part that did not change: header bit2 of
    # the other part, or an empty one); PART_WAIT only matters with older firmware.
    PART_WAIT = 0.25
    pending = {}  # screen -> [image number, parts received, arrival of the first, header]
    decoders = {}  # screen -> JpegPlus or H264
    need_key = set()  # screens that wait for a key frame, after an error
    canvas_lock = threading.Lock()  # canvases/pending: receiver thread and main loop

    def render(screen):
        surf = pygame.transform.rotate(canvases[screen], 90)
        if scale != 1:
            surf = pygame.transform.scale(surf, (surf.get_width() * scale, surf.get_height() * scale))
        return surf

    def flush_pending(now):
        """Main loop: show screens whose second part did not come in time."""
        with canvas_lock:
            for scr, p in list(pending.items()):
                if now - p[2] >= PART_WAIT:
                    del pending[scr]
                    surf = render(scr)
                    with rx.lock:
                        rx.latest[scr] = (surf, p[3])

    def decode(data, hdr, delta=False):
        with canvas_lock:
            return decode_locked(data, hdr, delta)

    def decode_codec(screen, hdr, data):
        """A frame of another codec (0x44), always the whole screen. False: nothing to show."""
        codec, height = hdr[5], 400 if screen else 320
        if screen in need_key and not hdr[6] & 1:
            return False
        kind = H264 if codec == 2 else JpegPlus
        try:
            if not isinstance(decoders.get(screen), kind) or hdr[6] & 1 and screen in need_key:
                decoders[screen] = H264() if codec == 2 else JpegPlus(height)
            need_key.discard(screen)
            if codec == 2:
                w, h, rgb = decoders[screen].decode(data)
                canvases[screen] = pygame.image.frombuffer(rgb, (w, h), "RGB")
                return True
            jpeg, blocks = decoders[screen].decode(data)
            image = pygame.image.load(io.BytesIO(jpeg), "frame.jpg") if jpeg else None
            if blocks is None:
                canvases[screen] = image
            elif image:
                canvases[screen].blits([(image, (x, y), (fx, fy, 16, 16)) for x, y, fx, fy in blocks], doreturn=False)
            return True
        except Exception as e:  # damaged, or the key frame is missing: PyAV's errors have no common base here
            print(f"{'top' if screen else 'bottom'} screen: {e}; asking for a new image")
            need_key.add(screen)
            link.request_full_frames()
            return False

    def decode_locked(data, hdr, delta):
        screen = hdr[2] & 1
        full_rows = 25 if screen else 20  # 16-pixel rows of the (unrotated) image
        part = bool(hdr[2] & 2)
        if part:  # a part of the screen (split mode): MCU rows first .. first + rows
            first, rows = hdr[5] & 0xFF, hdr[5] >> 8
            seq, half = hdr[6], (0 if first == 0 else 1)
        else:
            first, rows = 0, full_rows
        shown = None  # an image to show now, before this one is pasted
        p = pending.get(screen)
        if p is not None and (not part or p[0] != seq or half in p[1]):
            # another image starts: show the pending one as it is
            del pending[screen]
            shown = render(screen)
            p = None
        canvas = canvases.get(screen)
        if hdr[1] == 0x44:
            if decode_codec(screen, hdr, data):
                return render(screen)
            return shown
        if delta:
            # Bitmap of the blocks (15 per row), then a JPEG of the set ones, in order
            nblocks = 15 * rows
            nbm = (nblocks + 7) // 8
            if canvas is None:
                link.request_full_frames()
                return shown
            bm = data[:nbm]
            blits, i, y0 = [], 0, first * 16
            strip = pygame.image.load(io.BytesIO(data[nbm:]), "frame.jpg") if len(data) > nbm else None
            for b in range(nblocks if strip else 0):  # no JPEG: this part did not change
                if bm[b >> 3] >> (b & 7) & 1:
                    blits.append((strip, ((b % 15) * 16, y0 + (b // 15) * 16), ((i % 15) * 16, (i // 15) * 16, 16, 16)))
                    i += 1
            canvas.blits(blits, doreturn=False)
        elif rows == full_rows:
            canvas = pygame.image.load(io.BytesIO(data), "frame.jpg")
            canvases[screen] = canvas
        else:
            if canvas is None:
                canvas = canvases[screen] = pygame.Surface((240, full_rows * 16))
            canvas.blit(pygame.image.load(io.BytesIO(data), "frame.jpg"), (0, first * 16))
        if part:
            if p is None:
                p = pending[screen] = [seq, set(), time.time(), hdr]
            p[1].add(half)
            p[3] = hdr
            if len(p[1]) < 2 and not hdr[2] & 4:  # bit2: the other part did not change
                return shown  # wait for the other part
            del pending[screen]
        return render(screen)

    # Remote control: keys by their place (scancode), named by what a US keyboard has there
    BUTTON_KEYS = (("I", "X"), ("J", "Y"), ("K", "B"), ("L", "A"), ("Q", "L"), ("E", "R"), ("1", "ZL"), ("3", "ZR"),
                   ("RETURN", "START"), ("BACKSPACE", "SELECT"))
    ARROWS = ("LEFT", "RIGHT", "DOWN", "UP")  # D-pad, with Shift: C-stick
    place = lambda name: getattr(pygame, "KSCAN_" + name)
    console_places = {place(name) for name in [key for key, _ in BUTTON_KEYS] + [*"WASD", *ARROWS, "HOME"]}

    def key_names():
        """US letter -> the letter that the user's keyboard has at that place."""
        names = {}
        try:
            # pygame only translates letters to places: ask for all letters (Latin, Greek, Cyrillic)
            places = type(pygame.key.get_pressed())(range(512))
            for c in [*range(ord("a"), ord("z") + 1), *range(0xDF, 0x250), *range(0x370, 0x530)]:
                names.setdefault(places[c], chr(c).upper())
        except (TypeError, IndexError, ValueError):
            pass
        return {c: names.get(place(c), c) for c in "ABCDEFGHIJKLMNOPQRSTUVWXYZ"}

    def viewer_key(ev):
        """The key of a viewer shortcut: the letter on it, or if that is not Latin, by its place."""
        code = getattr(ev, "scancode", 0)
        if 127 < ev.key < 1 << 30 and pygame.KSCAN_A <= code <= pygame.KSCAN_Z:
            return pygame.K_a + code - pygame.KSCAN_A
        return ev.key

    def read_controls():
        """Keyboard and mouse as the console's controls (input_state)."""
        pressed = pygame.key.get_pressed()
        k = lambda name: tuple.__getitem__(pressed, place(name))  # by place; pressed[...] goes by letter
        shift = k("LSHIFT") or k("RSHIFT")
        buttons = [b for key, b in BUTTON_KEYS if k(key)] + [a for a in ARROWS if k(a) and not shift]

        def stick(left, right, down, up):
            x, y = k(right) - k(left), k(up) - k(down)
            return (x * 0.7071, y * 0.7071) if x and y else (x, y)
        touch = None
        if pygame.mouse.get_pressed()[0] and pygame.mouse.get_focused() and not mouse_taken and help_page != 1:
            mx, my = pygame.mouse.get_pos()
            focused = getattr(pygame.mouse, "get_window", lambda: None)()  # pygame-ce only
            if bottom_win is None and screens & 2:
                bx, by = (0, 0) if screens == 2 else ((400, 0) if arrangement == "side" else (40, 240))
                touch = (mx / scale - bx, my / scale - by)
            elif bottom_win is not None and focused is bottom_win[0]:
                touch = (mx / scale, my / scale)
            if touch and not (0 <= touch[0] < 320 and 0 <= touch[1] < 240):
                touch = None
        circle, cstick = stick("A", "D", "S", "W"), stick(*ARROWS) if shift else (0, 0)
        home = bool(k("HOME"))
        if gamepads:
            pad_buttons, pad_circle, pad_cstick, pad_home = gamepads.read()
            buttons += pad_buttons
            circle, cstick = circle if circle != (0, 0) else pad_circle, cstick if cstick != (0, 0) else pad_cstick
            home = home or pad_home
        if swapped:
            buttons, circle = swap_dpad(buttons, circle)
        return input_state(buttons, touch, circle, cstick, home)

    window = layout()
    font = pygame.font.SysFont(None, 22)

    console_build = ""

    def connect():
        nonlocal console_build
        l = Link(args.ip, args.udp_port)
        found = re.search(r"\bbuild=(\S+)", l.info())
        console_build = found[1] if found else "before 1.0.0-3"  # older modules do not say
        print(f"module on the console: {console_build}")
        if SNDBUF_STEPS[sndbuf_idx]:
            l.set_sndbuf(SNDBUF_STEPS[sndbuf_idx])
        return l

    def restart():
        nonlocal rx
        if rx:
            link.stop()
            rx.join(10)
        rx = Receiver(link, udp, decode)
        rx.playout = Playout() if smooth else None
        with canvas_lock:
            canvases.clear()
            pending.clear()
            decoders.clear()
            need_key.clear()
        link.set_codecs(codecs[1], codecs[0], not args.no_core0)
        link.start(screens, quality[1], udp, boost=not args.no_boost, delta=not args.no_delta,
                   bottom_quality=quality[0], single_encoder=args.single_encoder, split=not args.no_split)
        if auto_q:
            link.set_auto_quality(True, args.min_quality, args.quality_steps)
        if args.bottom_min_fps:
            link.set_bottom_min_fps(args.bottom_min_fps)
        for scr in (0, 1):
            link.set_max_fps(scr, max_fps[scr])
        link.set_core2(core2)
        link.set_dma(not args.no_dma)
        link.report_remote_control()
        link.set_chroma_quality(args.chroma_quality)
        if audio:
            rx.audio = audio
            audio.last_frame = None
            link.set_audio(audio_mode)
        rx.start()

    # The console drops Wi-Fi while asleep (lid closed): if the stream stops
    # (the console sends a keep-alive every 0.5 s even for still screens), reconnect.
    STALL_SECONDS, RETRY_SECONDS = 3.0, 2.0
    reconnecting, next_retry = False, 0.0

    def drop_connection():
        nonlocal reconnecting, next_retry
        if not reconnecting:
            print("connection lost, reconnecting...")
        reconnecting, next_retry = True, 0.0
        try:
            link.ctrl.close()
            if link.udp:
                link.udp.close()
        except OSError:
            pass

    def button_rows():
        onoff = lambda v: "on" if v else "off"
        n = key_names()
        keys = lambda letters, sep=" ": sep.join(n[c] for c in letters)
        title, names = gamepads and gamepads.names() or ("no controller connected", {})
        pad = lambda *buttons: "  ".join(names[b] for b in buttons) if names else ""
        sticks = ("D-pad", "left stick", "right stick") if names else ("", "", "")
        mac = sys.platform == "darwin"
        return f"Button mapping{'' if control else ' (remote control is off, Tab: on)'} (Shift + H: close)", [
            ("Keyboard", "Console", title),
            (keys("WASD"), "D-pad" if swapped else "circle pad", sticks[1]),
            ("Arrows", "circle pad" if swapped else "D-pad", sticks[0]),
            ("Shift + arrows", "C-stick", sticks[2]),
            (keys("LK", "  "), "A  B", pad("A", "B")), (keys("IJ", "  "), "X  Y", pad("X", "Y")),
            (keys("QE", "  "), "L  R", pad("L", "R")), ("1  3", "ZL  ZR", pad("ZL", "ZR")),
            ("Return", "START", pad("START")), ("Delete" if mac else "Backspace", "SELECT", pad("SELECT")),
            ("Home, Fn+Left" if mac else "Home", "HOME", pad("HOME")),
            ("Mouse", "stylus, on the bottom screen", ""),
            ("Tab", "remote control on/off", onoff(control)),
            ("F3", "swap D-pad and circle pad", onoff(swapped))]

    def set_page(page):
        nonlocal help_page
        help_page = page

    def change(what, step=1, value=None):
        """Changes a setting: one step (1 or -1), or to a value."""
        nonlocal control, swapped, screens, udp, scale, arrangement, show_overlay, auto_q, core2, smooth, volume, audio, window, show_gear
        if what == "control":
            control = not control
            set_caption()
            if not control:
                link.send_input(neutral)
        elif what == "swap":
            swapped = not swapped
        elif what in ("top fps", "bottom fps"):
            scr = 1 if what == "top fps" else 0
            if step < 0:
                max_fps[scr] = max([f for f in FPS_STEPS if f < max_fps[scr]] or [FPS_STEPS[0]])
            else:
                max_fps[scr] = min([f for f in FPS_STEPS if f > max_fps[scr]] or [60])
            link.set_max_fps(scr, max_fps[scr])
        elif what in ("top quality", "bottom quality"):
            scr = 1 if what == "top quality" else 0
            quality[scr] = max(5, min(100, quality[scr] + 5 * step if value is None else value))
            link.set_quality(quality[scr], screen=scr)
        elif what in ("top codec", "bottom codec"):
            codecs[1 if what == "top codec" else 0] = value
            link.set_codecs(codecs[1], codecs[0], not args.no_core0)
        elif what == "screens":
            order = [3, 1, 2]
            screens = order[(order.index(screens) + step) % 3] if value is None else value
            link.set_screens(screens)
            window = layout()
        elif what == "layout":
            arrangement = value or ARRANGEMENTS[(ARRANGEMENTS.index(arrangement) + step) % len(ARRANGEMENTS)]
            window = layout()
        elif what == "size":
            scale = max(1, min(4, scale + step))
            window = layout()
            restart()
        elif what == "transport":
            udp = not udp
            restart()
        elif what == "gear":
            show_gear = not show_gear
        elif what == "status":
            show_overlay = not show_overlay
        elif what == "auto quality":
            auto_q = not auto_q
            link.set_auto_quality(auto_q, args.min_quality, args.quality_steps)
        elif what == "core 2":
            core2 = not core2
            link.set_core2(core2)
        elif what == "smooth":
            smooth = not smooth
            rx.playout = Playout() if smooth else None
        elif what == "volume":
            volume = max(0, min(100, volume + 10 * step if value is None else value))
            if audio:
                audio.volume = volume
        elif what == "sound" and audio:
            rx.audio = None
            audio.close()
            audio = None
            link.set_audio(0)
        elif what == "sound":
            open_audio()
            if audio:
                rx.audio = audio
                link.set_audio(audio_mode)
        elif what == "info":
            link.send(b"\x26")

    KEYS = {pygame.K_TAB: "control", pygame.K_m: "sound", pygame.K_v: "volume", pygame.K_r: "top fps",
            pygame.K_f: "bottom fps", pygame.K_t: "top quality", pygame.K_g: "bottom quality",
            pygame.K_x: "screens", pygame.K_n: "layout", pygame.K_b: "size",
            pygame.K_F3: "swap"}
    if args.expert:
        KEYS |= {pygame.K_y: "auto quality", pygame.K_p: "smooth", pygame.K_c: "core 2", pygame.K_u: "transport", pygame.K_o: "status", pygame.K_F2: "info"}

    def setting_rows():
        """The rows of the panel."""
        def switch(what, on):
            return "switch", bool(on), lambda: change(what)

        def steps(what, text, less=True, more=True):
            return "steps", text, lambda d: change(what, d), less, more

        def choice(what, value, choices):
            return "list", value, choices, lambda v: change(what, value=v)

        def slider(what, value, low):
            return "slider", value, low, 100, 5, lambda v: change(what, value=v)

        def limit(what, scr):
            fps = max_fps[scr]
            return steps(what, f"{fps} fps" if fps < 60 else "no limit", fps > FPS_STEPS[0], fps < 60)
        old = [(0, "JPEG")] if args.expert or 0 in codecs.values() else []
        formats = old + [(1, "JPEG+")] + ([(2, "H.264")] if have_h264 else [])
        top_formats = ([(3, "automatic")] if have_h264 else []) + formats
        format_hint = "H.264: smallest" if have_h264 else "H.264 needs: pip install av"
        q = "max. quality" if auto_q else "quality"
        expert = [
            ("Automatic quality", switch("auto quality", auto_q), "Y", "lowers the quality on slow Wi-Fi"),
            ("Smooth motion", switch("smooth", smooth), "P", "even motion, about 10 ms more delay"),
            ("Core 2", switch("core 2", core2), "C", "encode there too while it is free"),
            ("UDP", switch("transport", udp), "U", "instead of TCP, loses images"),
            ("Status texts", switch("status", show_overlay), "O", "frame rates, data rate and so on")] if args.expert else []
        return [
            ("Remote control", switch("control", control), "Tab", "keys, mouse, controllers go to the console"),
            ("Swap D-pad / circle", switch("swap", swapped), "F3", "arrows and WASD, D-pad and left stick"),
            ("Sound", switch("sound", audio), "M", "no sound device found" if audio_failed else f"about {131 if audio_mode == 2 else 35} KB/s"),
            ("Volume", slider("volume", volume, 0), "V  Shift+V", "of the sound in this viewer"),
            ("Top: frame rate", limit("top fps", 1), "R  Shift+R", "lower: sharper on slow Wi-Fi"),
            ("Top: " + q, slider("top quality", quality[1], 5), "T  Shift+T", "of the images"),
            ("Top: format", choice("top codec", codecs[1], top_formats), "",
             "JPEG+, on slow Wi-Fi H.264" if codecs[1] == 3 else format_hint),
            ("Bottom: frame rate", limit("bottom fps", 0), "F  Shift+F", "lower: more room for the top screen"),
            ("Bottom: " + q, slider("bottom quality", quality[0], 5), "G  Shift+G", "of the images"),
            ("Bottom: format", choice("bottom codec", codecs[0], formats), "", format_hint),
            ("Screens", choice("screens", screens, [(3, "both"), (1, "top"), (2, "bottom")]), "X", "which ones to show"),
            ("Layout", choice("layout", arrangement, [("side", "side by side"), ("stacked", "stacked"),
                                                      ("separate", "2 windows")]), "N", "of both screens"),
            ("Window size", steps("size", f"{scale}x", scale > 1, scale < 4), "B  Shift+B", "1x: the console's pixels"),
            *expert,
            ("Gear icon", switch("gear", show_gear), "", "opens this panel; off: only with H"),
            ("Button mapping", ("button", "show", lambda: set_page(2)), "Shift+H", "of keyboard and controller")]

    def main_mouse():
        """Mouse position in the main window, or None."""
        if not pygame.mouse.get_focused():
            return None
        if bottom_win is not None and getattr(pygame.mouse, "get_window", lambda: None)() is bottom_win[0]:
            return None
        return pygame.mouse.get_pos()

    def gear():
        """Place of the button that opens the settings, or None."""
        if not show_gear or help_page or time.time() - mouse_moved > 2 or screens == 2:
            return None  # over the bottom screen it would be in the way of the stylus
        return pygame.Rect(400 * scale - 36, 4, 32, 32)

    def mouse_press(pos):
        """True: the click is for the viewer, not for the console."""
        nonlocal notice_until
        if notice_rect and notice_rect.collidepoint(pos):
            notice_until = 0.0
            return True
        place = gear()
        if place and place.collidepoint(pos):
            set_page(1)
        elif help_page == 2 and help_rect and help_rect.collidepoint(pos):
            set_page(1)
        elif help_page == 1:  # no stylus at all while it is open
            if not reconnecting or panel.hits[0][0].collidepoint(pos):  # the first one closes it
                panel.press(pos)
        else:
            return False
        return True

    def surround_active():
        """Is the console's sound set to surround? (before the streamer switches it to stereo)"""
        try:
            found = re.search(r" dspOutput=(\w+),(\w+)", link.info())  # older firmware does not say
        except (OSError, AssertionError, UnicodeDecodeError):
            return False
        return bool(found) and "2" in found.groups()

    link = connect()
    if audio and surround_active():
        notice, notice_until = SURROUND, time.time() + 15
        print("The console's sound is set to Surround; Stereo is better for streaming: "
              "System Settings > Other Settings > Sound")
    rx = None
    restart()
    clock = pygame.time.Clock()
    stat_t, stat_frames, stat_bytes, fps, mbps = time.time(), 0, 0, 0.0, 0.0
    stat_screen = {0: 0, 1: 0}
    screen_fps = {0: 0.0, 1: 0.0}
    running = True
    while running:
        now = time.time()
        if not reconnecting and (not rx.is_alive() or now - rx.last_frame_time > STALL_SECONDS):
            drop_connection()
        if reconnecting and now >= next_retry:
            try:
                link = connect()
                rx = None
                restart()
                reconnecting = False
                print("reconnected")
            except OSError:
                next_retry = now + RETRY_SECONDS

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif gamepads and ev.type in (pygame.CONTROLLERDEVICEADDED, pygame.CONTROLLERDEVICEREMOVED):
                gamepads.refresh()
            elif ev.type == getattr(pygame, "WINDOWCLOSE", -1) and bottom_win is not None and \
                    getattr(ev, "window", None) is bottom_win[0]:
                arrangement = "side"  # closing the bottom window: back to one window
                window = layout()
            elif ev.type in (pygame.MOUSEBUTTONDOWN, pygame.MOUSEBUTTONUP, pygame.MOUSEMOTION):
                here = bottom_win is None or getattr(ev, "window", None) is not bottom_win[0]
                try:
                    if ev.type == pygame.MOUSEMOTION:
                        near = here and ev.pos[0] < 400 * scale and ev.pos[1] < 60 * scale
                        mouse_moved = time.time() if near else 0.0
                        if panel.drag and not reconnecting:
                            panel.drag(ev.pos)
                    elif ev.button == 1 and ev.type == pygame.MOUSEBUTTONDOWN:
                        mouse_taken = here and mouse_press(ev.pos)
                    elif ev.button == 1:
                        mouse_taken = False
                        panel.release(ev.pos if here else None)
                except OSError:
                    drop_connection()
            elif ev.type == pygame.MOUSEWHEEL:
                panel.scroll -= ev.y * 30
            elif ev.type == pygame.KEYDOWN and (
                    not reconnecting or viewer_key(ev) in (pygame.K_ESCAPE, pygame.K_h, pygame.K_F1)):
              try:
                k = viewer_key(ev)
                shift = bool(getattr(ev, "mod", 0) & pygame.KMOD_SHIFT)
                if getattr(ev, "mod", 0) & (pygame.KMOD_CTRL | pygame.KMOD_ALT | pygame.KMOD_META):
                    pass  # a shortcut of the system
                elif control and getattr(ev, "scancode", 0) in console_places:
                    pass  # a button of the console, see read_controls
                elif k == pygame.K_ESCAPE:
                    if help_page:
                        help_page = 0
                    else:
                        running = False
                elif k in (pygame.K_h, pygame.K_F1):
                    page = 2 if shift else 1
                    help_page = 0 if help_page == page else page
                elif k in KEYS:
                    change(KEYS[k], -1 if shift else 1)
              except OSError:
                drop_connection()

        if control and not reconnecting:
            state = read_controls()
            if state != last_input or (state != neutral and time.time() - last_input_time >= 0.2):
                last_input, last_input_time = state, time.time()
                try:
                    link.send_input(state)
                except OSError:
                    drop_connection()

        if link.remote_state != remote_state:
            remote_state = link.remote_state
            if remote_state == 2:
                notice, notice_until = BLOCKED, time.time() + 15
                print("Remote control is not available: InputRedirection is probably on (Rosalina menu)")
            elif notice is BLOCKED:
                notice_until = 0.0

        flush_pending(time.time())
        next_due = rx.show_due(time.time())
        with rx.lock:
            latest = dict(rx.latest)

        now = time.time()
        if now - stat_t >= 1.0:
            dt = now - stat_t
            fps = (rx.frames - stat_frames) / dt
            mbps = (rx.bytes - stat_bytes) / dt / 1e6
            for scr in (0, 1):
                screen_fps[scr] = (rx.screen_frames[scr] - stat_screen[scr]) / dt
                stat_screen[scr] = rx.screen_frames[scr]
            stat_t, stat_frames, stat_bytes = now, rx.frames, rx.bytes
        if rx.info_text:
            print("info:", rx.info_text)
            rx.info_text = None

        def label(surface, txt, pos):
            img = font.render(txt, True, (255, 255, 255), (40, 40, 40))
            surface.blit(img, (pos[0], pos[1] if pos[1] >= 0 else surface.get_height() + pos[1] - img.get_height()))

        def screen_label(scr):
            ent = latest.get(scr)
            h = ent[1] if ent else None
            if auto_q:
                txt = f"{'top' if scr else 'bottom'}  {screen_fps[scr]:4.1f} fps  q{h[3] if h else '-'} (auto, max {quality[scr]})"
            else:
                txt = f"{'top' if scr else 'bottom'}  {screen_fps[scr]:4.1f} fps  q{quality[scr]}"
                if h and h[3] != quality[scr]:
                    txt += f" (sent q{h[3]})"  # the console lowered it: frame too big
            if max_fps[scr] < 60:
                txt += f"  max {max_fps[scr]} fps"
            if ent:
                name = CODECS[h[5]] + " " if h[1] == 0x44 else ""
                txt += f"  {name}{h[7]/1024:.0f} KiB  enc {h[9]/1e3:.1f} ms"
            return txt

        separate = bottom_win is not None
        window.fill((0, 0, 0))
        top_pos = (0, 0)
        if screens == 2:
            bottom_pos = (0, 0)
        elif arrangement == "side":
            bottom_pos = (400 * scale, 0)
        else:
            bottom_pos = (40 * scale, 240 * scale)
        if screens & 1 and 1 in latest:
            window.blit(latest[1][0], top_pos)
        if screens & 2 and 0 in latest and not separate:
            window.blit(latest[0][0], bottom_pos)

        if show_overlay:
            if screens & 1:
                label(window, screen_label(1), (2, 2))
            if screens & 2 and not separate:
                label(window, screen_label(0), (bottom_pos[0] + 2, bottom_pos[1] + 2))
            txt = (f"{'UDP' if udp else 'TCP'}  {fps:4.1f} fps  {mbps:4.2f} MB/s  "
                   f"sndbuf {SNDBUF_STEPS[sndbuf_idx] or 'def'}")
            if screens == 3:
                txt += f"  core 2 {'when free' if core2 else 'off'}"
            if not udp and not args.no_delta and rx.frames:
                txt += f"  {100 * rx.delta_frames / rx.frames:.0f}% block frames"
            if udp:
                txt += f"  lost {rx.dropped}"
            if audio:
                txt += f"  sound {volume}% {1000 * audio.buffered():.0f} ms"
            if not smooth:
                txt += "  not smoothed"
            if not control:
                txt += "  remote control off"
            txt += f"  {console_build}"
            if not help_page:
                txt += "  H: help"
            if reconnecting:
                txt = "reconnecting...  " + txt
            label(window, txt, (2, -2))
        elif reconnecting:
            label(window, "reconnecting...", (2, -2))
        if help_page == 1:
            panel.draw(window, "Settings", setting_rows(), lambda: set_page(0), main_mouse())
        elif gear():
            draw_gear(pygame, window, gear(), gear().collidepoint(main_mouse() or (-1, -1)))
        if help_page != 1:
            panel.open = None
        if help_page == 2:
            help_rect = draw_help(pygame, window, font, *button_rows())
        notice_rect = None
        if not help_page and time.time() < notice_until:
            notice_rect = draw_notice(pygame, window, font, notice,
                                      pygame.Rect(0, 0, (400 if screens & 1 else 320) * scale, 240 * scale))

        if separate:
            from pygame._sdl2.video import Texture
            win, ren = bottom_win
            surf = pygame.Surface(win.size)
            if 0 in latest:
                surf.blit(latest[0][0], (0, 0))
            if show_overlay:
                label(surf, screen_label(0), (2, 2))
            ren.clear()
            Texture.from_surface(ren, surf).draw()
            ren.present()
        pygame.display.flip()
        # Redraw at 120 Hz, or exactly when the next image is due
        wait = 1 / 120 if next_due is None else min(1 / 120, next_due - time.time())
        if wait > 0:
            time.sleep(wait)

    if not reconnecting:
        try:
            link.stop()
            rx.join(3)
        except OSError:
            pass
    link.bye()
    if audio:
        audio.close()
    pygame.quit()


def main():
    expert = "--expert" in sys.argv[1:]
    p = argparse.ArgumentParser(description=__doc__ + (EXPERT_DOC if expert else ""), allow_abbrev=False,
                                formatter_class=argparse.RawDescriptionHelpFormatter)

    def advanced(*names, help, **kw):
        """An option that --help lists only together with --expert. It always works."""
        p.add_argument(*names, help=help if expert else argparse.SUPPRESS, **kw)
    p.add_argument("--ip", help="address of the console, shown by the Telescope3DS app (default: search for it)")
    p.add_argument("--expert", action="store_true",
                   help="more settings and keys (automatic quality, smooth motion, core 2, UDP, status texts); with --help: also the advanced options")
    advanced("--udp-port", type=int, default=4958, help="local UDP port for frames")
    advanced("--udp", action="store_true", help="receive frames over UDP instead of TCP (lossy)")
    advanced("--tcp", action="store_true", help="(default) receive frames over TCP")
    p.add_argument("-q", "--quality", type=int, default=0,
             help="image quality (default: top 85, bottom 75; with automatic quality the upper limit)")
    p.add_argument("--screens", choices=["top", "bottom", "both"], default="both",
                   help="screens to show (default both)")
    p.add_argument("--stacked", action="store_true", help="both screens: top above bottom instead of next to each other")
    p.add_argument("--side-by-side", action="store_true", help=argparse.SUPPRESS)  # the default; kept for old command lines
    p.add_argument("--separate-windows", action="store_true", help="both screens: one window each")
    p.add_argument("--bottom-quality", type=int, default=0, help="image quality of the bottom screen (default: -q)")
    p.add_argument("--top-codec", choices=CODECS, default="auto",
                   help="image format of the top screen (default auto: jpeg+, on slow Wi-Fi h264); h264 needs PyAV (pip install av)")
    p.add_argument("--bottom-codec", choices=CODECS[:3], default="h264", help="image format of the bottom screen (default h264, without PyAV jpeg+)")
    advanced("--chroma-quality", type=int, default=0,
             help="JPEG quality of the color channels, at most (default: as -q); e.g. 65: ~8%% smaller "
                        "frames, slightly less color detail")
    p.add_argument("--top-fps", type=int, default=60, help="top screen: at most this many frames/s (default 60 = no limit)")
    p.add_argument("--bottom-fps", type=int, default=30, help="bottom screen: the same (default 30)")
    p.add_argument("--no-control", action="store_true",
                   help="start with remote control off (key Tab): keyboard, mouse and game controllers don't reach the console")
    p.add_argument("--control", action="store_true", help=argparse.SUPPRESS)  # the default; kept for old command lines
    p.add_argument("--swap-dpad", action="store_true",
                   help="remote control: swap the D-pad and the circle pad (key F3)")
    p.add_argument("--controller", choices=["xbox", "playstation", "nintendo"],
                   help="button names to show in the help, if the detected kind of controller is wrong")
    p.add_argument("--no-audio", action="store_true", help="start without the console's sound (key M)")
    advanced("--audio", nargs="?", const="adpcm", default="adpcm", choices=["adpcm", "pcm"],
             help="how to send the sound: compressed (default, about 35 KB/s) or pcm (131 KB/s)")
    p.add_argument("--volume", type=int, default=50, help="volume of the sound, 0-100 (default 50; key V)")
    p.add_argument("--no-gear", action="store_true", help="never show the gear icon that opens the settings (key H does, too)")
    advanced("--no-delta", action="store_true", help="always send whole frames (no changed-block updates)")
    advanced("--no-split", action="store_true",
             help="never split the top screen between two encoders (by default it is, while core 2 is free)")
    advanced("--single-encoder", action="store_true",
             help="both screens: encode both on core 3, leaving core 1 to the console's network stack")
    advanced("--no-core2", action="store_true",
             help="both screens: keep the bottom screen's encoder on core 1 (by default it uses core 2 "
                        "while no game thread does)")
    advanced("--no-core0", action="store_true", help="jpeg+ and h264: never encode on core 0, the game's main core")
    advanced("--no-dma", action="store_true",
             help="copy the screens with the CPU instead of DMA from the game's process (diagnostic, slower)")
    advanced("--no-auto-quality", action="store_true",
                   help="fixed quality (by default the console lowers it when the Wi-Fi link can't keep up)")
    p.add_argument("--auto-quality", action="store_true", help=argparse.SUPPRESS)  # the default; kept for old command lines
    advanced("--no-smooth", action="store_true",
                   help="show images as soon as they arrive (less delay) instead of evenly (key P)")
    advanced("--quality-steps", action="store_true",
             help="the older automatic quality: steps of 5 every 500 ms, not a size budget per frame")
    advanced("--min-quality", type=int, default=30, help="automatic quality: lowest quality (default 30)")
    advanced("--bottom-min-fps", type=int, default=15,
             help="both screens: bottom screen priority below this frame rate (default 15, 0 = off)")
    advanced("--sndbuf", type=int, default=0, help="console TCP send buffer in KiB, from the next connection on (default: 16, set by the console; more overflows its Wi-Fi queue: lost packets, freezes)")
    p.add_argument("--scale", type=int, default=0, help="window size: 1-4 (default 2, or 1 if that is too wide for the display)")
    advanced("--no-boost", action="store_true", help="don't switch the CPU to 804 MHz")
    advanced("--bench", action="store_true", help="headless benchmark")
    advanced("--seconds", type=int, default=5, help="--bench: seconds per streaming run")
    args = p.parse_args()
    if not (1 <= args.top_fps <= 255 and 1 <= args.bottom_fps <= 255):
        p.error("--top-fps and --bottom-fps must be 1 to 255")
    if not args.ip:
        args.ip = find_console()
    if args.bench:
        bench(args)
    else:
        viewer(args)


if __name__ == "__main__":
    main()
