#!/usr/bin/env python3
"""Does the automatic format of the top screen (JPEG+ / H.264) follow the speed of the link? Live, while a game runs:
reads at full speed, then slowly (as if the Wi-Fi were bad), then at full speed again.

  python3 tests/stream_auto_format.py --ip 192.168.1.20 [--slow 500] [--times 10 20 45]"""
import argparse, os, socket, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stream_codecs import CODECS, Link, Meter  # noqa: E402

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--ip", required=True)
p.add_argument("--slow", type=int, default=500, help="KB/s")
p.add_argument("--times", type=float, nargs=3, default=[10, 20, 45])
a = p.parse_args()
link, limit = Link(a.ip, 4958), [0]
link.ctrl.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32768)
plain, credit = link._recv_exact, [time.time()]


def slow(n):  # a token bucket; the small receive buffer passes the wait on to the console
    data = b""
    while len(data) < n:
        part = plain(min(n - len(data), 4096))
        if part is None:
            return None
        data += part
        if limit[0]:
            credit[0] = max(credit[0], time.time() - 0.02) + len(part) / limit[0]
            if credit[0] > time.time():
                time.sleep(credit[0] - time.time())
    return data


link._recv_exact = slow
link.set_codecs(3, 2)
rx = Meter(link)
codec = []
deliver = rx._deliver
rx._deliver = lambda hdr, data, delta=False: (codec.append(hdr[5]) if hdr[2] & 1 else None, deliver(hdr, data, delta))
link.start(3, 85, False)
link.set_auto_quality(True, 30)
link.set_bottom_min_fps(15)
rx.start()
t0, last = time.time(), None
for name, seconds, rate in zip(("full speed", f"{a.slow} KB/s", "full speed"), a.times, (0, a.slow * 1000, 0)):
    limit[0], end = rate, time.time() + seconds
    print(f"--- {name}", flush=True)
    while time.time() < end:
        rx.reset()
        codec.clear()
        t = time.time()
        time.sleep(min(2.5, max(0.1, end - t)))
        top, bottom, dt = list(rx.seen[1]), list(rx.seen[0]), time.time() - t
        if top:
            used = "/".join(CODECS[c] for c in sorted(set(codec)))
            print(f"{time.time() - t0:5.1f} s  top {used:10} {len(top) / dt:4.1f} fps q{sum(x[3] for x in top) / len(top):3.0f}   bottom {len(bottom) / dt:4.1f} fps"
                  f"   {sum(x[1] for x in top + bottom) / dt / 1e6:.2f} MB/s", flush=True)
info, _ = rx.info()
link.stop()
rx.join(10)
link.bye()
print(" ".join(f"{k}={info.get(k)}" for k in ("autoH264", "autoChanges", "autoNeedPct", "autoRatioPct", "autoPause", "linkRate", 
                                              "core1WakeAvgUs", "core1WakeMaxUs", "flipsTop", "streamMs", "core0Drops")))
