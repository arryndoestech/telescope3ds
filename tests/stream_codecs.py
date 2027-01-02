#!/usr/bin/env python3
"""Measures the live stream with each image format, both screens, while a game runs (the normal module).

  python3 tests/stream_codecs.py --ip 192.168.1.20 [--seconds 7] [--sets jpeg/jpeg jpeg+/h264 h264/h264]

Per set (top/bottom): images per second that arrive, their size and encoding time, the data rate, and the
frame rate of the game itself (its flips of the top and the bottom screen)."""
import argparse, os, re, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from streaming import CODECS, Link, Receiver  # noqa: E402


class Meter(Receiver):
    def __init__(self, link):
        super().__init__(link, False, None)
        self.reset()

    def reset(self):
        self.seen = {0: [], 1: []}

    def _deliver(self, hdr, data, delta=False):
        super()._deliver(hdr, data, delta)
        share = (hdr[5] >> 8) / 25 if hdr[2] & 2 else 1  # a part of the top screen
        self.seen[hdr[2] & 1].append((share, len(data), hdr[9], hdr[3], hdr[1] == 0x44, hdr[8]))

    def info(self):
        self.info_text = None
        self.link.send(b"\x26")
        end = time.time() + 3
        while self.info_text is None and time.time() < end:
            time.sleep(0.005)
        return dict(re.findall(r"(\w+)=(\S+)", self.info_text or "")), time.time()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ip", required=True)
    p.add_argument("--seconds", type=float, default=7)
    p.add_argument("--sets", nargs="+", default=["jpeg/jpeg", "jpeg+/jpeg+", "jpeg+/h264", "h264/h264"])
    p.add_argument("-q", type=int, default=85)
    p.add_argument("--bottom-fps", type=int, default=0, help="limit (default: none)")
    a = p.parse_args()
    link = Link(a.ip, 4958)
    print(f"{'top/bottom':12} {'game':>5} {'':5} | {'fps':>5} {'KB':>5} {'ms':>5} {'q':>3} | {'fps':>5} {'KB':>5} {'ms':>5} {'q':>3} | MB/s  console")
    for name in a.sets:
        top, bottom = (CODECS.index(c) for c in name.split("/"))
        link.set_codecs(top, bottom)
        rx = Meter(link)
        link.start(3, a.q, False)
        link.set_auto_quality(True, 30)
        link.set_bottom_min_fps(15)
        link.set_max_fps(0, a.bottom_fps)
        rx.start()
        time.sleep(1.5)  # the speed of the link is measured
        before, t0 = rx.info()
        rx.reset()
        time.sleep(a.seconds)
        seen = {s: list(f) for s, f in rx.seen.items()}
        after, t1 = rx.info()
        link.stop()
        rx.join(10)
        dt, cells = t1 - t0, []
        for s in (1, 0):
            f = seen[s]
            n = sum(x[0] for x in f) or 1
            cells.append(f"{n / dt:5.1f} {sum(x[1] for x in f) / n / 1000:5.1f} {sum(x[2] for x in f) / max(len(f), 1) / 1000:5.1f} "
                         f"{sum(x[3] for x in f) / max(len(f), 1):3.0f}")
            if f and f[0][4] != bool(top if s else bottom):
                cells[-1] += " (not the codec asked for: old module?)"
        flips = [(int(after.get(k, 0)) - int(before.get(k, 0))) / dt for k in ("flipsTop", "flipsBottom")]
        copy = [sum(x[5] for x in seen[s]) / max(len(seen[s]), 1) / 1000 for s in (1, 0)]
        rate = sum(x[1] for f in seen.values() for x in f) / dt / 1e6
        keys = ("codecCores", "codecMemKB", "codecWaitUs", "core0", "core0Drops", "core0Boosts", "linkRate", "budgetShare", "slotWaitPct0",
                "autoH264", "autoChanges", "autoNeedPct", "autoRatioPct")
        print(f"{name:12} {flips[0]:5.1f} {flips[1]:5.1f} | {' | '.join(cells)} | {rate:4.2f}  copyMs={copy[0]:.1f},{copy[1]:.1f} " + " ".join(f"{k}={after.get(k, '?')}" for k in keys), flush=True)
    link.bye()


if __name__ == "__main__":
    main()
