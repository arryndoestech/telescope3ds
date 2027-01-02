"""Compares the codecs of module/bench on the console, on live images of the game that runs.

Needs the module built with `make CODEC_BENCH=1`. Start a game, go to a scene that keeps moving, then:
  python3 tests/codec_bench.py --ip 192.168.1.20 --out results-mygame
  python3 tests/codec_bench.py --ip ... --codecs jpeg mpeg1 --cores 3 2,3 0,2,3 -q 50 70 85

The codecs take turns (--rounds), so that they see about the same scenes. Encoding threads have the
lowest priority: on cores 0 and 2 they only use the time that the game leaves."""
import argparse, collections, importlib, json, os, socket, statistics, struct, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "codecs")]
from evaluate import CODECS, ffmpeg  # noqa: E402

NAMES = ["jpeg", "jpegplus", "motioncopy", "mpeg1", "mpeg4", "h264", "vp8", "webp", "blockmemory"]  # order of bench.inc.h
FRAME = struct.Struct("<9I")
Frame = collections.namedtuple("Frame", "image gap capture_us encode_us format stride height size source_size key data source")


def run(link, codec, screen, q, cores, frames, key, source):
    """(start text, [Frame], end text), or (error, None, None)"""
    mask = sum(1 << c for c in cores)
    link.send(struct.pack("<BBBBBHBB", 0x70, NAMES.index(codec), screen, q, mask, frames, key, source))
    start, res = None, []
    while True:
        magic, kind, flag = struct.unpack("<HBB", link._recv_exact(4))
        if magic != 0x7013:
            raise RuntimeError("unexpected reply (is this the CODEC_BENCH=1 module?)")
        if kind == 1:
            f = FRAME.unpack(link._recv_exact(FRAME.size))
            res.append(Frame(*f, bool(flag & 1), link._recv_exact(f[7]), link._recv_exact(f[8])))
            continue
        text = link._recv_exact(struct.unpack("<H", link._recv_exact(2))[0]).decode()
        if kind == 2:
            return start, res, text
        if not flag:
            return text, None, None
        start = text


def source_rgb(f):
    raw = np.frombuffer(f.source, np.uint8).reshape(f.height, f.stride)
    if f.format <= 1:
        bpp = 4 - f.format
        p = raw[:, :240 * bpp].reshape(f.height, 240, bpp)
        return p[:, :, ::-1][:, :, :3].astype(np.float32)
    v = raw[:, :480].copy().view("<u2").astype(np.uint32)
    five = lambda x: (x & 31) << 3 | (x & 31) >> 2
    if f.format == 2:
        g = v >> 5 & 63
        c = five(v >> 11), g << 2 | g >> 4, five(v)
    elif f.format == 3:
        c = five(v >> 11), five(v >> 6), five(v >> 1)
    else:
        c = (v >> 12) * 17, (v >> 8 & 15) * 17, (v >> 4 & 15) * 17
    return np.stack(c, -1).astype(np.float32)


def psnr(codec, frames):
    """Mean PSNR (RGB, luma) of the frames whose source was sent, and how many frames did not decode"""
    good = [f for f in frames if f.size]
    if not good:
        return None, None, 0
    fmt, pk, h = CODECS[codec][3], [f.data for f in good], good[0].height
    images = ffmpeg(pk, fmt, 240, h) if fmt else importlib.import_module("dec_" + codec).decode(pk, 240, h)
    rgb, luma, n = [], [], 0
    for f, image in zip(good, images):
        n += 1
        if f.source:
            e = image.astype(np.float32) - source_rgb(f)
            rgb.append(float((e ** 2).mean()))
            luma.append(float(((e @ np.array([.299, .587, .114], np.float32)) ** 2).mean()))
    db = lambda x: 10 * np.log10(255 ** 2 / max(statistics.mean(x), 1e-3)) if x else None
    return db(rgb), db(luma), len(good) - n


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--ip", required=True)
    p.add_argument("--codecs", nargs="+", choices=NAMES, default=NAMES)
    p.add_argument("--cores", nargs="+", default=["3", "2,3", "0,2,3"], help="sets of cores (Old 3DS: 1 0,1)")
    p.add_argument("-q", type=int, nargs="+", default=[70])
    p.add_argument("--bottom", action="store_true", help="bottom screen")
    p.add_argument("--frames", type=int, default=60, help="per run")
    p.add_argument("--rounds", type=int, default=2)
    p.add_argument("--key", type=int, default=0, help="key frame every N frames")
    p.add_argument("--source", type=int, default=10, help="every N-th image is also sent as it is, for the PSNR")
    p.add_argument("--out", help="folder for the packets and results.json")
    a = p.parse_args()
    from streaming import Link
    link = Link(a.ip, 4958)
    link.ctrl.settimeout(30)
    runs = collections.defaultdict(list)
    sets = [tuple(int(c) for c in s.split(",")) for s in a.cores]
    for r in range(a.rounds):
        for cores in sets:
            for q in a.q:
                for codec in a.codecs:
                    start, frames, end = run(link, codec, 0 if a.bottom else 1, q, cores, a.frames, a.key, a.source)
                    if frames is None:
                        print(f"round {r + 1} {codec}: {start}")
                        continue
                    print(f"round {r + 1} q{q}: {start} | {end}", flush=True)
                    runs[codec, cores, q].append((start, frames, end))
    link.bye()

    print(f"\n{'codec':11}{'cores':7}{'q':>3} {'KB/frame':>9}{'KB key':>8}{'ms avg':>8}{'ms p90':>8}{'gap':>5}"
          f"{'PSNR':>7}{'luma':>7}{'MB/s@60':>9}{'game fps':>14}")
    results = []
    for (codec, cores, q), rs in sorted(runs.items(), key=lambda x: (x[0][1], x[0][2], NAMES.index(x[0][0]))):
        # Without the first frames: key frame, and the game settling
        frames = [f for _, fs, _ in rs for f in fs[1:] if f.size]
        if not frames:
            print(f"{codec:11}{','.join(map(str, cores)):7}{q:>3}  no frames")
            continue
        scores = [psnr(codec, fs) for _, fs, _ in rs]
        mean = lambda x: statistics.mean(x) if x else float("nan")
        fps = lambda t: float(t.split("gameFps=")[1].split()[0])
        ms = sorted(f.encode_us / 1000 for f in frames)
        row = dict(codec=codec, cores=cores, q=q, kb=mean([f.size for f in frames if not f.key] or [f.size for f in frames]) / 1000,
                   kb_key=mean([f.size for _, fs, _ in rs for f in fs if f.key and f.size]) / 1000,
                   ms=mean(ms), ms_p90=ms[len(ms) * 9 // 10], gap=mean([f.gap for f in frames]),
                   psnr=mean([s[0] for s in scores if s[0] is not None]), luma=mean([s[1] for s in scores if s[1] is not None]),
                   fps_before=mean([fps(s) for s, _, _ in rs]), fps_during=mean([fps(e) for _, _, e in rs]),
                   undecoded=sum(s[2] for s in scores), failed=sum(not f.size for _, fs, _ in rs for f in fs))
        results.append(row)
        print(f"{codec:11}{','.join(map(str, cores)):7}{q:>3} {row['kb']:9.1f}{row['kb_key']:8.1f}{row['ms']:8.1f}{row['ms_p90']:8.1f}"
              f"{row['gap']:5.1f}{row['psnr']:7.2f}{row['luma']:7.2f}{row['kb'] * 60 / 1000:9.2f}"
              f"{row['fps_before']:7.1f}>{row['fps_during']:<6.1f}"
              + (f" {row['undecoded']} NOT DECODED" if row["undecoded"] else "") + (f" {row['failed']} FAILED" if row["failed"] else ""))
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, "results.json"), "w") as f:
            json.dump(results, f, indent=1)
        for (codec, cores, q), rs in runs.items():
            for i, (_, fs, _) in enumerate(rs):
                with open(os.path.join(a.out, f"{codec}-{''.join(map(str, cores))}-q{q}-{i}.pkt"), "wb") as f:
                    f.write(b"".join(struct.pack("<I", x.size) + x.data for x in fs if x.size))


if __name__ == "__main__":
    main()
