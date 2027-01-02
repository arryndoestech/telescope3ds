"""Builds a codec for the PC (or for ARMv6 under qemu), runs it over raw clips, decodes its stream
with an independent decoder and prints size and PSNR.

  python3 tests/codecs/evaluate.py mpeg1 --clips DIR [-q 50 70 85] [--frames 120] [--cores 1] [--arm QEMU] [--zig "PY -m ziglang"]

Clips: DIR/*.bgr, BGR8, 240 x 400 framebuffer orientation. A codec with a format of its own has
a module dec_<name>.py here with decode(packets, width, height) -> iterable of HxWx3 uint8 RGB arrays."""
import argparse, glob, importlib, io, os, shutil, struct, subprocess, sys, tempfile
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.join(HERE, "../../module/bench")
# name: (symbol, sources, extra compiler flags, ffmpeg input format or None)
CODECS = {
    "jpeg": ("codecJpeg", ["jpegbase.c", "../source/jpeg.c"], [], None),
    "jpegplus": ("codecJpegPlus", ["../codecs/jpegplus.c"], [], None),
    "motioncopy": ("codecMotionCopy", ["../codecs/jpegplus.c"], [], None),
    "blockmemory": ("codecBlockMemory", ["../codecs/jpegplus.c"], [], None),
    "mpeg1": ("codecMpeg1", ["mpeg1.c"], [], "mpegvideo"),
    "mpeg4": ("codecMpeg4", ["mpeg4.c"], [], "m4v"),
    "h264": ("codecH264", ["../codecs/h264.c"], [], "h264"),
    "vp8": ("codecVp8", ["vp8.c"], [], "ivf"),
    "webp": ("codecWebp", ["webp.c"], [], None),
}


def build(name, zig, arm, out):
    symbol, sources, flags, _ = CODECS[name]
    extra = os.path.join(BENCH, name + ".flags")  # optional: more sources/flags, relative to module/bench
    if os.path.exists(extra):
        flags = flags + open(extra).read().split()
    target = ["-target", "arm-linux-musleabihf", "-mcpu=mpcore", "-static"] if arm else ["-target", "x86_64-linux-musl"]
    if arm:  # devkitARM's gcc for the codec, as on the console (zig does not define __ARM_FEATURE_SIMD32: C fallbacks)
        gcc = os.path.join(os.environ.get("DEVKITARM", "/opt/devkitpro/devkitARM"), "bin/arm-none-eabi-gcc")
        objects, other = [], [f for f in flags if not f.endswith(".c")]
        for i, src in enumerate(sources + [f for f in flags if f.endswith(".c")]):
            objects.append(f"{out}-{i}.o")
            subprocess.run([gcc, "-O2", "-fomit-frame-pointer", "-std=gnu23", "-Wall", "-Wextra", "-march=armv6k",
                            "-mtune=mpcore", "-mfloat-abi=hard", "-mtp=soft", "-I../codecs", *other, "-c", src, "-o", objects[-1]],
                           check=True, cwd=BENCH)
        sources, flags = objects, []
    cmd = zig.split() + ["cc", "-O2", "-g", "-std=gnu23", "-Wall", "-Wextra", "-I../codecs", *target, "-DCODEC=" + symbol,
                         os.path.join(HERE, "host.c"), *sources, *flags, "-lm", "-o", out]
    if not arm:
        cmd.append("-fsanitize=undefined")
    subprocess.run(cmd, check=True, cwd=BENCH)


def packets(path):
    data, i, res = open(path, "rb").read(), 0, []
    while i < len(data):
        n, = struct.unpack_from("<I", data, i)
        res.append(data[i + 4:i + 4 + n])
        i += 4 + n
    return res


def ffmpeg(pk, fmt, w, h):
    if fmt == "ivf":
        body = struct.pack("<4sHH4sHHIIII", b"DKIF", 0, 32, b"VP80", w, h, 60, 1, len(pk), 0)
        body += b"".join(struct.pack("<IQ", len(p), i) + p for i, p in enumerate(pk))
    else:
        body = b"".join(pk)
    with tempfile.NamedTemporaryFile(suffix=".bin") as f:
        f.write(body)
        f.flush()
        r = subprocess.run(["ffmpeg", "-v", "warning", "-f", fmt, "-i", f.name, "-fps_mode", "passthrough", "-f",
                            "rawvideo", "-pix_fmt", "yuv420p", "-"], capture_output=True)
    if r.stderr:
        print("  ffmpeg:", r.stderr.decode()[:600])
    raw = np.frombuffer(r.stdout, np.uint8)
    size = w * h * 3 // 2
    for i in range(len(raw) // size):
        f = raw[i * size:(i + 1) * size].astype(np.float32)
        y = f[:w * h].reshape(h, w)
        u, v = (f[w * h + k * w * h // 4:][:w * h // 4].reshape(h // 2, w // 2).repeat(2, 0).repeat(2, 1) - 128 for k in (0, 1))
        # streams are full range BT.601, whatever their header says
        rgb = np.stack([y + 1.402 * v, y - 0.344136 * u - 0.714136 * v, y + 1.772 * u], -1)
        yield np.clip(rgb + 0.5, 0, 255).astype(np.uint8)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("codec", choices=CODECS)
    p.add_argument("--clips", required=True)
    p.add_argument("-q", type=int, nargs="+", default=[50, 70, 85])
    p.add_argument("--frames", type=int, default=120)
    p.add_argument("--cores", type=int, default=1)
    p.add_argument("--key", type=int, default=0, help="a key frame every N frames (0: only the first)")
    p.add_argument("--arm", help="path of qemu-arm-static: run the ARMv6 build (times are only relative)")
    p.add_argument("--zig", default=os.environ.get("ZIG", "zig"))
    a = p.parse_args()
    tmp = tempfile.mkdtemp()
    exe = os.path.join(tmp, "host")
    build(a.codec, a.zig, a.arm, exe)
    sys.path.insert(0, HERE)
    for clip in sorted(glob.glob(os.path.join(a.clips, "*.bgr"))):
        w, h = 240, 400
        src = np.memmap(clip, np.uint8, "r").reshape(-1, h, w, 3)[:, :, :, ::-1]
        for q in a.q:
            out = os.path.join(tmp, "out.pkt")
            cmd = ([a.arm, "-cpu", "arm11mpcore"] if a.arm else []) + [exe, clip, str(w), str(h), str(q), str(a.cores),
                                                                     str(a.key), out, str(a.frames)]
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode or r.stderr:
                print(r.stderr[:2000])
            if r.returncode:
                sys.exit(1)
            pk, fmt = packets(out), CODECS[a.codec][3]
            frames = ffmpeg(pk, fmt, w, h) if fmt else importlib.import_module("dec_" + a.codec).decode(pk, w, h)
            sse, ysse, n = 0.0, 0.0, 0
            k = np.array([.299, .587, .114])
            for d, s in zip(frames, src):
                e = d.astype(np.float32) - s
                sse += float((e ** 2).mean())
                ysse += float(((e @ k) ** 2).mean())
                n += 1
            db = lambda x: 10 * np.log10(255 ** 2 / max(x / max(n, 1), 1e-9))
            print(f"{os.path.basename(clip):22} {r.stdout.strip()} decoded={n} PSNR rgb={db(sse):.2f} luma={db(ysse):.2f}", flush=True)
            if n != len(pk):
                print(f"  ERROR: {len(pk)} packets, {n} frames decoded")
    shutil.rmtree(tmp)


if __name__ == "__main__":
    main()
