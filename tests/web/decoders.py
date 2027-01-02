"""Checks the decoders of web/index.html in a browser (headless Firefox): H.264 must give exactly ffmpeg's
pixels, JPEG+ about those of tests/codecs/dec_jpegplus.py. Also measures the time per frame.

  python3 tests/web/decoders.py h264:400:FILE.pkt jpegplus:320:FILE.pkt ...   (u32 size + packet, repeated)"""
import http.server, json, os, struct, subprocess, sys, tempfile, threading
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "../codecs")]
import dec_jpegplus

PAGE = """<!DOCTYPE html><script>
%s
const post = (path, body) => fetch(path, { method: "POST", body });
(async () => {
  const jobs = await (await fetch("/jobs")).json();
  for (let j = 0; j < jobs.length; j++) try {
    const [codec, height] = jobs[j], data = new Uint8Array(await (await fetch("/data/" + j)).arrayBuffer());
    const v = new DataView(data.buffer), packets = [];
    for (let at = 0; at < data.length;) { const n = v.getUint32(at, true); packets.push(data.subarray(at + 4, at + 4 + n)); at += 4 + n; }
    const out = [];
    let ms = 0, worst = 0;
    if (codec === "h264") {
      const d = new H264(240, height);
      for (const p of packets) {
        const t = performance.now();
        d.decode(p);
        const dt = performance.now() - t;
        ms += dt; if (out.length) worst = Math.max(worst, dt);
        for (const { w, h, stride, at, data } of d.ref) for (let y = 0; y < h; y++) out.push(data.slice(at + y * stride, at + y * stride + w));
      }
    } else {
      const d = new JpegPlus(height), canvas = Object.assign(document.createElement("canvas"), { width: 240, height });
      const draw = canvas.getContext("2d", { alpha: false, willReadFrequently: true });
      for (const p of packets) {
        const t = performance.now(), { jpeg, blocks } = d.decode(p), image = jpeg && await createImageBitmap(jpeg);
        if (image && !blocks) draw.drawImage(image, 0, 0);
        else if (image) for (const [x, y, w, fx, fy] of blocks) draw.drawImage(image, fx, fy, w, 16, x, y, w, 16);
        ms += performance.now() - t;
        out.push(draw.getImageData(0, 0, 240, height).data);
      }
    }
    await post("/result/" + j + "/" + (ms / packets.length).toFixed(2) + "/" + worst.toFixed(2), new Blob(out));
  } catch (e) { await post("/error/" + j, String(e) + " " + e.stack); }
  await post("/end", "");
})();
</script>"""


def main():
    jobs = [a.split(":", 2) for a in sys.argv[1:]]
    html = open(os.path.join(HERE, "../../web/index.html")).read()
    a, b = html.index("// ---------------------------------------------------------------- Decoders"), html.index("// The images arrive rotated")
    page = (PAGE % html[a:b].replace("%", "%%") if False else PAGE.replace("%s", html[a:b], 1)).encode()
    end, failed = threading.Event(), []

    def check(j, ms, worst, body):
        codec, h, path = jobs[j][0], int(jobs[j][1]), jobs[j][2]
        raw, pk, i = open(path, "rb").read(), [], 0
        while i < len(raw):
            n, = struct.unpack_from("<I", raw, i)
            pk.append(raw[i + 4:i + 4 + n])
            i += 4 + n
        got = np.frombuffer(body, np.uint8)
        if codec == "h264":
            want = subprocess.run(["ffmpeg", "-v", "error", "-f", "h264", "-i", "-", "-fps_mode", "passthrough", "-f", "rawvideo",
                                   "-pix_fmt", "yuv420p", "-"], input=b"".join(pk), capture_output=True).stdout
            want = np.frombuffer(want, np.uint8)
            ok = got.size == want.size == len(pk) * 360 * h and np.array_equal(got, want)
            text = "identical to ffmpeg" if ok else f"DIFFERENT ({got.size}, {want.size} bytes)"
            if got.size == want.size and not ok:
                bad = np.flatnonzero(got != want)[0]
                text += f", first in frame {bad // (360 * h)} at {bad % (360 * h)}"
        else:
            want = np.stack(list(dec_jpegplus.decode(pk, 240, h)))
            got = got.reshape(-1, h, 240, 4)[..., :3]
            diff = np.abs(got.astype(np.int16) - want) if got.shape == want.shape else np.array([255])
            ok = diff.mean() < 1.5
            text = f"difference to libjpeg: {diff.mean():.2f} on average, {(diff > 24).mean() * 100:.3f}% over 24"
        if not ok:
            failed.append(path)
        print(f"{'ok  ' if ok else 'FAIL'} {codec:9} {len(pk)} frames, {ms} ms/frame (worst {worst}): {text}  {os.path.basename(path)}", flush=True)

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a): pass

        def do_GET(self):
            data = page if self.path == "/" else json.dumps([[c, int(h)] for c, h, _ in jobs]).encode() if self.path == "/jobs" else \
                open(jobs[int(self.path.split("/")[2])][2], "rb").read() if self.path.startswith("/data/") else b""
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            body, p = self.rfile.read(int(self.headers.get("Content-Length") or 0)), self.path.split("/")
            if p[1] == "result":
                check(int(p[2]), p[3], p[4], body)
            elif p[1] == "error":
                failed.append(p[2])
                print("FAIL", jobs[int(p[2])], body.decode()[:600], flush=True)
            self.send_response(200)
            self.send_header("Content-Length", "0")
            self.end_headers()
            if p[1] == "end":
                end.set()

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    with tempfile.TemporaryDirectory() as profile:
        browser = subprocess.Popen(["firefox", "--headless", "--no-remote", "--profile", profile, f"http://127.0.0.1:{server.server_port}/"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        done = end.wait(90)
        browser.terminate()
        browser.wait(10)
    if not done:
        print("FAIL: the browser did not finish")
    sys.exit(bool(failed) or not done)


if __name__ == "__main__":
    main()
