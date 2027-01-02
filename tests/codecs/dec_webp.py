"""Decoder of webp.c's packets; Pillow (libwebp) decodes the images, with the same smooth color
interpolation as browsers."""
import io
import struct
import numpy as np
from PIL import Image


def decode(packets, w, h):
    image = np.zeros((h, w, 3), np.uint8)
    bx, by = w // 16, h // 16
    for p in packets:
        kind, strips, i = p[0], p[1], 4
        if kind != 2:
            shown = np.ones((by, bx), bool)
            if kind == 1:
                n = (bx * by + 7) // 8
                bits = np.unpackbits(np.frombuffer(p, np.uint8, n, i), bitorder="little")
                shown = bits[:bx * by].reshape(by, bx).astype(bool)
                i += (n + 3) // 4 * 4
            shown = shown.repeat(16, 0).repeat(16, 1)
            for s in range(strips):
                size, = struct.unpack_from("<I", p, i)
                i += 4
                y0, y1 = by * s // strips * 16, by * (s + 1) // strips * 16
                if size == 0:
                    assert not shown[y0:y1].any()
                    continue
                img = Image.open(io.BytesIO(p[i:i + size]))
                assert img.format == "WEBP" and img.size == (w, y1 - y0), (img.format, img.size)
                part = np.array(img.convert("RGB"))
                image[y0:y1][shown[y0:y1]] = part[shown[y0:y1]]
                i += (size + 3) // 4 * 4
            assert i == len(p), (i, len(p))
        yield image.copy()
