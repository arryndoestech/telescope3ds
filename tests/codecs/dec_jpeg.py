"""Decoder of jpegbase.c's packets."""
import io
import numpy as np
from PIL import Image


def decode(packets, w, h):
    image = np.zeros((h, w, 3), np.uint8)
    for p in packets:
        kind, data = p[0], p[4:]
        if kind == 0:
            image = np.array(Image.open(io.BytesIO(data)).convert("RGB"))
        elif kind == 1:
            n = (w // 16 * (h // 16) + 7) // 8
            blocks = np.array(Image.open(io.BytesIO(data[n:])).convert("RGB"))
            k = 0
            for i in range(w // 16 * (h // 16)):
                if data[i // 8] >> (i % 8) & 1:
                    y, x, sy, sx = i // 15 * 16, i % 15 * 16, k // 15 * 16, k % 15 * 16
                    image[y:y + 16, x:x + 16] = blocks[sy:sy + 16, sx:sx + 16]
                    k += 1
        yield image.copy()
