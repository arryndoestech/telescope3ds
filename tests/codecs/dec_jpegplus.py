"""Decoder of jpegplus.c's packets (format: see there); the JPEGs go through Pillow (libjpeg)."""
import io, struct
import numpy as np
from PIL import Image

CODED = 8  # MEM_CODED
MODES = {}  # blocks per mode, of the last stream (to look at)


def jpeg(tables, packed, h, restart, scan):
    d = b"\xff\xd8" + tables["dqt"] + tables["dht"]
    d += struct.pack(">HHBHHB", 0xFFC0, 17, 8, h, 240, 3) + bytes([1, 0x11 if packed else 0x22, 0, 2, 0x11, 1, 3, 0x11, 1])
    if restart:
        d += struct.pack(">HHH", 0xFFDD, 4, restart)
    d += bytes([0xFF, 0xDA, 0, 12, 3, 1, 0, 2, 0x11, 3, 0x11, 0, 63, 0]) + scan + b"\xff\xd9"
    return np.array(Image.open(io.BytesIO(d)).convert("RGB"))


class Memory:
    """Block memory: see "Block memory" in jpegplus.c"""

    def __init__(self, n, bits):
        self.bits, self.size = bits, 1 << bits
        self.slots, self.used, self.next = np.zeros((self.size, 16, 16, 3), np.uint8), bytearray(self.size), 0
        self.coded, self.still = [0] * n, [0] * n
        self.index = {}  # block -> slot, from the packet

    def update(self, image, modes, on, plain=()):
        for i, m in enumerate(modes):
            y, x, store = i // 15 * 16, i % 15 * 16, False
            if m == 0:
                self.still[i] = min(255, self.still[i] + 1)
                store = self.still[i] == 3 and self.coded[i] > CODED
            elif m in (1, 4):
                self.still[i] = self.coded[i] = 0
                if m == 4:
                    image[y:y + 16, x:x + 16] = self.slots[self.index[i]]
                    self.used[self.index[i]] = 1
            else:
                if self.still[i] >= 3:
                    self.coded[i] = 0
                self.still[i], self.coded[i] = 0, min(255, self.coded[i] + 1)
                store = self.coded[i] <= CODED and i not in plain
            if store and on:
                while self.used[self.next]:
                    self.used[self.next] = 0
                    self.next = (self.next + 1) % self.size
                self.slots[self.next] = image[y:y + 16, x:x + 16]
                self.next = (self.next + 1) % self.size


def decode(packets, w, h, memory=False):
    image, sets, n = np.zeros((h, w, 3), np.uint8), [{}, {}], w // 16 * (h // 16)
    MODES.clear()
    mem = None  # every stream starts with a key frame
    for p in packets:
        if p[0] == 0:
            if mem:
                mem.update(image, [0] * n, p[1] & 32)
            yield image.copy()
            continue
        kind, flags, row, rows, restart, reset = struct.unpack_from("<BBBBHBx", p)
        at, packed = 8, flags & 1
        if reset:
            sets = [{}, {}]
            if memory:
                mem = Memory(n, p[7])
        for bit, name in ((4, "dqt"), (8, "dht")):
            if flags & bit:
                size = 2 + struct.unpack_from(">H", p, at + 2)[0]
                sets[packed][name] = p[at:at + size]
                at += size
        if kind == 1:
            image = jpeg(sets[0], 0, h, restart, p[at:])
            MODES["whole"] = MODES.get("whole", 0) + 1
            if mem:
                mem.update(image, [2] * n, flags & 32)
            yield image.copy()
            continue
        mode, b = [], 3 if flags & 64 else 2
        if flags & 16:
            while len(mode) < n:
                mode += [p[at] >> 8 - b] * ((p[at] & (1 << 8 - b) - 1) + 1)
                at += 1
            assert len(mode) == n
        else:
            size = (n * b + 7) // 8
            v = int.from_bytes(p[at:at + size], "little")
            mode = [v >> i * b & (1 << b) - 1 for i in range(n)]
            at += size
        plain = set()
        where = [[(i // 15 * 16, i % 15 * 16) for i in range(n) if mode[i] == m] for m in range(5)]
        for m in range(5):
            MODES[m] = MODES.get(m, 0) + len(where[m])
        new = image.copy()
        if where[1]:
            v = p[at]
            vec = [struct.unpack_from("<bb", p, at + 1 + 2 * i) for i in range(v)]
            at += 1 + 2 * v
            for k, (y, x) in enumerate(where[1]):
                dy, dx = vec[p[at + k // 2] >> k % 2 * 4 & 15] if v > 1 else vec[0]
                assert 0 <= y + dy <= h - 16 and 0 <= x + dx <= w - 16
                new[y:y + 16, x:x + 16] = image[y + dy:y + dy + 16, x + dx:x + dx + 16]
            if v > 1:
                at += (len(where[1]) + 1) // 2
        if where[3]:
            c = p[at] + 1
            colors = np.frombuffer(p, np.uint8, 3 * c, at + 1).reshape(c, 3)
            at += 1 + 3 * c
            for y, x in where[3]:
                k = p[at] + 1
                pal = colors[list(p[at + 1:at + 1 + k])]
                at += 1 + k
                if k == 1:
                    new[y:y + 16, x:x + 16] = pal[0]
                    plain.add(y // 16 * 15 + x // 16)
                    continue
                mask, b = p[at] | p[at + 1] << 8, 1 if k == 2 else 2 if k <= 4 else 3 if k <= 8 else 4
                at += 2
                for r in range(16):
                    if mask >> r & 1:
                        new[y + r, x:x + 16] = new[y + r - 1, x:x + 16]
                    else:
                        v = int.from_bytes(p[at:at + 2 * b], "big")
                        at += 2 * b
                        new[y + r, x:x + 16] = pal[[v >> (15 - i) * b & (1 << b) - 1 for i in range(16)]]
        if where[4]:
            bit, slot = at * 8, mem.size - 1
            get = lambda a, c: int.from_bytes(p[a // 8:a // 8 + 4].ljust(4, b"\0"), "big") >> 32 - a % 8 - c & (1 << c) - 1
            for y, x in where[4]:
                if get(bit, 1):
                    slot, bit = (slot + 1) % mem.size, bit + 1
                else:
                    slot, bit = get(bit + 1, mem.bits), bit + 1 + mem.bits
                mem.index[y // 16 * 15 + x // 16] = slot
            at = (bit + 7) // 8
        if flags & 2:
            img = jpeg(sets[packed], packed, rows * 16, restart, p[at:])
            for k, (y, x) in enumerate(where[2]):
                sy, sx = (k // 15 * 16, k % 15 * 16) if packed else (y - row * 16, x)
                new[y:y + 16, x:x + 16] = img[sy:sy + 16, sx:sx + 16]
        else:
            assert at == len(p)
        if mem:
            mem.update(new, mode, flags & 32, plain)
        image = new
        yield image.copy()
