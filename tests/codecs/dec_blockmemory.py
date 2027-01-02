"""codecBlockMemory: the packets of jpegplus.c with a block memory on the client's side."""
import dec_jpegplus
from dec_jpegplus import MODES  # noqa: F401


def decode(packets, w, h):
    return dec_jpegplus.decode(packets, w, h, memory=True)
