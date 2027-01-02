// The baseline of the comparison: Telescope's JPEG frames as streamer.c sends them over TCP
// (full frames, or a bitmap of the changed 16x16 blocks and a packed JPEG of them).
// Packet: u8 0 full / 1 changed blocks / 2 nothing changed, 3 bytes 0, then the data.

#include <string.h>
#include "codec.h"
#include "../source/jpeg.h"

#define MAX_MCUS (15 * 25)

typedef struct Base {
    JpegEncoder enc;
    int quality;
    uint32_t width, height;
    uint32_t hash[2][MAX_MCUS]; // [current image][block]
    uint32_t cur;
    uint16_t list[MAX_MCUS];
} Base;

static size_t workSize(uint32_t w, uint32_t h, uint32_t cores)
{
    (void)cores;
    return w == 240 && h <= 400 && h % 16 == 0 ? sizeof(Base) : 0;
}

static bool init(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    (void)env;
    Base *b = work;
    if(size < sizeof(Base))
        return false;
    memset(b, 0, sizeof(*b));
    b->width = w;
    b->height = h;
    return true;
}

static size_t encode(void *work, const CodecFrame *f, int quality, bool key, uint8_t *out, size_t cap)
{
    Base *b = work;
    if(cap < 64)
        return 0;
    if(quality != b->quality)
        jpegInit(&b->enc, b->quality = quality);
    uint32_t n = f->width / 16 * (f->height / 16), changed = 0;
    uint32_t *now = b->hash[b->cur], *before = b->hash[b->cur ^ 1];
    memset(out, 0, 4);
    if(!key)
    {
        jpegMcuHashes(f->fb, f->format, f->stride, f->width, f->height, now);
        for(uint32_t i = 0; i < n; i++)
            if(now[i] != before[i])
                b->list[changed++] = (uint16_t)i;
        b->cur ^= 1;
        if(changed == 0)
        {
            out[0] = 2;
            return 4;
        }
    }
    if(key || changed * 10 > n * 4)
    {
        size_t len = jpegEncode(&b->enc, out + 4, cap - 4, f->fb, f->format, f->stride, f->width, f->height, NULL,
                                NULL, 0, key ? now : NULL);
        if(key)
            b->cur ^= 1;
        return len ? len + 4 : 0;
    }
    out[0] = 1;
    uint32_t map = (n + 7) / 8;
    memset(out + 4, 0, map);
    for(uint32_t i = 0; i < changed; i++)
        out[4 + b->list[i] / 8] |= (uint8_t)(1u << (b->list[i] % 8));
    size_t len = jpegEncode(&b->enc, out + 4 + map, cap - 4 - map, f->fb, f->format, f->stride, f->width, f->height,
                            NULL, b->list, changed, NULL);
    return len ? len + 4 + map : 0;
}

const Codec codecJpeg = { "jpeg", workSize, init, encode };
