// Runs one codec over raw frames, as the console would:
//   host frames.bgr width(240) height quality cores key_interval out.pkt [maxframes]
// frames.bgr: BGR8, 240 pixels per row, framebuffer orientation. out.pkt: u32 size + packet, repeated.
// Built for one codec: -DCODEC=codecMpeg1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../../module/codecs/codec.h"

static void runSerial(void *user, void (*job)(void *, uint32_t), void *arg, uint32_t n)
{
    (void)user;
    for(uint32_t i = n; i-- > 0;) // backwards: shows jobs that depend on each other's order
        job(arg, i);
}

int main(int argc, char **argv)
{
    if(argc < 8)
        return 2;
    uint32_t w = (uint32_t)atoi(argv[2]), h = (uint32_t)atoi(argv[3]), cores = (uint32_t)atoi(argv[5]);
    int q = atoi(argv[4]), interval = atoi(argv[6]), max = argc > 8 ? atoi(argv[8]) : 1 << 30;
    const Codec *c = &CODEC;
    CodecEnv env = { cores, runSerial, NULL };
    size_t size = c->workSize(w, h, cores), cap = 0x30000, guard = 4096;
    if(size == 0)
        return fprintf(stderr, "size not supported\n"), 1;
    uint8_t *work = aligned_alloc(64, (size + guard + 63) & ~(size_t)63);
    uint8_t *out = malloc(cap + guard), *fb = aligned_alloc(64, w * h * 3);
    memset(work, 0xA5, size + guard); // not cleared memory, and an overrun check
    memset(out, 0xA5, cap + guard);
    if(!c->init(work, size, w, h, &env))
        return fprintf(stderr, "init failed\n"), 1;
    FILE *in = fopen(argv[1], "rb"), *o = fopen(argv[7], "wb");
    if(!in || !o)
        return 1;
    size_t total = 0;
    int n = 0;
    struct timespec a, b;
    double ms = 0;
    for(; n < max && fread(fb, 1, w * h * 3, in) == w * h * 3; n++)
    {
        CodecFrame f = { fb, 1, w * 3, w, h };
        clock_gettime(CLOCK_MONOTONIC, &a);
        size_t len = c->encode(work, &f, q, n == 0 || (interval && n % interval == 0), out, cap);
        clock_gettime(CLOCK_MONOTONIC, &b);
        ms += (double)(b.tv_sec - a.tv_sec) * 1e3 + (double)(b.tv_nsec - a.tv_nsec) / 1e6;
        if(len == 0)
            return fprintf(stderr, "frame %d: encode failed\n", n), 1;
        for(size_t i = 0; i < guard; i++)
            if(work[size + i] != 0xA5 || out[cap + i] != 0xA5)
                return fprintf(stderr, "frame %d: memory overrun\n", n), 1;
        uint32_t len32 = (uint32_t)len;
        fwrite(&len32, 4, 1, o);
        fwrite(out, 1, len, o);
        total += len;
    }
    fclose(o);
    printf("%s q%d frames=%d work=%zu bytes/frame=%zu hostMs/frame=%.2f\n", c->name, q, n, size, n ? total / (size_t)n : 0, n ? ms / n : 0);
    return 0;
}
