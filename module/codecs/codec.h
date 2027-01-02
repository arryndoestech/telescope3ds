// The interface of the codecs: the ones of the stream (module/codecs) and the ones that are only in the
// codec comparison (module/bench, CODEC_BENCH=1).
//
// Images are the 3DS's framebuffers as captured: 240 pixels wide, 400 (top) or 320 (bottom) rows,
// `stride` bytes apart, formats as in jpeg.h. Streams are in that orientation, 4:2:0, full range
// BT.601 as in JPEG (the viewer rotates and converts).
//
// Rules: no malloc (all memory is `work`), no stdio, no threads of its own, no data dependencies
// between frames other than `work`. Each packet must be decodable from the packets before it, with
// no delay (no B frames, no lookahead). Stack: at most 8 KB per call.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct CodecFrame {
    const uint8_t *fb;      // word aligned; only valid during encode()
    uint32_t format, stride; // JPEG_FMT_*
    uint32_t width, height; // 240 x 400 or 240 x 320
} CodecFrame;

// Runs job(arg, 0) ... job(arg, n - 1), in parallel on several cores if the caller has them, and
// returns when all are done. Jobs may run in any order, or one after the other on one core.
typedef struct CodecEnv {
    uint32_t cores;         // threads that run() uses (1..3); 1: do not split the image
    void (*run)(void *user, void (*job)(void *arg, uint32_t index), void *arg, uint32_t n);
    void *user;
} CodecEnv;

typedef struct Codec {
    const char *name;       // e.g. "mpeg1"
    // Bytes of `work` needed (8-byte aligned by the caller), 0: size not supported
    size_t (*workSize)(uint32_t width, uint32_t height, uint32_t cores);
    // false: failed. Everything in `work` is set up here; the next frame is a key frame.
    bool (*init)(void *work, size_t size, uint32_t width, uint32_t height, const CodecEnv *env);
    // quality 1..100: higher is better. Codecs map it to their own scale so that the PSNR is
    // about that of Telescope's JPEG at the same quality. May change with every frame.
    // Returns the packet's size, 0 on error (e.g. outCap too small; the next one must be a key frame).
    size_t (*encode)(void *work, const CodecFrame *frame, int quality, bool key, uint8_t *out, size_t outCap);
} Codec;

extern const Codec codecJpeg;                                 // jpegbase.c: what Telescope does today
extern const Codec codecJpegPlus, codecMotionCopy, codecBlockMemory; // jpegplus.c
extern const Codec codecMpeg1;                                // mpeg1.c
extern const Codec codecMpeg4;                                // mpeg4.c
extern const Codec codecH264;                                 // h264.c
extern const Codec codecVp8;                                  // vp8.c
extern const Codec codecWebp;                                 // webp.c
