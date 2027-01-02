// MPEG-4 Part 2 encoder (Simple Profile: I and P VOPs, H.263 quantization) for the codec comparison,
// written for the ARM11 (ARMv6 SIMD, C emulation elsewhere). One motion vector per macroblock.
//
// - Macroblocks (MBs) whose pixels did not change (hash) are skipped before any conversion.
// - Only ONE reference picture per screen (144 KB for 240 x 400, 4:2:0): MBs are reconstructed into
//   a few rows of buffer and written over the reference once no later MB can read the old pixels
//   any more (vertical vectors reach at most REACH rows of MBs). Skipped MBs need no copy at all.
// - With several cores the picture is divided into one video packet (resync marker) per core. Packets
//   predict nothing from each other but the previous picture; the rows next to a border are written
//   back when all jobs are done.
// - The IDCT has the constants and rounding most decoders use (the "simple" integer IDCT), so that
//   their pictures don't drift from ours; MBs are still intra coded now and then (REFRESH_AGE).

#include <string.h>
#include "codec.h"

// The kernels (SIMD helpers, color conversion, forward DCT) are static: a private copy
#define jpegInit            mpeg4JpegInit
#define jpegInitChroma      mpeg4JpegInitChroma
#define jpegBytesPerPixel   mpeg4JpegBytesPerPixel
#define jpegMcuHashes       mpeg4JpegMcuHashes
#define jpegEncode          mpeg4JpegEncode
#define BitWriter           JpegBitWriter
#define putBits             jpegPutBits
#define flushBits           jpegFlushBits
#include "../source/jpeg.c"
#undef BitWriter
#undef putBits
#undef flushBits

#define INLINE static inline __attribute__((always_inline))
#define NOINLINE static __attribute__((noinline))

typedef struct { uint32_t v; } __attribute__((packed, may_alias)) Unaligned;
INLINE uint32_t load32(const uint8_t *p) { return ((const Unaligned *)p)->v; } // the ARM11 does these in hardware

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t c) { return __usada8(a, b, c); }
INLINE uint32_t clip8x2(uint32_t a) { return (uint32_t)__usat16((int16x2_t)a, 8); }
INLINE uint32_t rev32(uint32_t a) { return __rev(a); }
// 0x0001 in each lane where a + thr >= 2 * thr or a + thr < 0 (unsigned): |a| >= thr (nearly)
INLINE uint32_t outside(uint32_t a, uint32_t thr, uint32_t thr2)
{
    uint32_t ge;
    __asm__("uadd16 %0, %1, %2\n\tusub16 %0, %0, %3\n\tsel %0, %4, %5"
            : "=&r"(ge) : "r"(a), "r"(thr), "r"(thr2), "r"(0x00010001), "r"(0) : "cc");
    return ge;
}
#else
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t c)
{
    for(int i = 0; i < 32; i += 8)
    {
        int d = (int)((a >> i) & 0xFF) - (int)((b >> i) & 0xFF);
        c += (uint32_t)(d < 0 ? -d : d);
    }
    return c;
}
INLINE int32_t clip8(int32_t v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }
INLINE uint32_t clip8x2(uint32_t a) { return pack16(clip8(lo16(a)), clip8(hi16(a))); }
INLINE uint32_t rev32(uint32_t a) { return __builtin_bswap32(a); }
INLINE uint32_t outside(uint32_t a, uint32_t thr, uint32_t thr2)
{
    uint32_t lo = (a + thr) & 0xFFFF, hi = ((a >> 16) + (thr >> 16)) & 0xFFFF;
    return (lo >= (thr2 & 0xFFFF) ? 1u : 0u) | (hi >= thr2 >> 16 ? 0x10000u : 0u);
}
#endif

// ---------------------------------------------------------------------------

#define WIDTH       240
#define MBS_X       (WIDTH / 16)
#define MAX_ROWS    25
#define MAX_MBS     (MBS_X * MAX_ROWS)
#define MAX_JOBS    4
#define REACH       2       // rows of MBs a vector may reach up or down
#define RING        (REACH + 1)
#define REFRESH_AGE 120     // inter coded at most this often in a row (the standard's limit: 132)
#define TIME_RES    60      // VOP time units per second

typedef struct Tile {       // one MB: packed planes, 16 and 8 bytes per row
    uint8_t y[256], u[64], v[64];
} __attribute__((aligned(8))) Tile;

typedef struct Mv { int16_t x, y; } Mv; // half pixels

typedef struct Bits {
    uint8_t *p, *end;
    uint32_t buf;
    int room;               // free bits of buf
    bool full;
} Bits;

typedef struct Slice {
    Bits w;
    uint32_t firstRow, rows, held; // held: rows kept until the end
    uint8_t *start;
    Tile *tiles;            // (held + RING) rows
    uint8_t *done;          // the same for flags: MB has pixels to write back
    int maxMv;
    bool ok;
} Slice;

typedef struct Ctx {
    CodecEnv env;
    uint32_t height, rows, jobs;
    uint8_t *y, *u, *v;     // the reference
    Tile *tiles;
    uint32_t time;
    int q, fcode, quality;
    bool valid, key;
    uint32_t round;         // rounding_type of the VOP
    const CodecFrame *frame;
    void (*convert)(Tile *t, const uint8_t *fb, uint32_t stride);
    int dcScale[2];
    uint32_t thr[2][32], thr2[2][32]; // [intra][pair of coefficients], DCT output order
    uint32_t qmul[64];      // DCT output order: 2^16 / (2 * q * AAN scaling)
    uint32_t hash[MAX_MBS];
    Mv mv[MAX_MBS];
    uint16_t sad[MAX_MBS];
    int16_t dc[MAX_MBS][6]; // reconstructed intra DCs, only valid if `intra`
    uint8_t intra[MAX_MBS], age[MAX_MBS];
    uint16_t cost[MAX_ROWS]; // work per row in the last frame, to divide the next one
    uint8_t done[MAX_JOBS * (REACH + RING)][MBS_X];
    Slice slice[MAX_JOBS];
} Ctx;

// ---------------------------------------------------------------------------
// Bit writer (MSB first)

INLINE void put(Bits *w, uint32_t bits, int n) // n: 1..24, bits < 2^n
{
    int room = w->room - n;
    if(room > 0)
        w->buf |= bits << room;
    else
    {
        ((Unaligned *)w->p)->v = rev32(w->buf | bits >> -room);
        w->p += 4;
        room += 32;
        w->buf = room < 32 ? bits << room : 0;
    }
    w->room = room;
}

INLINE uint32_t bitCount(const Bits *w, const uint8_t *start) { return (uint32_t)(w->p - start) * 8 + 32 - (uint32_t)w->room; }

// 0, then 1s up to the next byte; afterwards the writer is empty and p at the next byte
static void stuffing(Bits *w)
{
    put(w, 0, 1);
    int n = w->room & 7;
    if(n)
        put(w, (1u << n) - 1, n);
    for(uint32_t b = w->buf; w->room < 32; w->room += 8, b <<= 8)
        *w->p++ = (uint8_t)(b >> 24);
    w->buf = 0;
}

// ---------------------------------------------------------------------------
// The standard's tables; their values were converted from FFmpeg's (libavcodec, LGPL 2.1 or later,
// Copyright the FFmpeg developers, https://ffmpeg.org). Coefficients: code << 4 | length (without the sign), by (last, run, level)

typedef struct VlcTable {
    uint16_t code[102];
    uint8_t first[2][64], maxLevel[2][64], maxRun[2][28];
} VlcTable;

static const VlcTable vlcIntra = {
    .code = {
        34, 99, 244, 213, 197, 342, 310, 294, 375, 504, 488, 472, 601, 585, 569, 537, 538, 522, 250, 234, 123, 107,
        523, 539, 1292, 1308, 1324, 228, 326, 359, 456, 521, 505, 218, 555, 1340, 1372, 181, 343, 489, 202, 1388, 278, 440,
        473, 186, 262, 553, 170, 214, 457, 138, 295, 441, 1356, 327, 425, 1404, 408, 154, 392, 571, 376, 409, 393, 122,
        1420, 116, 198, 360, 377, 106, 91, 75, 1436, 246, 361, 90, 230, 74, 279, 587, 263, 603, 311, 1452, 344, 1468,
        328, 312, 424, 345, 329, 313, 297, 281, 619, 635, 1484, 1500, 1516, 1532,
    },
    .first = { {
        0, 27, 37, 42, 46, 49, 52, 55, 58, 60, 62, 63, 64, 65, 66, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    }, {
        67, 75, 78, 80, 82, 84, 86, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    } },
    .maxLevel = { {
        27, 10, 5, 4, 3, 3, 3, 3, 2, 2, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    }, {
        8, 3, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    } },
    .maxRun = { {
        0, 14, 9, 7, 3, 2, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    }, {
        0, 20, 6, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    } },
};

static const VlcTable vlcInter = {
    .code = {
        34, 244, 342, 375, 504, 601, 585, 538, 522, 123, 107, 523, 99, 326, 488, 250, 539, 1292, 228, 472, 234, 1308,
        213, 569, 218, 197, 553, 1324, 181, 202, 1340, 310, 186, 1356, 294, 170, 278, 154, 262, 138, 359, 1372, 343, 327,
        456, 440, 537, 521, 505, 489, 473, 457, 441, 425, 555, 571, 1388, 1404, 116, 409, 91, 246, 75, 230, 214, 198,
        311, 295, 279, 263, 424, 408, 392, 376, 360, 344, 328, 312, 393, 377, 361, 345, 329, 313, 297, 281, 122, 106,
        90, 74, 587, 603, 619, 635, 1420, 1436, 1452, 1468, 1484, 1500, 1516, 1532,
    },
    .first = { {
        0, 12, 18, 22, 25, 28, 31, 34, 36, 38, 40, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52,
        53, 54, 55, 56, 57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    }, {
        58, 61, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82,
        83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    } },
    .maxLevel = { {
        12, 6, 4, 3, 3, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    }, {
        3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    } },
    .maxRun = { {
        0, 26, 10, 6, 2, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    }, {
        0, 40, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0,
    } },
};

#define VLC(code, len) ((code) << 4 | (len))
static const uint8_t cbpyVlc[16] = {
    VLC(3, 4), VLC(5, 5), VLC(4, 5), VLC(9, 4), VLC(3, 5), VLC(7, 4), VLC(2, 6), VLC(11, 4),
    VLC(2, 5), VLC(3, 6), VLC(5, 4), VLC(10, 4), VLC(4, 4), VLC(8, 4), VLC(6, 4), VLC(3, 2),
};
static const uint8_t mcbpcI[4] = { VLC(1, 1), VLC(1, 3), VLC(2, 3), VLC(3, 3) };
static const uint8_t mcbpcPInter[4] = { VLC(1, 1), VLC(3, 4), VLC(2, 4), VLC(5, 6) };
static const uint8_t mcbpcPIntra[4] = { VLC(3, 5), VLC(4, 8), VLC(3, 8), VLC(3, 7) };
static const uint16_t mvVlc[33] = {
    VLC(1, 1), VLC(1, 2), VLC(1, 3), VLC(1, 4), VLC(3, 6), VLC(5, 7), VLC(4, 7), VLC(3, 7), VLC(11, 9),
    VLC(10, 9), VLC(9, 9), VLC(17, 10), VLC(16, 10), VLC(15, 10), VLC(14, 10), VLC(13, 10), VLC(12, 10),
    VLC(11, 10), VLC(10, 10), VLC(9, 10), VLC(8, 10), VLC(7, 10), VLC(6, 10), VLC(5, 10), VLC(4, 10),
    VLC(7, 11), VLC(6, 11), VLC(5, 11), VLC(4, 11), VLC(3, 11), VLC(2, 11), VLC(3, 12), VLC(2, 12),
};
static const uint8_t dcVlcY[12] = { VLC(3, 3), VLC(3, 2), VLC(2, 2), VLC(2, 3), VLC(1, 3), VLC(1, 4),
    VLC(1, 5), VLC(1, 6), VLC(1, 7), VLC(1, 8), VLC(1, 9), VLC(1, 10) };
static const uint8_t dcVlcC[12] = { VLC(3, 2), VLC(2, 2), VLC(1, 2), VLC(1, 3), VLC(1, 4), VLC(1, 5),
    VLC(1, 6), VLC(1, 7), VLC(1, 8), VLC(1, 9), VLC(1, 10), VLC(1, 11) };

INLINE void putVlc(Bits *w, uint32_t v) { put(w, v >> 4, (int)(v & 15)); }

static uint8_t zigzagOfT[64]; // DCT output index -> zigzag position; constant once set

typedef struct Coefs {
    uint32_t hi, lo;        // nonzero levels, zigzag order, MSB first
    int16_t level[64];      // by zigzag position, only valid where nonzero
} Coefs;

// from: 0, or 1 to leave out an intra DC
NOINLINE void putCoefs(Bits *w, const Coefs *c, const VlcTable *t, int from)
{
    uint32_t hi = c->hi, lo = c->lo;
    int next = from;        // first position not coded yet
    do
    {
        int k;
        if(hi != 0)
        {
            k = __builtin_clz(hi);
            hi &= ~(0x80000000u >> k);
        }
        else
        {
            k = __builtin_clz(lo);
            lo &= ~(0x80000000u >> k);
            k += 32;
        }
        uint32_t last = (hi | lo) == 0, run = (uint32_t)(k - next);
        next = k + 1;
        int level = c->level[k];
        uint32_t sign = (uint32_t)level >> 31, a = (uint32_t)(level < 0 ? -level : level), max = t->maxLevel[last][run];
        if(a <= max)
        {
            uint32_t v = t->code[t->first[last][run] + a - 1];
            put(w, (v >> 4) << 1 | sign, (int)(v & 15) + 1);
            continue;
        }
        if(a - max <= max) // escape 1: level - max
        {
            uint32_t v = t->code[t->first[last][run] + a - max - 1];
            put(w, 3 << 1, 8);
            put(w, (v >> 4) << 1 | sign, (int)(v & 15) + 1);
            continue;
        }
        if(a < 28 && t->maxRun[last][a] + 1u <= run)
        {
            uint32_t r = run - t->maxRun[last][a] - 1;
            if(a <= t->maxLevel[last][r]) // escape 2: run - max - 1
            {
                uint32_t v = t->code[t->first[last][r] + a - 1];
                put(w, 3 << 2 | 2, 9);
                put(w, (v >> 4) << 1 | sign, (int)(v & 15) + 1);
                continue;
            }
        }
        put(w, (3u << 2 | 3) << 7 | last << 6 | run, 16);
        put(w, 1u << 13 | ((uint32_t)level & 0xFFF) << 1 | 1, 14);
    } while((hi | lo) != 0);
}

static void putDc(Bits *w, int diff, bool chroma)
{
    uint32_t a = (uint32_t)(diff < 0 ? -diff : diff);
    int size = a ? 32 - __builtin_clz(a) : 0;
    putVlc(w, chroma ? dcVlcC[size] : dcVlcY[size]);
    if(size)
    {
        put(w, (uint32_t)(diff < 0 ? diff - 1 : diff) & ((1u << size) - 1), size);
        if(size > 8)
            put(w, 1, 1);
    }
}

INLINE void putMvDiff(Bits *w, int d, int fcode)
{
    int range = 64 << (fcode - 1);
    if(d < -range / 2)
        d += range;
    else if(d >= range / 2)
        d -= range;
    if(d == 0)
        return put(w, 1, 1);
    uint32_t a = (uint32_t)(d < 0 ? -d : d) - 1;
    uint32_t v = mvVlc[(a >> (fcode - 1)) + 1];
    put(w, (v >> 4) << 1 | (d < 0), (int)(v & 15) + 1);
    if(fcode > 1)
        put(w, a & ((1u << (fcode - 1)) - 1), fcode - 1);
}

// About the bits of a vector difference, for the search
INLINE uint32_t mvBits(int dx, int dy)
{
    uint32_t a = (uint32_t)(dx < 0 ? -dx : dx), b = (uint32_t)(dy < 0 ? -dy : dy);
    return 2 * (uint32_t)(64 - __builtin_clz(a * 2 + 1) - __builtin_clz(b * 2 + 1));
}

// ---------------------------------------------------------------------------
// Inverse DCT, rows then columns, constants 2^14 * sqrt(2) * cos(i * pi / 16)

#define W1 22725
#define W2 21407
#define W3 19266
#define W4 16383
#define W5 12873
#define W6 8867
#define W7 4520

#define IDCT_1D(w02, w46, w13, w57, rounding, shift)                                     \
    int32_t e = smlad(w02, PACK16(W4, 0), rounding);                                      \
    int32_t a0 = smlad(w02, PACK16(0, W2), e), a3 = smlad(w02, PACK16(0, -W2), e);        \
    int32_t a1 = smlad(w02, PACK16(0, W6), e), a2 = smlad(w02, PACK16(0, -W6), e);        \
    int32_t b0 = smlad(w13, PACK16(W1, W3), 0), b1 = smlad(w13, PACK16(W3, -W7), 0);      \
    int32_t b2 = smlad(w13, PACK16(W5, -W1), 0), b3 = smlad(w13, PACK16(W7, -W5), 0);     \
    if((w46 | w57) != 0)                                                                  \
    {                                                                                     \
        a0 = smlad(w46, PACK16(W4, W6), a0); a1 = smlad(w46, PACK16(-W4, -W2), a1);       \
        a2 = smlad(w46, PACK16(-W4, W2), a2); a3 = smlad(w46, PACK16(W4, -W6), a3);       \
        b0 = smlad(w57, PACK16(W5, W7), b0); b1 = smlad(w57, PACK16(-W1, -W5), b1);       \
        b2 = smlad(w57, PACK16(W7, W3), b2); b3 = smlad(w57, PACK16(W3, -W1), b3);        \
    }                                                                                     \
    int32_t o0 = (a0 + b0) >> shift, o7 = (a0 - b0) >> shift, o1 = (a1 + b1) >> shift, o6 = (a1 - b1) >> shift; \
    int32_t o2 = (a2 + b2) >> shift, o5 = (a2 - b2) >> shift, o3 = (a3 + b3) >> shift, o4 = (a3 - b3) >> shift

// c: coefficients in natural order, cleared afterwards; rows: bit i: row i has any.
// Adds to (add) or replaces 8 x 8 pixels.
NOINLINE void idct(int16_t *c, uint32_t rows, uint8_t *dst, uint32_t stride, bool add)
{
    int16_t t[64] __attribute__((aligned(4))); // transposed
    for(int i = 0; i < 8; i++)
    {
        int16_t *o = t + i;
        if(!(rows >> i & 1))
        {
            o[0] = o[8] = o[16] = o[24] = o[32] = o[40] = o[48] = o[56] = 0;
            continue;
        }
        u32a *in = (u32a *)(c + 8 * i);
        uint32_t p = in[0], q = in[1], r = in[2], s = in[3];
        in[0] = in[1] = in[2] = in[3] = 0;
        if(((p >> 16) | q | r | s) == 0)
        {
            o[0] = o[8] = o[16] = o[24] = o[32] = o[40] = o[48] = o[56] = (int16_t)(p << 3);
            continue;
        }
        uint32_t w02 = pkhbt(p, q), w13 = pkhtb(q, p), w46 = pkhbt(r, s), w57 = pkhtb(s, r);
        IDCT_1D(w02, w46, w13, w57, 1 << 10, 11);
        o[0] = (int16_t)o0; o[8] = (int16_t)o1; o[16] = (int16_t)o2; o[24] = (int16_t)o3;
        o[32] = (int16_t)o4; o[40] = (int16_t)o5; o[48] = (int16_t)o6; o[56] = (int16_t)o7;
    }
    for(int i = 0; i < 8; i++) // column i is row i of t
    {
        const u32a *in = (const u32a *)(t + 8 * i);
        uint32_t p = in[0], q = in[1], r = in[2], s = in[3];
        uint32_t w02 = pkhbt(p, q), w13 = pkhtb(q, p), w46 = pkhbt(r, s), w57 = pkhtb(s, r);
        IDCT_1D(w02, w46, w13, w57, 32 * W4, 20);
        // two pixels at a time; the sums fit in 16 bits
        uint8_t *d = dst + i;
#define STORE(a, b, ra, rb)                                                              \
        {                                                                                 \
            uint32_t v = pkhbt((uint32_t)(a), (uint32_t)(b));                             \
            if(add)                                                                       \
                v = sadd16(v, d[(ra) * stride] | (uint32_t)d[(rb) * stride] << 16);       \
            v = clip8x2(v);                                                               \
            d[(ra) * stride] = (uint8_t)v;                                                \
            d[(rb) * stride] = (uint8_t)(v >> 16);                                        \
        }
        STORE(o0, o1, 0, 1) STORE(o2, o3, 2, 3) STORE(o4, o5, 4, 5) STORE(o6, o7, 6, 7)
#undef STORE
    }
}

// Only a DC: what idct() does then
static void idctDc(int dc, uint8_t *dst, uint32_t stride, bool add)
{
    int32_t v = (W4 * ((int16_t)(dc * 8) + 32)) >> 20;
    uint32_t vv = pkhbt((uint32_t)v, (uint32_t)v);
    for(int y = 0; y < 8; y++, dst += stride)
        for(int x = 0; x < 8; x += 4)
        {
            uint32_t p = add ? *(u32a *)(dst + x) : 0;
            uint32_t e = clip8x2(sadd16(uxtb16(p), vv)), o = clip8x2(sadd16(uxtb16r8(p), vv));
            *(u32a *)(dst + x) = e | o << 8;
        }
}

// ---------------------------------------------------------------------------
// Color conversion of one MB to bytes. jpeg.c's converter also hashes and writes 16-bit blocks, in
// one loop too large for the registers; in small loops this takes less than half the time.

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
INLINE int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return __smlabt((int32_t)a, (int32_t)b, c); }
// lo[15:0] | (hi << 1)[31:16]
INLINE uint32_t pkhbt1(uint32_t lo, uint32_t hi)
{
    uint32_t r;
    __asm__("pkhbt %0, %1, %2, lsl #1" : "=r"(r) : "r"(lo), "r"(hi));
    return r;
}
#else
INLINE int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * hi16(b) + c; }
INLINE uint32_t pkhbt1(uint32_t lo, uint32_t hi) { return (lo & 0xFFFF) | ((hi << 1) & 0xFFFF0000u); }
#endif

// Four results with 15 fraction bits, 0..255, to bytes
INLINE uint32_t pack4(int32_t y0, int32_t y1, int32_t y2, int32_t y3)
{
    uint32_t e = pkhbt1((uint32_t)y0 >> 15, (uint32_t)y2), o = pkhbt1((uint32_t)y1 >> 15, (uint32_t)y3);
    return e | o << 8;
}

#define CHROMA_BIAS ((128 << 15) + (1 << 14))

NOINLINE void convert888(Tile *t, const uint8_t *fb, uint32_t stride)
{
    const uint8_t *src = fb;
    u32a *d = (u32a *)t->y;
    for(int y = 0; y < 16; y++, src += stride)
    {
        const u32a *s = (const u32a *)src;
        const uint32_t kBR = PACK16(YC_B, YC_R), kG = YC_G;
        for(int x = 0; x < 4; x++, s += 3) // 4 pixels: (B0 G0 R0 B1) (G1 R1 B2 G2) (R2 B3 G3 R3)
        {
            uint32_t w0 = s[0], w1 = s[1], w2 = s[2];
            uint32_t e0 = uxtb16(w0), o0 = uxtb16r8(w0), e1 = uxtb16(w1), o1 = uxtb16r8(w1);
            int32_t y0 = smlad(e0, kBR, 1 << 14), y1 = smlatb(o0, kBR, 1 << 14), y2 = smlatb(e1, kBR, 1 << 14);
            uint32_t e2 = uxtb16(w2), o2 = uxtb16r8(w2);
            y0 = smlabb(o0, kG, y0);
            y1 = smlabb(e1, kG, y1);
            y2 = smlatb(o1, kG, y2);
            int32_t y3 = smlad(o2, kBR, 1 << 14);
            y1 = smlabt(o1, kBR, y1);
            y2 = smlabt(e2, kBR, y2);
            y3 = smlatb(e2, kG, y3);
            *d++ = pack4(y0, y1, y2, y3);
        }
    }
    uint8_t *cb = t->u, *cr = t->v;
    for(int y = 0; y < 8; y++, fb += 2 * stride)
    {
        const u32a *s = (const u32a *)fb;
        for(int x = 0; x < 4; x++)
        {
            const u32a *s1 = (const u32a *)((const uint8_t *)s + stride);
            uint32_t m0 = uhadd8(s[0], s1[0]), m1 = uhadd8(s[1], s1[1]), m2 = uhadd8(s[2], s1[2]);
            s += 3;
            uint32_t a = uhadd8(m0, m0 >> 24 | m1 << 8), b = uhadd8(m1 >> 16 | m2 << 16, m2 >> 8); // averages, B G R x
            uint32_t br = uxtb16(a), g = uxtb16r8(a);
            int32_t u0 = smlad(br, PACK16(CB_B, CB_R), CHROMA_BIAS), v0 = smlad(br, PACK16(CR_B, CR_R), CHROMA_BIAS);
            br = uxtb16(b);
            u0 = smlabb(g, (uint32_t)CB_G, u0);
            v0 = smlabb(g, (uint32_t)CR_G, v0);
            g = uxtb16r8(b);
            int32_t u1 = smlad(br, PACK16(CB_B, CB_R), CHROMA_BIAS), v1 = smlad(br, PACK16(CR_B, CR_R), CHROMA_BIAS);
            u1 = smlabb(g, (uint32_t)CB_G, u1);
            v1 = smlabb(g, (uint32_t)CR_G, v1);
            cb[0] = (uint8_t)(u0 >> 15); cb[1] = (uint8_t)(u1 >> 15);
            cr[0] = (uint8_t)(v0 >> 15); cr[1] = (uint8_t)(v1 >> 15);
            cb += 2;
            cr += 2;
        }
    }
}

NOINLINE void convert8888(Tile *t, const uint8_t *fb, uint32_t stride)
{
    const uint8_t *src = fb;
    u32a *d = (u32a *)t->y;
    for(int y = 0; y < 16; y++, src += stride)
    {
        const u32a *s = (const u32a *)src;
        const uint32_t kBR = PACK16(YC_B, YC_R), kG = YC_G;
        for(int x = 0; x < 4; x++, s += 4) // (A B G R)
        {
            uint32_t w0 = s[0], w1 = s[1], w2 = s[2], w3 = s[3];
            int32_t y0 = smlad(uxtb16r8(w0), kBR, 1 << 14), y1 = smlad(uxtb16r8(w1), kBR, 1 << 14);
            int32_t y2 = smlad(uxtb16r8(w2), kBR, 1 << 14), y3 = smlad(uxtb16r8(w3), kBR, 1 << 14);
            y0 = smlatb(uxtb16(w0), kG, y0);
            y1 = smlatb(uxtb16(w1), kG, y1);
            y2 = smlatb(uxtb16(w2), kG, y2);
            y3 = smlatb(uxtb16(w3), kG, y3);
            *d++ = pack4(y0, y1, y2, y3);
        }
    }
    uint8_t *cb = t->u, *cr = t->v;
    for(int y = 0; y < 8; y++, fb += 2 * stride)
    {
        const u32a *s = (const u32a *)fb;
        for(int x = 0; x < 8; x++, s += 2)
        {
            const u32a *s1 = (const u32a *)((const uint8_t *)s + stride);
            uint32_t m = uhadd8(uhadd8(s[0], s1[0]), uhadd8(s[1], s1[1]));
            uint32_t br = uxtb16r8(m), g = uxtb16(m);
            int32_t u = smlad(br, PACK16(CB_B, CB_R), CHROMA_BIAS), v = smlad(br, PACK16(CR_B, CR_R), CHROMA_BIAS);
            *cb++ = (uint8_t)(smlatb(g, (uint32_t)CB_G, u) >> 15);
            *cr++ = (uint8_t)(smlatb(g, (uint32_t)CR_G, v) >> 15);
        }
    }
}

// 16-bit formats, two pixels per word: each color's pair is moved to bits 0 and 16 and multiplied at
// once (luma with 8 fraction bits, at most 65535). Shifts, mask of green and full scale of each color:
INLINE void convert16(Tile *t, const uint8_t *fb, uint32_t stride, int rs, int gs, int bs, uint32_t rbMask,
                      uint32_t gMask)
{
    const float rb = 255.0f / (float)rbMask, gr = 255.0f / (float)gMask;
    const uint32_t kr = (uint32_t)(0.299f * 256 * rb), kg = (uint32_t)(0.587f * 256 * gr), kb = (uint32_t)(0.114f * 256 * rb);
    const uint32_t rbm = rbMask * 0x00010001u, gm = gMask * 0x00010001u;
    const uint8_t *src = fb;
    u32a *d = (u32a *)t->y;
    for(int y = 0; y < 16; y++, src += stride)
    {
        const u32a *s = (const u32a *)src;
        for(int x = 0; x < 4; x++, s += 2)
        {
            uint32_t a = s[0], b = s[1];
            a = (a >> rs & rbm) * kr + (a >> gs & gm) * kg + (a >> bs & rbm) * kb + 0x00800080u; // pixels 0 1
            b = (b >> rs & rbm) * kr + (b >> gs & gm) * kg + (b >> bs & rbm) * kb + 0x00800080u; // pixels 2 3
            uint32_t e = pkhbt(a, b), o = pkhtb(b, a);
            *d++ = uxtb16r8(e) | (o & 0xFF00FF00u);
        }
    }
    // Sums of 4 pixels, 16 fraction bits
    const int32_t ur = (int32_t)(-0.168736f * 16384 * rb), ug = (int32_t)(-0.331264f * 16384 * gr), ub = (int32_t)(0.5f * 16384 * rb);
    const int32_t vr = ub, vg = (int32_t)(-0.418688f * 16384 * gr), vb = (int32_t)(-0.081312f * 16384 * rb);
    uint8_t *cb = t->u, *cr = t->v;
    for(int y = 0; y < 8; y++, fb += 2 * stride)
    {
        const u32a *s = (const u32a *)fb;
        for(int x = 0; x < 8; x++, s++)
        {
            uint32_t a = s[0], b = *(const u32a *)((const uint8_t *)s + stride);
            uint32_t r2 = (a >> rs & rbm) + (b >> rs & rbm), g2 = (a >> gs & gm) + (b >> gs & gm), b2 = (a >> bs & rbm) + (b >> bs & rbm);
            int32_t r = (int32_t)((r2 & 0xFFFF) + (r2 >> 16)), g = (int32_t)((g2 & 0xFFFF) + (g2 >> 16)), bl = (int32_t)((b2 & 0xFFFF) + (b2 >> 16));
            *cb++ = (uint8_t)((ur * r + ug * g + ub * bl + (128 << 16) + (1 << 15)) >> 16);
            *cr++ = (uint8_t)((vr * r + vg * g + vb * bl + (128 << 16) + (1 << 15)) >> 16);
        }
    }
}

NOINLINE void convert565(Tile *t, const uint8_t *fb, uint32_t stride) { convert16(t, fb, stride, 11, 5, 0, 31, 63); }
NOINLINE void convert5551(Tile *t, const uint8_t *fb, uint32_t stride) { convert16(t, fb, stride, 11, 6, 1, 31, 31); }
NOINLINE void convert4444(Tile *t, const uint8_t *fb, uint32_t stride) { convert16(t, fb, stride, 12, 8, 4, 15, 15); }

// ---------------------------------------------------------------------------
// Motion

// (a + b + 1 - floor) >> 1
INLINE uint32_t avg2(uint32_t a, uint32_t b, uint32_t up) // up: 0x01010101 or 0
{
    return uhadd8(a, b) + ((a ^ b) & up);
}

// Half pixel prediction; fx, fy: 0 or 1; the last row/column + 1 is only read when needed
INLINE void predict(uint8_t *dst, uint32_t dstStride, const uint8_t *s, uint32_t stride, int w, int h,
                    int fx, int fy, uint32_t round)
{
    uint32_t up = round ? 0 : 0x01010101u;
    if(!fx && !fy)
        for(int y = 0; y < h; y++, s += stride, dst += dstStride)
            for(int x = 0; x < w; x += 4)
                *(u32a *)(dst + x) = load32(s + x);
    else if(!fy)
        for(int y = 0; y < h; y++, s += stride, dst += dstStride)
            for(int x = 0; x < w; x += 4)
                *(u32a *)(dst + x) = avg2(load32(s + x), load32(s + x + 1), up);
    else if(!fx)
        for(int x = 0; x < w; x += 4) // by columns: each word is loaded once
        {
            const uint8_t *p = s + x;
            uint8_t *d = dst + x;
            uint32_t a = load32(p);
            for(int y = 0; y < h; y++, d += dstStride)
            {
                uint32_t b = load32(p += stride);
                *(u32a *)d = avg2(a, b, up);
                a = b;
            }
        }
    else
    {
        uint32_t k = round ? 0x00010001u : 0x00020002u;
        for(int x = 0; x < w; x += 4)
        {
            const uint8_t *p = s + x;
            uint8_t *d = dst + x;
            uint32_t a = load32(p), b = load32(p + 1);
            uint32_t e = uxtb16(a) + uxtb16(b), o = uxtb16r8(a) + uxtb16r8(b);
            for(int y = 0; y < h; y++, d += dstStride)
            {
                p += stride;
                a = load32(p);
                b = load32(p + 1);
                uint32_t e1 = uxtb16(a) + uxtb16(b), o1 = uxtb16r8(a) + uxtb16r8(b);
                *(u32a *)d = (((e + e1 + k) >> 2) & 0x00FF00FFu) | (((o + o1 + k) >> 2) & 0x00FF00FFu) << 8;
                e = e1;
                o = o1;
            }
        }
    }
}

NOINLINE void predictLuma(uint8_t *dst, const uint8_t *s, int fx, int fy, uint32_t round)
{
    predict(dst, 16, s, WIDTH, 16, 16, fx, fy, round);
}

NOINLINE void predictChroma(uint8_t *dst, const uint8_t *s, int fx, int fy, uint32_t round)
{
    predict(dst, 8, s, WIDTH / 2, 8, 8, fx, fy, round);
}

// 16 x 16, gives up once the sum reaches `limit`. (With every second row only, the search
// got lost in scrolling pixel art: 2 to 3 times the size.)
NOINLINE uint32_t sad16(const uint8_t *cur, const uint8_t *ref, uint32_t limit)
{
    const u32a *c = (const u32a *)cur;
    uint32_t sad = 0;
    for(int y = 0; y < 16; y += 2)
    {
        uint32_t a = load32(ref), b = load32(ref + 4);
        sad = usada8(c[0], a, sad);
        a = load32(ref + 8);
        sad = usada8(c[1], b, sad);
        b = load32(ref + 12);
        sad = usada8(c[2], a, sad);
        ref += WIDTH;
        a = load32(ref);
        sad = usada8(c[3], b, sad);
        b = load32(ref + 4);
        sad = usada8(c[4], a, sad);
        a = load32(ref + 8);
        sad = usada8(c[5], b, sad);
        b = load32(ref + 12);
        sad = usada8(c[6], a, sad);
        ref += WIDTH;
        sad = usada8(c[7], b, sad);
        c += 8;
        if(sad >= limit)
            return sad;
    }
    return sad;
}

// The same at a half pixel position (rounding down, good enough to choose); ref2: the other neighbor
NOINLINE uint32_t sad16Half(const uint8_t *cur, const uint8_t *ref, const uint8_t *ref2, uint32_t limit)
{
    const u32a *c = (const u32a *)cur;
    uint32_t sad = 0;
    for(int y = 0; y < 16; y++, ref += WIDTH, ref2 += WIDTH, c += 4)
    {
        sad = usada8(c[0], uhadd8(load32(ref), load32(ref2)), sad);
        sad = usada8(c[1], uhadd8(load32(ref + 4), load32(ref2 + 4)), sad);
        sad = usada8(c[2], uhadd8(load32(ref + 8), load32(ref2 + 8)), sad);
        sad = usada8(c[3], uhadd8(load32(ref + 12), load32(ref2 + 12)), sad);
        if(y == 7 && sad >= limit)
            break;
    }
    return sad;
}

INLINE uint32_t sad8(const uint8_t *a, const uint8_t *b, uint32_t stride)
{
    uint32_t sad = 0;
    for(int y = 0; y < 8; y++, a += stride, b += stride)
    {
        sad = usada8(((const u32a *)a)[0], ((const u32a *)b)[0], sad);
        sad = usada8(((const u32a *)a)[1], ((const u32a *)b)[1], sad);
    }
    return sad;
}

// How much the luma differs from its mean: what intra coding would have to code
NOINLINE uint32_t deviation(const uint8_t *cur)
{
    const u32a *c = (const u32a *)cur;
    uint32_t sum = 0, dev = 0;
    for(int i = 0; i < 64; i++)
        sum = usada8(c[i], 0, sum);
    uint32_t mean = ((sum + 128) >> 8) * 0x01010101u;
    for(int i = 0; i < 64; i++)
        dev = usada8(c[i], mean, dev);
    return dev;
}

typedef struct Search {
    const uint8_t *cur, *ref;   // the MB, and the same place in the reference
    int minX, maxX, minY, maxY; // full pixels
    Mv pred;
    uint32_t lambda;
    uint32_t cost;              // best
    int x, y;
} Search;

INLINE bool tryMv(Search *s, int x, int y)
{
    if(x < s->minX || x > s->maxX || y < s->minY || y > s->maxY)
        return false;
    uint32_t rate = s->lambda * mvBits(2 * x - s->pred.x, 2 * y - s->pred.y);
    if(rate >= s->cost)
        return false;
    uint32_t c = rate + sad16(s->cur, s->ref + y * WIDTH + x, s->cost - rate);
    if(c >= s->cost)
        return false;
    s->cost = c;
    s->x = x;
    s->y = y;
    return true;
}

INLINE int median(int a, int b, int c)
{
    int lo = a < b ? a : b, hi = a < b ? b : a;
    return c < lo ? lo : (c > hi ? hi : c);
}

INLINE int fullPel(int v) { return (v + (v < 0)) / 2; }

// Returns the SAD; *out in half pixels
static uint32_t searchMotion(const Ctx *c, const Tile *cur, uint32_t mx, uint32_t my, bool firstRow, Mv pred, Mv *out)
{
    const Mv *mv = &c->mv[my * MBS_X + mx];
    int range = (16 << (c->fcode - 1)) - 1, x0 = (int)mx * 16, y0 = (int)my * 16;
    Search s = { .cur = cur->y, .ref = c->y + y0 * WIDTH + x0, .pred = pred, .lambda = (uint32_t)c->q, .cost = 1u << 30 };
    s.minX = -x0 > -range ? -x0 : -range;
    s.maxX = WIDTH - 16 - x0 < range ? WIDTH - 16 - x0 : range;
    s.minY = -y0 > -range ? -y0 : -range;
    s.maxY = (int)c->height - 16 - y0 < range ? (int)c->height - 16 - y0 : range;

    uint32_t enough = (uint32_t)c->q * 100 < 256 ? 256 : (uint32_t)c->q * 100; // most blocks will be zero anyway
    // As good as around here: stop there
    const uint16_t *near = &c->sad[my * MBS_X + mx];
    uint32_t local = near[0]; // the last frame's
    if(mx > 0 && near[-1] < local)
        local = near[-1];
    if(!firstRow && near[-MBS_X] < local)
        local = near[-MBS_X];
    const uint32_t around = local;
    if(local > enough)
        enough = local < enough * 2 ? local : enough * 2;
    tryMv(&s, 0, 0);
    if(s.cost > enough)
    {
        Mv cand[5] = { pred, mv[0] }; // mv[0]: still the last frame's vector
        int n = 2;
        if(mx > 0)
            cand[n++] = mv[-1];
        if(!firstRow)
        {
            cand[n++] = mv[-MBS_X];
            if(mx < MBS_X - 1)
                cand[n++] = mv[1 - MBS_X];
        }
        for(int i = 0; i < n; i++)
        {
            int x = fullPel(cand[i].x), y = fullPel(cand[i].y);
            bool seen = x == 0 && y == 0;
            for(int j = 0; j < i; j++)
                seen |= x == fullPel(cand[j].x) && y == fullPel(cand[j].y);
            if(!seen)
                tryMv(&s, x, y);
        }
        if(s.cost > 2048 && s.cost > 2 * around) // much worse than around here: look further away
        {
            static const int8_t far[][2] = { { 0, -4 }, { 0, 4 }, { -4, 0 }, { 4, 0 }, { 0, -8 }, { 0, 8 }, { -8, 0 },
                { 8, 0 }, { -6, -6 }, { 6, -6 }, { -6, 6 }, { 6, 6 }, { 0, -14 }, { 0, 14 }, { -14, 0 }, { 14, 0 } };
            int x = s.x, y = s.y;
            for(uint32_t i = 0; i < sizeof(far) / sizeof(far[0]); i++)
                tryMv(&s, x + far[i][0], y + far[i][1]);
        }
        for(int step = s.cost > 2048 ? 2 : 1; step > 0; step--)
        {
            int from = -1; // the direction we came from needs no second look
            for(int i = 0; i < 16 && s.cost > enough; i++)
            {
                int x = s.x, y = s.y, to = -1;
                if(from != 0 && tryMv(&s, x, y - step)) to = 1;
                if(from != 1 && tryMv(&s, x, y + step)) to = 0;
                if(from != 2 && tryMv(&s, x - step, y)) to = 3;
                if(from != 3 && tryMv(&s, x + step, y)) to = 2;
                if(to < 0)
                    break;
                from = to;
            }
        }
    }

    int bx = 2 * s.x, by = 2 * s.y;
    uint32_t best = s.cost;
    if(best > enough)
    {
        const uint8_t *r = s.ref + s.y * WIDTH + s.x;
        uint32_t side[4] = { ~0u, ~0u, ~0u, ~0u };
        int x = bx, y = by;
#define HALF(slot, dx, dy, a, b)                                                                    \
        {                                                                                            \
            uint32_t rate = s.lambda * mvBits(x + (dx) - pred.x, y + (dy) - pred.y);                 \
            uint32_t v = rate + sad16Half(s.cur, a, b, best);                                         \
            if((slot) >= 0)                                                                          \
                side[(slot) & 3] = v;                                                                \
            if(v < best)                                                                             \
            {                                                                                        \
                best = v; bx = x + (dx); by = y + (dy);                                              \
            }                                                                                        \
        }
        bool l = s.x > s.minX, ri = s.x < s.maxX, u = s.y > s.minY, d = s.y < s.maxY;
        if(l) HALF(0, -1, 0, r - 1, r)
        if(ri) HALF(1, 1, 0, r, r + 1)
        if(u) HALF(2, 0, -1, r - WIDTH, r)
        if(d) HALF(3, 0, 1, r, r + WIDTH)
        // Diagonal: only the quarter between the better sides, approximated by its two corners
        if(best < s.cost && l && ri && u && d)
        {
            int dx = side[0] < side[1] ? -1 : 1, dy = side[2] < side[3] ? -1 : 1;
            HALF(-1, dx, dy, r, r + dy * WIDTH + dx)
        }
#undef HALF
    }
    out->x = (int16_t)bx;
    out->y = (int16_t)by;
    return best - s.lambda * mvBits(bx - pred.x, by - pred.y);
}

// ---------------------------------------------------------------------------
// Blocks

// Levels of a block after fdctFast. Inter: |F| / 2q - 1/4 (dead zone), intra: |F| / 2q, rounded down
NOINLINE bool quantize(const Ctx *c, const int16_t *blk, bool intra, Coefs *out)
{
    const u32a *p = (const u32a *)blk;
    const uint32_t *thr = c->thr[intra], *thr2 = c->thr2[intra];
    uint32_t masks[2];
    for(int h = 0; h < 2; h++)
    {
        uint32_t m = 0;
#pragma GCC unroll 4
        for(int i = 0; i < 16; i++)
            m = m << 1 | outside(*p++, *thr++, *thr2++);
        masks[h] = m;
    }
    uint32_t hi = 0, lo = 0, bias = intra ? 0 : 1u << 14;
    if(intra)
        masks[0] &= ~0x8000u; // the DC
    for(int h = 0; h < 2; h++)
        for(uint32_t m = masks[h]; m != 0;)
        {
            int z = __builtin_clz(m);
            m &= ~(0x80000000u >> z);
            int t = h * 32 + (z < 16 ? 2 * z + 1 : 2 * (z - 16));
            int v = blk[t];
            uint32_t a = (uint32_t)(v < 0 ? -v : v), l = a * c->qmul[t];
            l = l > bias ? (l - bias) >> 16 : 0;
            l = l < 1 ? 1 : (l > 2047 ? 2047 : l);
            int k = zigzagOfT[t];
            out->level[k] = (int16_t)(v < 0 ? -(int)l : (int)l);
            if(k < 32)
                hi |= 0x80000000u >> k;
            else
                lo |= 0x80000000u >> (k - 32);
        }
    out->hi = hi;
    out->lo = lo;
    return (hi | lo) != 0;
}

// A few lone +-1 cost more than they improve
INLINE bool worthless(const Coefs *b)
{
    uint32_t hi = b->hi, lo = b->lo;
    if(lo != 0 && (hi != 0 || (lo & (lo - 1)) != 0))
        return false;
    if(hi & 0xFC000000u || (hi & (hi - 1)) != 0) // one of the first 6, or more than one
        return false;
    int k = hi ? __builtin_clz(hi) : 32 + __builtin_clz(lo);
    return b->level[k] == 1 || b->level[k] == -1;
}

// Dequantizes into natural order; returns the rows with coefficients
INLINE uint32_t dequantize(const Coefs *b, int q, int16_t *c)
{
    uint32_t rows = 0;
    int add = q - !(q & 1);
    for(int h = 0; h < 2; h++)
        for(uint32_t m = h ? b->lo : b->hi; m != 0;)
        {
            int k = __builtin_clz(m);
            m &= ~(0x80000000u >> k);
            k += h * 32;
            int l = b->level[k], n = zigzag[k];
            c[n] = (int16_t)(l > 0 ? 2 * q * l + add : 2 * q * l - add);
            rows |= 1u << (n >> 3);
        }
    return rows;
}

INLINE void reconstruct(const Coefs *b, int q, int dc, int16_t *c, uint8_t *dst, uint32_t stride, bool add)
{
    if((b->lo | (b->hi & 0x7FFFFFFFu)) == 0 && (!add || (b->hi >> 31) != 0))
    {
        if(add)
            dc = b->level[0] > 0 ? 2 * q * b->level[0] + q - !(q & 1) : 2 * q * b->level[0] - q + !(q & 1);
        idctDc(dc, dst, stride, add);
        return;
    }
    uint32_t rows = dequantize(b, q, c);
    if(!add)
    {
        c[0] = (int16_t)dc;
        rows |= 1;
    }
    idct(c, rows, dst, stride, add);
}

// The input of the DCT: pixels - prediction, or - 128 (pred NULL)
INLINE void difference(int16_t *blk, const uint8_t *cur, const uint8_t *pred, uint32_t stride)
{
    u32a *d = (u32a *)blk;
    for(int i = 0; i < 16; i++, d += 2)
    {
        uint32_t c = *(const u32a *)cur, e = uxtb16(c), o = uxtb16r8(c);
        uint32_t p = pred ? *(const u32a *)pred : 0x80808080u;
        cur += i & 1 ? stride - 4 : 4;
        if(pred)
            pred += i & 1 ? stride - 4 : 4;
        e = ssub16(e, uxtb16(p));
        o = ssub16(o, uxtb16r8(p));
        d[0] = pkhbt(e, o);
        d[1] = pkhtb(o, e);
    }
}

// DC prediction from the blocks to the left, above and above left (1024: none, not intra, other packet)
static int predictDc(const Ctx *c, uint32_t mb, bool left, bool up, int b)
{
    const int off = MBS_X;
    int a = 1024, ab = 1024, d = 1024; // left, above left, above
#define DC(avail, idx, blk) ((avail) && c->intra[idx] ? c->dc[idx][blk] : 1024)
    switch(b)
    {
        case 0: a = DC(left, mb - 1, 1); ab = DC(left && up, mb - off - 1, 3); d = DC(up, mb - off, 2); break;
        case 1: a = c->dc[mb][0]; ab = DC(up, mb - off, 2); d = DC(up, mb - off, 3); break;
        case 2: a = DC(left, mb - 1, 3); ab = DC(left, mb - 1, 1); d = c->dc[mb][0]; break;
        case 3: a = c->dc[mb][2]; ab = c->dc[mb][0]; d = c->dc[mb][1]; break;
        default: a = DC(left, mb - 1, b); ab = DC(left && up, mb - off - 1, b); d = DC(up, mb - off, b); break;
    }
#undef DC
    int h = a - ab, v = ab - d;
    return (h < 0 ? -h : h) < (v < 0 ? -v : v) ? d : a;
}

// ---------------------------------------------------------------------------
// A slice: consecutive rows of MBs

INLINE uint32_t slotOf(const Slice *s, uint32_t r) { return r < s->held ? r : s->held + (r - s->held) % RING; }

static void writeBack(Ctx *c, const Slice *s, uint32_t r)
{
    uint32_t slot = slotOf(s, r), row = s->firstRow + r;
    const Tile *t = s->tiles + slot * MBS_X;
    const uint8_t *done = s->done + slot * MBS_X;
    for(uint32_t mx = 0; mx < MBS_X; mx++, t++)
    {
        if(!done[mx])
            continue;
        const u32a *p = (const u32a *)t->y;
        uint8_t *d = c->y + row * 16 * WIDTH + mx * 16;
        for(int y = 0; y < 16; y++, d += WIDTH, p += 4)
        {
            uint32_t a = p[0], b = p[1], e = p[2], f = p[3];
            ((u32a *)d)[0] = a; ((u32a *)d)[1] = b; ((u32a *)d)[2] = e; ((u32a *)d)[3] = f;
        }
        for(int pl = 0; pl < 2; pl++)
        {
            d = (pl ? c->v : c->u) + row * 8 * (WIDTH / 2) + mx * 8;
            for(int y = 0; y < 8; y++, d += WIDTH / 2, p += 2)
            {
                uint32_t a = p[0], b = p[1];
                ((u32a *)d)[0] = a; ((u32a *)d)[1] = b;
            }
        }
    }
}

static void encodeMb(Ctx *c, Slice *s, uint32_t mx, uint32_t r, const Tile *cur, Tile *rec, int16_t *coef)
{
    Bits *w = &s->w;
    uint32_t row = s->firstRow + r, mb = row * MBS_X + mx;
    int16_t blk[64] __attribute__((aligned(4)));
    Coefs co[6];
    const uint8_t *const curB[6] = { cur->y, cur->y + 8, cur->y + 128, cur->y + 136, cur->u, cur->v };
    uint8_t *const recB[6] = { rec->y, rec->y + 8, rec->y + 128, rec->y + 136, rec->u, rec->v };
    Mv *mvp = &c->mv[mb], mv = { 0, 0 }, pred = { 0, 0 };
    bool intra = c->key;
    int q = c->q;

    if(!intra)
    {
        // Vector prediction within the packet
        Mv none = { 0, 0 }, a = mx > 0 ? mvp[-1] : none;
        if(r == 0)
            pred = a;
        else
        {
            Mv b = mvp[-MBS_X], d = mx < MBS_X - 1 ? mvp[1 - MBS_X] : none;
            pred.x = (int16_t)median(a.x, b.x, d.x);
            pred.y = (int16_t)median(a.y, b.y, d.y);
        }
        uint32_t sad = searchMotion(c, cur, mx, row, r == 0, pred, &mv);
        c->sad[mb] = (uint16_t)sad;
        if(c->age[mb] >= REFRESH_AGE)
            intra = true;
        else if(sad > 1024)
            intra = deviation(cur->y) + 512 < sad;
    }

    if(intra)
    {
        uint32_t cbp = 0;
        int dcDiff[6];
        for(int b = 0; b < 6; b++)
        {
            int scale = c->dcScale[b > 3];
            difference(blk, curB[b], NULL, b < 4 ? 16 : 8);
            fdctFast(blk);
            if(quantize(c, blk, true, &co[b]))
                cbp |= 32u >> b;
            int dc = (blk[0] + 8 * 1024 + 4 * scale) / (8 * scale);
            dcDiff[b] = dc - (predictDc(c, mb, mx > 0, r > 0, b) + scale / 2) / scale;
            c->dc[mb][b] = (int16_t)(dc * scale);
        }
        if(c->key)
            putVlc(w, mcbpcI[cbp & 3]);
        else
        {
            put(w, 0, 1);
            putVlc(w, mcbpcPIntra[cbp & 3]);
        }
        put(w, 0, 1); // no AC prediction
        putVlc(w, cbpyVlc[cbp >> 2]);
        for(int b = 0; b < 6; b++)
        {
            putDc(w, dcDiff[b], b > 3);
            if(cbp & (32u >> b))
                putCoefs(w, &co[b], &vlcIntra, 1);
            reconstruct(&co[b], q, c->dc[mb][b], coef, recB[b], b < 4 ? 16 : 8, false);
        }
        *mvp = (Mv){ 0, 0 };
        c->intra[mb] = 1;
        c->age[mb] = (uint8_t)(mb * 7 % 32); // so that they are not all refreshed in the same frame
        s->done[slotOf(s, r) * MBS_X + mx] = 1;
        return;
    }

    int cx = mv.x >> 1 | (mv.x & 1), cy = mv.y >> 1 | (mv.y & 1);
    uint32_t cOff = (uint32_t)((int)(row * 8) + (cy >> 1)) * (WIDTH / 2) + (uint32_t)((int)(mx * 8) + (cx >> 1));
    predictLuma(rec->y, c->y + ((int)(row * 16) + (mv.y >> 1)) * WIDTH + (int)(mx * 16) + (mv.x >> 1), mv.x & 1, mv.y & 1, c->round);
    predictChroma(rec->u, c->u + cOff, cx & 1, cy & 1, c->round);
    predictChroma(rec->v, c->v + cOff, cx & 1, cy & 1, c->round);

    uint32_t cbp = 0;
    for(int b = 0; b < 6; b++)
    {
        uint32_t stride = b < 4 ? 16 : 8;
        // |F| <= SAD / 4, and much less unless the difference looks like one of the cosines
        if(sad8(curB[b], recB[b], stride) < (uint32_t)q * 22)
            continue;
        difference(blk, curB[b], recB[b], stride);
        fdctFast(blk);
        if(quantize(c, blk, false, &co[b]) && !worthless(&co[b]))
            cbp |= 32u >> b;
    }
    *mvp = mv;
    c->intra[mb] = 0;
    if(cbp == 0 && mv.x == 0 && mv.y == 0)
    {
        put(w, 1, 1); // the reference stays as it is
        return;
    }
    put(w, 0, 1);
    putVlc(w, mcbpcPInter[cbp & 3]);
    putVlc(w, cbpyVlc[15 - (cbp >> 2)]);
    putMvDiff(w, mv.x - pred.x, c->fcode);
    putMvDiff(w, mv.y - pred.y, c->fcode);
    for(int b = 0; b < 6; b++)
        if(cbp & (32u >> b))
        {
            putCoefs(w, &co[b], &vlcInter, 0);
            reconstruct(&co[b], q, 0, coef, recB[b], b < 4 ? 16 : 8, true);
        }
    c->age[mb]++;
    s->done[slotOf(s, r) * MBS_X + mx] = 1;
    int ax = mv.x < 0 ? -mv.x : mv.x, ay = mv.y < 0 ? -mv.y : mv.y;
    ax = ax > ay ? ax : ay;
    if(ax > s->maxMv)
        s->maxMv = ax;
}

static void encodeSlice(void *arg, uint32_t index)
{
    Ctx *c = arg;
    Slice *s = &c->slice[index];
    const CodecFrame *f = c->frame;
    Tile cur;
    int16_t coef[64] __attribute__((aligned(4)));
    const uint32_t bpp = bytesPerPixel(f->format);
    memset(coef, 0, sizeof(coef));
    for(uint32_t r = 0; r < s->rows; r++)
    {
        uint32_t row = s->firstRow + r, slot = slotOf(s, r), coded = 0;
        uint8_t *done = s->done + slot * MBS_X;
        memset(done, 0, MBS_X);
        uint32_t now[MBS_X], *old = &c->hash[row * MBS_X];
        const uint8_t *fb = f->fb + row * 16 * f->stride;
        jpegMcuHashes(fb, f->format, f->stride, WIDTH, 16, now); // the pixels are in the cache afterwards
        uint32_t before = bitCount(&s->w, s->start);
        for(uint32_t mx = 0; mx < MBS_X; mx++)
        {
            uint32_t mb = row * MBS_X + mx;
            if(s->w.end - s->w.p < 6 * 64 * 4 + 64) // the most a MB can take
            {
                s->ok = false;
                return;
            }
            if(now[mx] == old[mx] && !c->key)
            {
                put(&s->w, 1, 1);
                c->mv[mb] = (Mv){ 0, 0 };
                c->intra[mb] = 0;
                continue;
            }
            old[mx] = now[mx];
            c->convert(&cur, fb + mx * 16 * bpp, f->stride);
            coded++;
            encodeMb(c, s, mx, r, &cur, s->tiles + slot * MBS_X + mx, coef);
        }
        c->cost[row] = (uint16_t)(16 + coded * 64 + (bitCount(&s->w, s->start) - before) / 8);
        if(r >= REACH && r - REACH >= s->held)
            writeBack(c, s, r - REACH);
    }
    stuffing(&s->w);
}

// ---------------------------------------------------------------------------

static uint32_t jobsFor(uint32_t cores) { return cores < 1 ? 1 : (cores > MAX_JOBS ? MAX_JOBS : cores); }

#define ALIGN8(n) (((n) + 7) & ~(size_t)7)

static size_t workSize(uint32_t w, uint32_t h, uint32_t cores)
{
    if(w != WIDTH || h == 0 || h % 16 != 0 || h / 16 > MAX_ROWS)
        return 0;
    uint32_t rows = RING + (jobsFor(cores) - 1) * (REACH + RING);
    return ALIGN8(sizeof(Ctx)) + WIDTH * h * 3 / 2 + rows * MBS_X * sizeof(Tile);
}

static bool init(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    Ctx *c = work;
    if(workSize(w, h, env->cores) == 0 || size < workSize(w, h, env->cores))
        return false;
    memset(c, 0, sizeof(*c));
    c->env = *env;
    c->height = h;
    c->rows = h / 16;
    c->jobs = jobsFor(env->cores);
    c->y = (uint8_t *)work + ALIGN8(sizeof(Ctx));
    c->u = c->y + w * h;
    c->v = c->u + w * h / 4;
    c->tiles = (Tile *)(c->v + w * h / 4);
    c->fcode = 1;
    for(int k = 0; k < 64; k++)
        zigzagOfT[zigzagT[k]] = (uint8_t)k;
    return true;
}

static void setQuality(Ctx *c, int quality)
{
    static const uint8_t points[][2] = { { 1, 31 }, { 10, 31 }, { 30, 15 }, { 50, 9 }, { 70, 5 }, { 85, 3 }, { 95, 2 }, { 100, 1 } };
    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    c->quality = quality;
    uint32_t i = 1;
    while(points[i][0] < quality)
        i++;
    int d = points[i][0] - points[i - 1][0];
    int q = (points[i - 1][1] * (points[i][0] - quality) + points[i][1] * (quality - points[i - 1][0]) + d / 2) / d;
    if(q == c->q)
        return;
    c->q = q;
    c->dcScale[0] = q < 5 ? 8 : (q < 9 ? 2 * q : (q < 25 ? q + 8 : 2 * q - 16));
    c->dcScale[1] = q < 5 ? 8 : (q < 25 ? (q + 13) / 2 : q - 6);
    for(int t = 0; t < 64; t++)
    {
        float step = (float)(2 * q * 8 * aanScale[t >> 3] * aanScale[t & 7]);
        c->qmul[t] = (uint32_t)(65536.0f / step + 0.5f);
        uint32_t lane = t & 1 ? 16 : 0;
        for(int intra = 0; intra < 2; intra++)
        {
            uint32_t thr = (uint32_t)(step * (intra ? 1.0f : 1.25f) + 0.999f);
            if(!lane)
                c->thr[intra][t / 2] = c->thr2[intra][t / 2] = 0;
            c->thr[intra][t / 2] |= thr << lane;
            c->thr2[intra][t / 2] |= 2 * thr << lane;
        }
    }
}

// Video object layer: what the decoder needs to know before the first frame
static void putVol(Ctx *c, Bits *w)
{
    put(w, 0, 16); put(w, 0x0100, 16);          // video object start code
    put(w, 0, 16); put(w, 0x0120, 16);          // video object layer start code
    put(w, 0, 1);                               // random_accessible_vol
    put(w, 1, 8);                               // simple object type
    put(w, 0, 1);                               // no layer identifier
    put(w, 1, 4);                               // square pixels
    put(w, 1, 1); put(w, 1, 2); put(w, 1, 1); put(w, 0, 1); // control parameters: 4:2:0, low delay, no VBV
    put(w, 0, 2);                               // rectangular
    put(w, 1, 1); put(w, TIME_RES, 16); put(w, 1, 1);
    put(w, 0, 1);                               // no fixed rate
    put(w, 1, 1); put(w, WIDTH, 13); put(w, 1, 1); put(w, c->height, 13); put(w, 1, 1);
    put(w, 0, 1);                               // not interlaced
    put(w, 1, 1);                               // no overlapped motion compensation
    put(w, 0, 1);                               // no sprites
    put(w, 0, 1);                               // 8 bits
    put(w, 0, 1);                               // H.263 quantization
    put(w, 1, 1);                               // no complexity estimation
    put(w, c->jobs == 1, 1);                    // resync markers disabled?
    put(w, 0, 1);                               // no data partitioning
    put(w, 0, 1);                               // not scalable
    stuffing(w);
}

static size_t encode(void *work, const CodecFrame *f, int quality, bool key, uint8_t *out, size_t cap)
{
    static void (*const converters[5])(Tile *, const uint8_t *, uint32_t) =
        { convert8888, convert888, convert565, convert5551, convert4444 };
    Ctx *c = work;
    if(f->width != WIDTH || f->height != c->height || f->format > JPEG_FMT_RGBA4 || ((uintptr_t)f->fb & 3) ||
       (f->stride & 3) || ((uintptr_t)out & 3) || cap / c->jobs < 4096)
        return 0;
    if(quality != c->quality)
        setQuality(c, quality);
    c->key = key || !c->valid;
    c->valid = false;
    c->frame = f;
    c->convert = converters[f->format];
    c->round = c->key ? 0 : c->round ^ 1;

    // Divide the rows by the work they were in the last frame
    uint32_t total = 0, jobs = c->jobs, row = 0, sum = 0;
    for(uint32_t i = 0; i < c->rows; i++)
        total += c->key ? c->cost[i] = 1 : c->cost[i];
    size_t part = cap / jobs & ~(size_t)7;
    Tile *tiles = c->tiles;
    for(uint32_t j = 0; j < jobs; j++)
    {
        Slice *s = &c->slice[j];
        uint32_t first = row, left = jobs - 1 - j;
        do
            sum += c->cost[row++];
        while(row < c->rows - left && (j == jobs - 1 || (sum + c->cost[row] / 2) * jobs < total * (j + 1)));
        uint8_t *p = out + j * part;
        *s = (Slice){ .w = { .p = p, .end = p + part, .room = 32 }, .firstRow = first, .rows = row - first,
                      .held = j ? REACH : 0, .start = p, .tiles = tiles, .done = c->done[j * (REACH + RING)], .ok = true };
        tiles += (s->held + RING) * MBS_X;
    }

    for(uint32_t j = 0; j < jobs; j++)
    {
        Bits *w = &c->slice[j].w;
        int fbits = c->key ? 1 : c->fcode;
        if(j == 0)
        {
            if(c->key)
                putVol(c, w);
            put(w, 0, 16); put(w, 0x01B6, 16);  // VOP start code
            put(w, c->key ? 0 : 1, 2);
            if(c->time >= TIME_RES)             // a second has passed since the last VOP
            {
                c->time -= TIME_RES;
                put(w, 1, 1);
            }
            put(w, 0, 1);
            put(w, 1, 1); put(w, c->time++, 6); put(w, 1, 1);
            put(w, 1, 1);                       // coded
            if(!c->key)
                put(w, c->round, 1);
            put(w, 0, 3);                       // intra DCs always with their own codes
            put(w, (uint32_t)c->q, 5);
            if(!c->key)
                put(w, (uint32_t)c->fcode, 3);
        }
        else
        {
            put(w, 1, 16 + fbits);              // resync marker
            uint32_t n = MBS_X * c->rows - 1;
            put(w, c->slice[j].firstRow * MBS_X, 32 - __builtin_clz(n));
            put(w, (uint32_t)c->q, 5);
            put(w, 0, 1);                       // no header extension
        }
    }

    if(jobs == 1)
        encodeSlice(c, 0);
    else
        c->env.run(c->env.user, encodeSlice, c, jobs);

    size_t size = 0;
    int maxMv = 0;
    for(uint32_t j = 0; j < jobs; j++)
    {
        Slice *s = &c->slice[j];
        if(!s->ok)
            return 0;
        for(uint32_t r = 0; r < s->rows; r++) // the rows that could not be written back yet
            if(r < s->held || r + REACH >= s->rows)
                writeBack(c, s, r);
        size_t len = (size_t)(s->w.p - s->start);
        if(out + size != s->start)
            memmove(out + size, s->start, len);
        size += len;
        maxMv = s->maxMv > maxMv ? s->maxMv : maxMv;
    }
    c->fcode = maxMv >= 28 ? 2 : 1; // room for longer vectors once they get near 16 pixels
    c->valid = true;
    return size;
}

const Codec codecMpeg4 = { "mpeg4", workSize, init, encode };
