/*
*   This file is part of Luma3DS.
*   Copyright (C) 2016-2026 Aurora Wright, TuxSH
*   Copyright (c) 2026 arryndoestech
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

// Baseline JPEG encoder, see jpeg.h. Integer AAN forward DCT, the
// standard (ITU T.81 Annex K) Huffman and quantization tables, 4:2:0.
//
// Two pipelines produce (nearly) the same output:
//  - fast (default): ARMv6 SIMD color conversion (two 16-bit lanes per
//    register, multiply-accumulate pairs), packed 16-bit DCT that does two
//    columns per instruction, branch-free unrolled quantization, and the
//    framebuffer hash computed on the fly. On other CPUs (host tests) the
//    SIMD instructions are emulated in C.
//  - reference (enc->reference): plain 32-bit C, kept for comparison.

#include <string.h>
#include "jpeg.h"

typedef uint32_t __attribute__((may_alias)) u32a; // 2 x int16 lanes, aliasing int16 arrays

// ---------------------------------------------------------------------------
// ARMv6 SIMD/DSP helpers (C emulation elsewhere)

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>

static inline uint32_t sadd16(uint32_t a, uint32_t b) { return (uint32_t)__sadd16((int16x2_t)a, (int16x2_t)b); }
static inline uint32_t ssub16(uint32_t a, uint32_t b) { return (uint32_t)__ssub16((int16x2_t)a, (int16x2_t)b); }
static inline uint32_t uhadd8(uint32_t a, uint32_t b) { return __uhadd8(a, b); }
static inline uint32_t uxtb16(uint32_t a) { return __uxtb16(a); }
static inline uint32_t uxtb16r8(uint32_t a) // the compiler makes two instructions of __uxtb16(__ror(a, 8))
{
    uint32_t r;
    __asm__("uxtb16 %0, %1, ror #8" : "=r"(r) : "r"(a));
    return r;
}
static inline uint32_t rotr(uint32_t a, uint32_t n) { return __ror(a, n); }
static inline int32_t smlad(uint32_t a, uint32_t b, int32_t c) { return __smlad((int16x2_t)a, (int16x2_t)b, c); }
static inline int32_t smlabb(uint32_t a, uint32_t b, int32_t c) { return __smlabb((int32_t)a, (int32_t)b, c); }
static inline int32_t smlatb(uint32_t a, uint32_t b, int32_t c) { return __smlatb((int32_t)a, (int32_t)b, c); }
static inline int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return __smlabt((int32_t)a, (int32_t)b, c); }
static inline int32_t smlatt(uint32_t a, uint32_t b, int32_t c) { return __smlatt((int32_t)a, (int32_t)b, c); }
static inline uint32_t pkhtbAsr11(uint32_t hi, int32_t lo)
{
    uint32_t r;
    __asm__("pkhtb %0, %1, %2, asr #11" : "=r"(r) : "r"(hi), "r"(lo));
    return r;
}

static inline int32_t smulwb(int32_t a, uint32_t b)
{
    int32_t r;
    __asm__("smulwb %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}

static inline int32_t smulwt(int32_t a, uint32_t b)
{
    int32_t r;
    __asm__("smulwt %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}

// lo[15:0] | hi[15:0] << 16
static inline uint32_t pkhbt(uint32_t lo, uint32_t hi)
{
    uint32_t r;
    __asm__("pkhbt %0, %1, %2, lsl #16" : "=r"(r) : "r"(lo), "r"(hi));
    return r;
}

// hi[31:16] << 16 | lo[31:16]
static inline uint32_t pkhtb(uint32_t hi, uint32_t lo)
{
    uint32_t r;
    __asm__("pkhtb %0, %1, %2, asr #16" : "=r"(r) : "r"(hi), "r"(lo));
    return r;
}

#else

static inline int32_t lo16(uint32_t a) { return (int16_t)(a & 0xFFFF); }
static inline int32_t hi16(uint32_t a) { return (int16_t)(a >> 16); }
static inline uint32_t pack16(int32_t lo, int32_t hi) { return ((uint32_t)lo & 0xFFFF) | ((uint32_t)hi << 16); }
static inline uint32_t sadd16(uint32_t a, uint32_t b) { return pack16(lo16(a) + lo16(b), hi16(a) + hi16(b)); }
static inline uint32_t ssub16(uint32_t a, uint32_t b) { return pack16(lo16(a) - lo16(b), hi16(a) - hi16(b)); }
static inline uint32_t uhadd8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
        r |= ((((a >> i) & 0xFF) + ((b >> i) & 0xFF)) >> 1) << i;
    return r;
}
static inline uint32_t uxtb16(uint32_t a) { return a & 0x00FF00FF; }
static inline uint32_t rotr(uint32_t a, uint32_t n) { return n ? (a >> n) | (a << (32 - n)) : a; }
static inline uint32_t uxtb16r8(uint32_t a) { return rotr(a, 8) & 0x00FF00FF; }
static inline int32_t smlad(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * lo16(b) + hi16(a) * hi16(b) + c; }
static inline int32_t smlabb(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * lo16(b) + c; }
static inline int32_t smlatb(uint32_t a, uint32_t b, int32_t c) { return hi16(a) * lo16(b) + c; }
static inline int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * hi16(b) + c; }
static inline int32_t smlatt(uint32_t a, uint32_t b, int32_t c) { return hi16(a) * hi16(b) + c; }
static inline uint32_t pkhtbAsr11(uint32_t hi, int32_t lo) { return (hi & 0xFFFF0000) | ((uint32_t)(lo >> 11) & 0xFFFF); }
static inline int32_t smulwb(int32_t a, uint32_t b) { return (int32_t)(((int64_t)a * lo16(b)) >> 16); }
static inline int32_t smulwt(int32_t a, uint32_t b) { return (int32_t)(((int64_t)a * hi16(b)) >> 16); }
static inline uint32_t pkhbt(uint32_t lo, uint32_t hi) { return (lo & 0xFFFF) | (hi << 16); }
static inline uint32_t pkhtb(uint32_t hi, uint32_t lo) { return (hi & 0xFFFF0000) | (lo >> 16); }

#endif

// Two 16-bit lanes times the same Q16 constant
static inline uint32_t pmul(int32_t c, uint32_t x) { return pkhbt((uint32_t)smulwb(c, x), (uint32_t)smulwt(c, x)); }

#define PACK16(lo, hi) (((uint32_t)(uint16_t)(int16_t)(lo)) | ((uint32_t)(uint16_t)(int16_t)(hi) << 16))

static const uint8_t zigzag[64] = { // zigzag position -> natural index
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

// zigzag position -> index in the transposed coefficient block (fast DCT output)
static const uint8_t zigzagT[64] = {
     0,  8,  1,  2,  9, 16, 24, 17, 10,  3,  4, 11, 18, 25, 32, 40,
    33, 26, 19, 12,  5,  6, 13, 20, 27, 34, 41, 48, 56, 49, 42, 35,
    28, 21, 14,  7, 15, 22, 29, 36, 43, 50, 57, 58, 51, 44, 37, 30,
    23, 31, 38, 45, 52, 59, 60, 53, 46, 39, 47, 54, 61, 62, 55, 63,
};

static const uint8_t stdQuantY[64] = {
    16, 11, 10, 16,  24,  40,  51,  61,
    12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56,
    14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77,
    24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99,
};

static const uint8_t stdQuantC[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
};

static const uint8_t dcYBits[16] = { 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t dcCBits[16] = { 0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0 };
static const uint8_t dcVals[12]  = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };

static const uint8_t acYBits[16] = { 0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d };
static const uint8_t acYVals[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
};

static const uint8_t acCBits[16] = { 0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77 };
static const uint8_t acCVals[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
};

typedef struct HuffTable {
    uint16_t code[256];
    uint8_t size[256];
} HuffTable;

static HuffTable huffDcY, huffDcC, huffAcY, huffAcC;
static bool huffReady;

static void buildHuff(HuffTable *t, const uint8_t *bits, const uint8_t *vals)
{
    uint32_t code = 0, k = 0;
    memset(t, 0, sizeof(*t));
    for(uint32_t len = 1; len <= 16; len++)
    {
        for(uint32_t i = 0; i < bits[len - 1]; i++, k++)
        {
            t->code[vals[k]] = (uint16_t)code++;
            t->size[vals[k]] = (uint8_t)len;
        }
        code <<= 1;
    }
}

// AAN DCT output scaling: coefficient (u,v) comes out multiplied by
// 8 * aanScale[u] * aanScale[v]; it is folded into the quantizer reciprocals.
static const double aanScale[8] = {
    1.0, 1.387039845, 1.306562965, 1.175875602,
    1.0, 0.785694958, 0.541196100, 0.275899379,
};

// 16 bits: |coefficient| < 2^14 and qmul <= 2^16 / (8 * 0.2759^2) < 2^17, so the
// product fits in 32 bits (a single MUL on the ARM11)
#define QMUL_BITS 16

// Quantization tables: the standard ones are made for photos seen from a
// distance; these screens are few, large pixels with text. From quality 20 to
// 70, blend into flatter tables (steps growing linearly with the frequency
// u + v, from `lo` to `hi`). Same size with less noise: 6-8% fewer bytes at
// the same PSNR at quality 32-48, 16-18% at 64-80, also better by SSIM (0-7%)
// and for the color channels. At low quality they lose faint detail and
// color, hence the blend.
static void buildQuant(uint32_t *qmul, uint8_t *dqt, const uint8_t *base, int lo, int hi, int quality)
{
    int w = quality <= 20 ? 0 : (quality >= 70 ? 50 : quality - 20); // of 50
    int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;
    for(int k = 0; k < 64; k++)
    {
        int i = zigzag[k];
        int flat = lo * 14 + (hi - lo) * ((i >> 3) + (i & 7)); // x 14
        flat = flat > 99 * 14 ? 99 * 14 : flat;
        int step = base[i] * 14 * (50 - w) + flat * w; // x 700
        int q = (step * scale + 35000) / 70000;
        q = q < 1 ? 1 : (q > 255 ? 255 : q);
        dqt[k] = (uint8_t)q;
        double div = q * aanScale[i >> 3] * aanScale[i & 7] * 8.0;
        qmul[k] = (uint32_t)((double)(1u << QMUL_BITS) / div + 0.5);
    }
}

void jpegInit(JpegEncoder *enc, int quality)
{
    jpegInitChroma(enc, quality, quality);
}

void jpegInitChroma(JpegEncoder *enc, int quality, int chromaQuality)
{
    if(!huffReady)
    {
        buildHuff(&huffDcY, dcYBits, dcVals);
        buildHuff(&huffDcC, dcCBits, dcVals);
        buildHuff(&huffAcY, acYBits, acYVals);
        buildHuff(&huffAcC, acCBits, acCVals);
        huffReady = true;
    }

    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    chromaQuality = chromaQuality < 1 ? 1 : (chromaQuality > 100 ? 100 : chromaQuality);
    enc->quality = quality;
    buildQuant(enc->qmulY, enc->dqtY, stdQuantY, 16, 55, quality);
    buildQuant(enc->qmulC, enc->dqtC, stdQuantC, 19, 79, chromaQuality);
}

uint32_t jpegBytesPerPixel(uint32_t format)
{
    switch(format)
    {
        case JPEG_FMT_RGBA8: return 4;
        case JPEG_FMT_BGR8:  return 3;
        default:             return 2;
    }
}

// ---------------------------------------------------------------------------
// Bit writer. Invariant: cnt < 8 between calls; at most 24 bits per call.

typedef struct BitWriter {
    uint8_t *p, *end;
    uint32_t buf;
    int cnt;
} BitWriter;

static inline void putBits(BitWriter *w, uint32_t bits, int size)
{
    uint32_t buf = (w->buf << size) | bits;
    int cnt = w->cnt + size;
    uint8_t *p = w->p;
    while(cnt >= 8)
    {
        cnt -= 8;
        uint8_t b = (uint8_t)(buf >> cnt);
        *p++ = b;
        if(b == 0xFF)
            *p++ = 0; // byte stuffing
    }
    w->buf = buf;
    w->cnt = cnt;
    w->p = p;
}

static void flushBits(BitWriter *w)
{
    if(w->cnt > 0)
        putBits(w, (1u << (8 - w->cnt)) - 1, 8 - w->cnt); // pad with 1s
}

// Huffman symbol (symHigh | size category) followed by the value bits; v != 0
static inline void putSymbolValue(BitWriter *w, const HuffTable *t, uint32_t symHigh, int32_t v)
{
    int32_t s = v >> 31;
    uint32_t a = (uint32_t)((v ^ s) - s);
    int nbits = 32 - __builtin_clz(a);
    uint32_t sym = symHigh | (uint32_t)nbits;
    uint32_t vbits = (uint32_t)(v + s) & ((1u << nbits) - 1); // negative: v - 1
    int csize = t->size[sym];
    if(csize + nbits <= 24)
        putBits(w, ((uint32_t)t->code[sym] << nbits) | vbits, csize + nbits);
    else
    {
        putBits(w, t->code[sym], csize);
        putBits(w, vbits, nbits);
    }
}

// q: quantized coefficients in zigzag order; maskHi bit (31 - k) set for
// nonzero q[k], k < 32; maskLo the same for k - 32.
static __attribute__((noinline)) void entropyBlock(BitWriter *w, const int16_t *q, uint32_t maskHi, uint32_t maskLo,
                                                   int *prevDc, const HuffTable *dc, const HuffTable *ac)
{
    int diff = q[0] - *prevDc;
    *prevDc = q[0];
    if(diff == 0)
        putBits(w, dc->code[0], dc->size[0]);
    else
        putSymbolValue(w, dc, 0, diff);

    maskHi &= 0x7FFFFFFFu; // AC only
    int last = 0;
    for(int half = 0; half < 2; half++)
    {
        uint32_t m = half ? maskLo : maskHi;
        int base = half ? 32 : 0;
        while(m != 0)
        {
            int z = __builtin_clz(m);
            m &= ~(0x80000000u >> z);
            int k = base + z;
            int run = k - last - 1;
            while(run > 15)
            {
                putBits(w, ac->code[0xF0], ac->size[0xF0]); // ZRL
                run -= 16;
            }
            putSymbolValue(w, ac, (uint32_t)run << 4, q[k]);
            last = k;
        }
    }
    if(last != 63)
        putBits(w, ac->code[0x00], ac->size[0x00]); // EOB
}

// ---------------------------------------------------------------------------
// Reference pipeline: 32-bit integer AAN DCT (IJG jfdctfst with 13-bit
// constants), quantization with data-dependent branches

#define FIX_0_382683433  3135
#define FIX_0_541196100  4433
#define FIX_0_707106781  5793
#define FIX_1_306562965 10703
#define DCTMUL(x, c)    (((x) * (c) + 4096) >> 13)

static inline __attribute__((always_inline)) void fdct1D(int32_t *p, int step)
{
    int32_t t0 = p[0*step] + p[7*step], t7 = p[0*step] - p[7*step];
    int32_t t1 = p[1*step] + p[6*step], t6 = p[1*step] - p[6*step];
    int32_t t2 = p[2*step] + p[5*step], t5 = p[2*step] - p[5*step];
    int32_t t3 = p[3*step] + p[4*step], t4 = p[3*step] - p[4*step];

    int32_t t10 = t0 + t3, t13 = t0 - t3, t11 = t1 + t2, t12 = t1 - t2;
    p[0*step] = t10 + t11;
    p[4*step] = t10 - t11;
    int32_t z1 = DCTMUL(t12 + t13, FIX_0_707106781);
    p[2*step] = t13 + z1;
    p[6*step] = t13 - z1;

    t10 = t4 + t5; t11 = t5 + t6; t12 = t6 + t7;
    int32_t z5 = DCTMUL(t10 - t12, FIX_0_382683433);
    int32_t z2 = DCTMUL(t10, FIX_0_541196100) + z5;
    int32_t z4 = DCTMUL(t12, FIX_1_306562965) + z5;
    int32_t z3 = DCTMUL(t11, FIX_0_707106781);
    int32_t z11 = t7 + z3, z13 = t7 - z3;
    p[5*step] = z13 + z2;
    p[3*step] = z13 - z2;
    p[1*step] = z11 + z4;
    p[7*step] = z11 - z4;
}

static __attribute__((noinline)) void fdctRef(int32_t *d)
{
    for(int i = 0; i < 8; i++)
        fdct1D(d + i * 8, 1); // rows
    for(int i = 0; i < 8; i++)
        fdct1D(d + i, 8);     // columns
}

static __attribute__((noinline)) void quantRef(const int32_t *blk, const uint32_t *qmul, int16_t *q,
                                               uint32_t *maskHiOut, uint32_t *maskLoOut)
{
    uint32_t maskHi = 0, maskLo = 0;
    for(int k = 0; k < 64; k++)
    {
        int32_t v = blk[zigzag[k]];
        uint32_t a = (uint32_t)(v < 0 ? -v : v);
        int32_t m = (int32_t)((a * qmul[k] + (1u << (QMUL_BITS - 1))) >> QMUL_BITS);
        if(m != 0)
        {
            q[k] = (int16_t)(v < 0 ? -m : m);
            if(k < 32)
                maskHi |= 0x80000000u >> k;
            else
                maskLo |= 0x80000000u >> (k - 32);
        }
        else
            q[k] = 0;
    }
    *maskHiOut = maskHi;
    *maskLoOut = maskLo;
}

// ---------------------------------------------------------------------------
// Fast pipeline: packed 16-bit AAN DCT, two columns per instruction.
// Ranges: inputs are -128..127, every intermediate stays below 2^14.

#define Q16_0_382683433  25080
#define Q16_0_541196100  35468
#define Q16_0_707106781  46341
#define Q16_1_306562965  85627

// One pass over 8 rows of 4 column pairs; transposeOut stores row r of
// column c at out[c * 8 + r].
static inline __attribute__((always_inline)) void dctPass(const int16_t *in, int16_t *out, int transposeOut)
{
    for(int c = 0; c < 8; c += 2)
    {
        const u32a *src = (const u32a *)(in + c);
        uint32_t v0 = src[0], v1 = src[4], v2 = src[8], v3 = src[12];
        uint32_t v4 = src[16], v5 = src[20], v6 = src[24], v7 = src[28];

        uint32_t t0 = sadd16(v0, v7), t7 = ssub16(v0, v7);
        uint32_t t1 = sadd16(v1, v6), t6 = ssub16(v1, v6);
        uint32_t t2 = sadd16(v2, v5), t5 = ssub16(v2, v5);
        uint32_t t3 = sadd16(v3, v4), t4 = ssub16(v3, v4);

        uint32_t t10 = sadd16(t0, t3), t13 = ssub16(t0, t3);
        uint32_t t11 = sadd16(t1, t2), t12 = ssub16(t1, t2);
        uint32_t o0 = sadd16(t10, t11), o4 = ssub16(t10, t11);
        uint32_t z1 = pmul(Q16_0_707106781, sadd16(t12, t13));
        uint32_t o2 = sadd16(t13, z1), o6 = ssub16(t13, z1);

        t10 = sadd16(t4, t5);
        t11 = sadd16(t5, t6);
        t12 = sadd16(t6, t7);
        uint32_t z5 = pmul(Q16_0_382683433, ssub16(t10, t12));
        uint32_t z2 = sadd16(pmul(Q16_0_541196100, t10), z5);
        uint32_t z4 = sadd16(pmul(Q16_1_306562965, t12), z5);
        uint32_t z3 = pmul(Q16_0_707106781, t11);
        uint32_t z11 = sadd16(t7, z3), z13 = ssub16(t7, z3);
        uint32_t o5 = sadd16(z13, z2), o3 = ssub16(z13, z2);
        uint32_t o1 = sadd16(z11, z4), o7 = ssub16(z11, z4);

        if(transposeOut)
        {
            u32a *d0 = (u32a *)(out + c * 8), *d1 = (u32a *)(out + (c + 1) * 8);
            d0[0] = pkhbt(o0, o1); d1[0] = pkhtb(o1, o0);
            d0[1] = pkhbt(o2, o3); d1[1] = pkhtb(o3, o2);
            d0[2] = pkhbt(o4, o5); d1[2] = pkhtb(o5, o4);
            d0[3] = pkhbt(o6, o7); d1[3] = pkhtb(o7, o6);
        }
        else
        {
            u32a *d = (u32a *)(out + c);
            d[0] = o0; d[4] = o1; d[8] = o2; d[12] = o3;
            d[16] = o4; d[20] = o5; d[24] = o6; d[28] = o7;
        }
    }
}

// In place; the result is transposed (see zigzagT)
static __attribute__((noinline)) void fdctFast(int16_t *blk)
{
    int16_t tmp[64] __attribute__((aligned(4)));
    dctPass(blk, tmp, 1); // vertical, transposed
    dctPass(tmp, blk, 0); // horizontal (vertical over the transposed block)
}

// Signed multiply-accumulate + shift: rounds ties up instead of away from
// zero (no visible difference). |v| < 2^14 and qmul < 2^17: fits in 32 bits.
// Groups of 4 independent coefficients, so the in-order ARM11 can overlap
// load and multiply latencies; restrict lets the compiler reorder freely.
static __attribute__((noinline)) void quantFast(const int16_t *__restrict blk, const uint32_t *__restrict qmul,
                                                int16_t *__restrict q, uint32_t *maskHiOut, uint32_t *maskLoOut)
{
    uint32_t maskHi = 0, maskLo = 0;
#pragma GCC unroll 16
    for(int k = 0; k < 64; k += 4)
    {
        int32_t v0 = blk[zigzagT[k]], v1 = blk[zigzagT[k + 1]];
        int32_t v2 = blk[zigzagT[k + 2]], v3 = blk[zigzagT[k + 3]];
        int32_t m0 = (v0 * (int32_t)qmul[k] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
        int32_t m1 = (v1 * (int32_t)qmul[k + 1] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
        int32_t m2 = (v2 * (int32_t)qmul[k + 2] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
        int32_t m3 = (v3 * (int32_t)qmul[k + 3] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
        q[k] = (int16_t)m0;
        q[k + 1] = (int16_t)m1;
        q[k + 2] = (int16_t)m2;
        q[k + 3] = (int16_t)m3;
        uint32_t bits = (m0 != 0 ? 8u : 0u) | (m1 != 0 ? 4u : 0u) | (m2 != 0 ? 2u : 0u) | (m3 != 0 ? 1u : 0u);
        if(k < 32)
            maskHi |= bits << (28 - k);
        else
            maskLo |= bits << (60 - k);
    }
    *maskHiOut = maskHi;
    *maskLoOut = maskLo;
}

// ---------------------------------------------------------------------------
// Color conversion: one 16x16 MCU into 4 level-shifted Y blocks + Cb + Cr.
// Instantiated per framebuffer format (constant `format`).

static inline __attribute__((always_inline)) void loadPixel(const uint8_t *p, uint32_t format,
                                                            int *r, int *g, int *b)
{
    switch(format)
    {
        case JPEG_FMT_RGBA8: // bytes A, B, G, R
            *r = p[3]; *g = p[2]; *b = p[1];
            break;
        case JPEG_FMT_BGR8: // bytes B, G, R
            *r = p[2]; *g = p[1]; *b = p[0];
            break;
        case JPEG_FMT_RGB565:
        {
            uint32_t v = p[0] | (p[1] << 8);
            uint32_t R = v >> 11, G = (v >> 5) & 0x3F, B = v & 0x1F;
            *r = (int)((R << 3) | (R >> 2));
            *g = (int)((G << 2) | (G >> 4));
            *b = (int)((B << 3) | (B >> 2));
            break;
        }
        case JPEG_FMT_RGB5A1:
        {
            uint32_t v = p[0] | (p[1] << 8);
            uint32_t R = v >> 11, G = (v >> 6) & 0x1F, B = (v >> 1) & 0x1F;
            *r = (int)((R << 3) | (R >> 2));
            *g = (int)((G << 3) | (G >> 2));
            *b = (int)((B << 3) | (B >> 2));
            break;
        }
        default: // RGBA4
        {
            uint32_t v = p[0] | (p[1] << 8);
            *r = (int)((v >> 12) * 17);
            *g = (int)(((v >> 8) & 0xF) * 17);
            *b = (int)(((v >> 4) & 0xF) * 17);
            break;
        }
    }
}

static inline uint32_t bytesPerPixel(uint32_t format)
{
    return format == JPEG_FMT_RGBA8 ? 4 : (format == JPEG_FMT_BGR8 ? 3 : 2);
}

// Y - 128 = 0.299 R + 0.587 G + 0.114 B - 128, 16-bit fixed point
#define LUMA(r, g, b) ((19595 * (r) + 38470 * (g) + 7471 * (b) + 32768 - (128 << 16)) >> 16)
#define CB4(R, G, B)  ((-11059 * (R) - 21709 * (G) + 32768 * (B) + (1 << 17)) >> 18) // from 2x2 sums
#define CR4(R, G, B)  (( 32768 * (R) - 27439 * (G) -  5329 * (B) + (1 << 17)) >> 18)

// One step of the pixel hash, over a word of an image row (a) and the word
// below it (b). The multiplications (odd constants: still bijections) keep
// it from being linear: with xor/rotate only, equal changes 32 steps apart
// cancel out, e.g. when a block is filled with a flat color. a and b are
// mixed in one after the other: xored into the same step, a change of
// a by d and of b by rotl(d, 13) cancelled out, e.g. black <-> white in the
// same pixels of two neighboring screen columns (all-ones words, rotation
// invariant): 6% of such changes were missed, lines stayed on the client's
// image of a black and white game.
static inline uint32_t hashStep(uint32_t h, uint32_t a, uint32_t b)
{
    h = (rotr(h, 5) ^ a) * 0x9E3779B1u;
    return (rotr(h, 5) ^ b) * 0x85EBCA77u;
}

// Generic scalar conversion; T is int32_t (reference) or int16_t (fast)
#define DEFINE_CONVERT_SCALAR(name, T)                                                                  \
static inline __attribute__((always_inline)) void name(T yBlk[4][64], T *cb, T *cr, const uint8_t *fb,  \
                                                       uint32_t format, uint32_t stride,               \
                                                       uint32_t x0, uint32_t y0, uint32_t *hash)       \
{                                                                                                       \
    const uint32_t bpp = bytesPerPixel(format);                                                         \
    uint32_t h = hash ? *hash : 0;                                                                      \
    for(int y = 0; y < 8; y++)                                                                          \
    {                                                                                                   \
        const uint8_t *row0 = fb + (y0 + 2 * y) * stride + x0 * bpp;                                    \
        const uint8_t *row1 = row0 + stride;                                                            \
        T *dst = yBlk[(y >> 2) * 2] + ((2 * y) & 7) * 8;                                                \
        for(int x = 0; x < 8; x++)                                                                      \
        {                                                                                               \
            int r0, g0, b0, r1, g1, b1, r2, g2, b2, r3, g3, b3;                                         \
            loadPixel(row0 + (2 * x) * bpp, format, &r0, &g0, &b0);                                     \
            loadPixel(row0 + (2 * x + 1) * bpp, format, &r1, &g1, &b1);                                 \
            loadPixel(row1 + (2 * x) * bpp, format, &r2, &g2, &b2);                                     \
            loadPixel(row1 + (2 * x + 1) * bpp, format, &r3, &g3, &b3);                                 \
            if(hash) /* fast path only: 16-bit formats, word aligned (see blockHash) */                \
                h = hashStep(h, ((const u32a *)row0)[x], ((const u32a *)row1)[x]);           \
                                                                                                        \
            T *d = dst + (x >> 2) * 64 + ((2 * x) & 7);                                                 \
            d[0] = (T)LUMA(r0, g0, b0);                                                                 \
            d[1] = (T)LUMA(r1, g1, b1);                                                                 \
            d[8] = (T)LUMA(r2, g2, b2);                                                                 \
            d[9] = (T)LUMA(r3, g3, b3);                                                                 \
                                                                                                        \
            int R = r0 + r1 + r2 + r3, G = g0 + g1 + g2 + g3, B = b0 + b1 + b2 + b3;                    \
            cb[y * 8 + x] = (T)CB4(R, G, B);                                                            \
            cr[y * 8 + x] = (T)CR4(R, G, B);                                                            \
        }                                                                                               \
    }                                                                                                   \
    if(hash)                                                                                            \
        *hash = h;                                                                                      \
}

DEFINE_CONVERT_SCALAR(convertMcuRef, int32_t)
DEFINE_CONVERT_SCALAR(convertMcuScalar16, int16_t)

// Full-resolution chroma (4:4:4) for packed images of changed MCUs: with
// 4:2:0, decoders interpolate chroma across MCU edges, so every MCU would
// pick up color from its (unrelated) neighbor in the packed image.
// Converts 8 rows x 16 columns: block b (0 left, 1 right) of each component.
static inline __attribute__((always_inline)) void convertHalf444(int16_t yBlk[2][64], int16_t cb[2][64],
                                                                 int16_t cr[2][64], const uint8_t *fb,
                                                                 uint32_t format, uint32_t stride,
                                                                 uint32_t x0, uint32_t y0)
{
    const uint32_t bpp = bytesPerPixel(format);
    for(int y = 0; y < 8; y++)
    {
        const uint8_t *row = fb + (y0 + y) * stride + x0 * bpp;
        for(int x = 0; x < 16; x++)
        {
            int r, g, b;
            loadPixel(row + x * bpp, format, &r, &g, &b);
            int blk = x >> 3, i = y * 8 + (x & 7);
            yBlk[blk][i] = (int16_t)LUMA(r, g, b);
            cb[blk][i] = (int16_t)CB4(4 * r, 4 * g, 4 * b);
            cr[blk][i] = (int16_t)CR4(4 * r, 4 * g, 4 * b);
        }
    }
}

// SIMD conversion constants: Q15 luma, Q15 chroma
#define YC_R    9798
#define YC_G    19235
#define YC_B    3736
#define Y_BIAS  (16384 - (128 << 15))
#define CB_R    (-5529)
#define CB_G    (-10855)
#define CB_B    16384
#define CR_R    16384
#define CR_G    (-13720)
#define CR_B    (-2664)

// BGR8: 4 pixels = 3 words: (B0 G0 R0 B1) (G1 R1 B2 G2) (R2 B3 G3 R3), byte 0 lowest
static inline __attribute__((always_inline)) void lumaBgr4(uint32_t w0, uint32_t w1, uint32_t w2, u32a *dst)
{
    uint32_t e0 = uxtb16(w0), o0 = uxtb16r8(w0); // (B0, R0) (G0, B1)
    uint32_t e1 = uxtb16(w1), o1 = uxtb16r8(w1); // (G1, B2) (R1, G2)
    uint32_t e2 = uxtb16(w2), o2 = uxtb16r8(w2); // (R2, G3) (B3, R3)
    const uint32_t kBR = PACK16(YC_B, YC_R);

    int32_t y0 = smlabb(o0, YC_G, smlad(e0, kBR, Y_BIAS)) >> 15;
    int32_t y1 = smlatb(o0, YC_B, smlabb(e1, YC_G, smlabb(o1, YC_R, Y_BIAS))) >> 15;
    int32_t y2 = smlatb(e1, YC_B, smlatb(o1, YC_G, smlabb(e2, YC_R, Y_BIAS))) >> 15;
    int32_t y3 = smlatb(e2, YC_G, smlad(o2, kBR, Y_BIAS)) >> 15;
    dst[0] = pkhbt((uint32_t)y0, (uint32_t)y1);
    dst[1] = pkhbt((uint32_t)y2, (uint32_t)y3);
}

// m*: vertical averages of two BGR8 rows; writes 2 Cb and 2 Cr (2x2 groups)
static inline __attribute__((always_inline)) void chromaBgr4(uint32_t m0, uint32_t m1, uint32_t m2, u32a *cb, u32a *cr)
{
    uint32_t e0 = uxtb16(m0), o0 = uxtb16r8(m0); // (B0, R0) (G0, B1)
    uint32_t e1 = uxtb16(m1), o1 = uxtb16r8(m1); // (G1, B2) (R1, G2)
    uint32_t e2 = uxtb16(m2), o2 = uxtb16r8(m2); // (R2, G3) (B3, R3)

    // Group A: pixels 0, 1; group B: pixels 2, 3. Sums of 2 averages = 2x, hence >> 16.
    int32_t cbA = smlabb(o1, (uint32_t)CB_R, smlabb(e1, (uint32_t)CB_G,
                  smlad(o0, PACK16(CB_G, CB_B), smlad(e0, PACK16(CB_B, CB_R), 1 << 15)))) >> 16;
    int32_t cbB = smlatb(o1, (uint32_t)CB_G, smlatb(e1, (uint32_t)CB_B,
                  smlad(e2, PACK16(CB_R, CB_G), smlad(o2, PACK16(CB_B, CB_R), 1 << 15)))) >> 16;
    int32_t crA = smlabb(o1, (uint32_t)CR_R, smlabb(e1, (uint32_t)CR_G,
                  smlad(o0, PACK16(CR_G, CR_B), smlad(e0, PACK16(CR_B, CR_R), 1 << 15)))) >> 16;
    int32_t crB = smlatb(o1, (uint32_t)CR_G, smlatb(e1, (uint32_t)CR_B,
                  smlad(e2, PACK16(CR_R, CR_G), smlad(o2, PACK16(CR_B, CR_R), 1 << 15)))) >> 16;
    *cb = pkhbt((uint32_t)cbA, (uint32_t)cbB);
    *cr = pkhbt((uint32_t)crA, (uint32_t)crB);
}

static inline __attribute__((always_inline)) void convertMcuBgr8(int16_t yBlk[4][64], int16_t *cb, int16_t *cr,
                                                                 const uint8_t *fb, uint32_t stride,
                                                                 uint32_t x0, uint32_t y0, uint32_t *hash)
{
    uint32_t h = *hash;
    // Prefetch the next MCU's rows (16 x 48 bytes) while this one is converted
    const uint8_t *next = fb + y0 * stride + (x0 + 16) * 3;
    for(int y = 0; y < 16; y++)
    {
        __builtin_prefetch(next + y * stride);
        __builtin_prefetch(next + y * stride + 32);
    }
    for(int y = 0; y < 8; y++)
    {
        const u32a *r0 = (const u32a *)(fb + (y0 + 2 * y) * stride + x0 * 3);
        const u32a *r1 = (const u32a *)((const uint8_t *)r0 + stride);
        int16_t *dst = yBlk[(y >> 2) * 2] + ((2 * y) & 7) * 8;
        for(int j = 0; j < 4; j++) // 4 pixels per step
        {
            uint32_t a0 = r0[3 * j], a1 = r0[3 * j + 1], a2 = r0[3 * j + 2];
            uint32_t b0 = r1[3 * j], b1 = r1[3 * j + 1], b2 = r1[3 * j + 2];
            h = hashStep(h, a0, b0);
            h = hashStep(h, a1, b1);
            h = hashStep(h, a2, b2);

            int16_t *d = dst + (j >> 1) * 64 + (j & 1) * 4;
            lumaBgr4(a0, a1, a2, (u32a *)d);
            lumaBgr4(b0, b1, b2, (u32a *)(d + 8));
            chromaBgr4(uhadd8(a0, b0), uhadd8(a1, b1), uhadd8(a2, b2),
                       (u32a *)(cb + y * 8 + 2 * j), (u32a *)(cr + y * 8 + 2 * j));
        }
    }
    *hash = h;
}

// RGBA8: one word per pixel, (A B G R), byte 0 lowest
static inline int32_t lumaRgba(uint32_t w)
{
    return smlatb(uxtb16(w), YC_G, smlad(uxtb16r8(w), PACK16(YC_B, YC_R), Y_BIAS)) >> 15;
}

static inline __attribute__((always_inline)) void convertMcuRgba8(int16_t yBlk[4][64], int16_t *cb, int16_t *cr,
                                                                  const uint8_t *fb, uint32_t stride,
                                                                  uint32_t x0, uint32_t y0, uint32_t *hash)
{
    uint32_t h = *hash;
    // Prefetch the next MCU's rows (16 x 64 bytes) while this one is converted
    const uint8_t *next = fb + y0 * stride + (x0 + 16) * 4;
    for(int y = 0; y < 16; y++)
    {
        __builtin_prefetch(next + y * stride);
        __builtin_prefetch(next + y * stride + 32);
    }
    for(int y = 0; y < 8; y++)
    {
        const u32a *r0 = (const u32a *)(fb + (y0 + 2 * y) * stride + x0 * 4);
        const u32a *r1 = (const u32a *)((const uint8_t *)r0 + stride);
        int16_t *dst = yBlk[(y >> 2) * 2] + ((2 * y) & 7) * 8;
        for(int x = 0; x < 8; x++) // 2x2 pixels per step
        {
            uint32_t a0 = r0[2 * x], a1 = r0[2 * x + 1], b0 = r1[2 * x], b1 = r1[2 * x + 1];
            h = hashStep(h, a0, b0);
            h = hashStep(h, a1, b1);

            int16_t *d = dst + (x >> 2) * 64 + ((2 * x) & 7);
            ((u32a *)d)[0] = pkhbt((uint32_t)lumaRgba(a0), (uint32_t)lumaRgba(a1));
            ((u32a *)(d + 8))[0] = pkhbt((uint32_t)lumaRgba(b0), (uint32_t)lumaRgba(b1));

            uint32_t m = uhadd8(uhadd8(a0, b0), uhadd8(a1, b1)); // 2x2 average
            uint32_t br = uxtb16r8(m), ag = uxtb16(m);
            cb[y * 8 + x] = (int16_t)(smlatb(ag, (uint32_t)CB_G, smlad(br, PACK16(CB_B, CB_R), 1 << 14)) >> 15);
            cr[y * 8 + x] = (int16_t)(smlatb(ag, (uint32_t)CR_G, smlad(br, PACK16(CR_B, CR_R), 1 << 14)) >> 15);
        }
    }
    *hash = h;
}

// The 16-bit formats, two pixels at a time, straight from their 4 to 6 bits per color: the factors contain
// the step to 8 bits. Color from the brightness: Cb = 0.564 (B - Y), Cr = 0.713 (R - Y). Few constants and
// operations matter here: with more, the compiler loads them again for every pixel. Differs from
// convertMcuScalar16 by 1 at most (brightness) or 2 (color).
static inline __attribute__((always_inline)) void convertMcu16(int16_t yBlk[4][64], int16_t *cb, int16_t *cr,
                                                               const uint8_t *fb, uint32_t format, uint32_t stride,
                                                               uint32_t x0, uint32_t y0, uint32_t *hash)
{
#define FIX16(v) ((int32_t)((v) * 2048 + 0.5))
    const double rb = format == JPEG_FMT_RGBA4 ? 17.0 : 255.0 / 31, g6 = format == JPEG_FMT_RGB565 ? 255.0 / 63 : rb;
    const uint32_t shiftR = format == JPEG_FMT_RGBA4 ? 12 : 11;
    const uint32_t shiftG = format == JPEG_FMT_RGB565 ? 5 : format == JPEG_FMT_RGB5A1 ? 6 : 8;
    const uint32_t shiftB = format == JPEG_FMT_RGB565 ? 0 : format == JPEG_FMT_RGB5A1 ? 1 : 4;
    const uint32_t maskRb = format == JPEG_FMT_RGBA4 ? 0x000F000F : 0x001F001F;
    const uint32_t maskG = format == JPEG_FMT_RGB565 ? 0x003F003F : maskRb;
    const uint32_t kRG = PACK16(FIX16(0.299 * rb), FIX16(0.587 * g6)), kB = (uint32_t)FIX16(0.114 * rb);
    const int32_t biasY = 1024 - (128 << 11);
    // Of the sums of 4 pixels; the sum of Y - 128 is 512 too low
    const uint32_t kCb = PACK16((int32_t)(0.564 / 4 * rb * 8192 + 0.5), -(int32_t)(0.564 / 4 * 8192 + 0.5));
    const uint32_t kCr = PACK16((int32_t)(0.713 / 4 * rb * 8192 + 0.5), -(int32_t)(0.713 / 4 * 8192 + 0.5));
    const int32_t biasCb = 4096 - 512 * (int32_t)(0.564 / 4 * 8192 + 0.5), biasCr = 4096 - 512 * (int32_t)(0.713 / 4 * 8192 + 0.5);
#undef FIX16
    uint32_t h = hash ? *hash : 0;
    const u32a *row = (const u32a *)(fb + y0 * stride + x0 * 2);
    for(int half = 0; half < 4; half += 2)
        for(int y = 0; y < 4; y++, row = (const u32a *)((const uint8_t *)row + 2 * stride - 32))
        {
            u32a *d = (u32a *)(yBlk[half] + y * 16);
            for(int x = 0; x < 8; x++, row++, d++)
            {
                if(x == 4)
                    d += 32 - 4; // the block to the right
                uint32_t a = row[0], b = *(const u32a *)((const uint8_t *)row + stride);
                if(hash)
                    h = hashStep(h, a, b);
                uint32_t r = (a >> shiftR) & maskRb, g = (a >> shiftG) & maskG, bl = (a >> shiftB) & maskRb;
                int32_t p0 = smlabb(r, kRG, smlabt(g, kRG, smlabb(bl, kB, biasY)));
                int32_t p1 = smlatb(r, kRG, smlatt(g, kRG, smlatb(bl, kB, biasY)));
                uint32_t ya = pkhtbAsr11((uint32_t)p1 << 5, p0);
                d[0] = ya;
                uint32_t r2 = (b >> shiftR) & maskRb, g2 = (b >> shiftG) & maskG, bl2 = (b >> shiftB) & maskRb;
                p0 = smlabb(r2, kRG, smlabt(g2, kRG, smlabb(bl2, kB, biasY)));
                p1 = smlatb(r2, kRG, smlatt(g2, kRG, smlatb(bl2, kB, biasY)));
                uint32_t yb = pkhtbAsr11((uint32_t)p1 << 5, p0);
                d[4] = yb;
                r += r2;
                bl += bl2;
                r += r >> 16;
                bl += bl >> 16;
                ya = sadd16(ya, yb);
                ya += ya >> 16; // (the low half is the sum)
                *cb++ = (int16_t)(smlad(pkhbt(bl, ya), kCb, biasCb) >> 13);
                *cr++ = (int16_t)(smlad(pkhbt(r, ya), kCr, biasCr) >> 13);
            }
        }
    if(hash)
        *hash = h;
}

static inline __attribute__((always_inline)) void convertMcuFast(int16_t yBlk[4][64], int16_t *cb, int16_t *cr,
                                                                 const uint8_t *fb, uint32_t format, uint32_t stride,
                                                                 uint32_t x0, uint32_t y0, uint32_t *hash)
{
    if(format == JPEG_FMT_BGR8)
        convertMcuBgr8(yBlk, cb, cr, fb, stride, x0, y0, hash);
    else if(format == JPEG_FMT_RGBA8)
        convertMcuRgba8(yBlk, cb, cr, fb, stride, x0, y0, hash);
    else if(format == JPEG_FMT_RGB565) // (a constant format: no tests in the loop)
        convertMcu16(yBlk, cb, cr, fb, JPEG_FMT_RGB565, stride, x0, y0, hash);
    else if(format == JPEG_FMT_RGB5A1)
        convertMcu16(yBlk, cb, cr, fb, JPEG_FMT_RGB5A1, stride, x0, y0, hash);
    else
        convertMcu16(yBlk, cb, cr, fb, JPEG_FMT_RGBA4, stride, x0, y0, hash);
}

// ---------------------------------------------------------------------------
// Headers

static uint8_t *put16(uint8_t *p, uint32_t v)
{
    *p++ = (uint8_t)(v >> 8);
    *p++ = (uint8_t)v;
    return p;
}

static uint8_t *putDht(uint8_t *p, uint8_t tc_th, const uint8_t *bits, const uint8_t *vals)
{
    uint32_t n = 0;
    for(int i = 0; i < 16; i++)
        n += bits[i];
    *p++ = 0xFF; *p++ = 0xC4;
    p = put16(p, 2 + 1 + 16 + n);
    *p++ = tc_th;
    memcpy(p, bits, 16); p += 16;
    memcpy(p, vals, n); p += n;
    return p;
}

static uint8_t *writeHeaders(const JpegEncoder *enc, uint8_t *p, uint32_t width, uint32_t height, bool full444)
{
    static const uint8_t soiApp0[] = {
        0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0x00, 0x01, 0x01, 0x00,
        0x00, 0x01, 0x00, 0x01, 0x00, 0x00,
    };
    memcpy(p, soiApp0, sizeof(soiApp0)); p += sizeof(soiApp0);

    *p++ = 0xFF; *p++ = 0xDB; p = put16(p, 2 + 2 * 65);
    *p++ = 0; memcpy(p, enc->dqtY, 64); p += 64;
    *p++ = 1; memcpy(p, enc->dqtC, 64); p += 64;

    *p++ = 0xFF; *p++ = 0xC0; p = put16(p, 17);
    *p++ = 8;
    p = put16(p, height);
    p = put16(p, width);
    *p++ = 3;
    *p++ = 1; *p++ = full444 ? 0x11 : 0x22; *p++ = 0; // Y: 2x2 sampling (4:2:0) or 1x1 (4:4:4), quant table 0
    *p++ = 2; *p++ = 0x11; *p++ = 1;                  // Cb
    *p++ = 3; *p++ = 0x11; *p++ = 1;                  // Cr

    p = putDht(p, 0x00, dcYBits, dcVals);
    p = putDht(p, 0x10, acYBits, acYVals);
    p = putDht(p, 0x01, dcCBits, dcVals);
    p = putDht(p, 0x11, acCBits, acCVals);

    static const uint8_t sos[] = {
        0xFF, 0xDA, 0x00, 0x0C, 0x03, 0x01, 0x00, 0x02, 0x11, 0x03, 0x11, 0x00, 0x3F, 0x00,
    };
    memcpy(p, sos, sizeof(sos)); p += sizeof(sos);
    return p;
}

// ---------------------------------------------------------------------------

#define HEADER_MAX_SIZE 700
#define MCU_MAX_SIZE    4096 // generous worst case for 6 blocks incl. byte stuffing

typedef struct ScanState {
    BitWriter w;
    int dcY, dcCb, dcCr;
    uint32_t hash;
    uint32_t *mcuHashes;
} ScanState;

// Hash of one MCU, the same in the conversion and in jpegMcuHashes: one
// hashStep per word of each pair of image rows. Each step is a bijection,
// so a single changed word always changes it.
#define MCU_HASH_SEED 0x811C9DC5u

static inline __attribute__((always_inline)) void encodeBlockRef(JpegEncoder *enc, ScanState *st, int32_t *blk,
                                                                 int chroma, int *prevDc)
{
    uint64_t (*clk)(void) = enc->clock;
    const uint32_t *qmul = chroma ? enc->qmulC : enc->qmulY;
    int16_t q[64];
    uint32_t hi, lo;
    uint64_t t0 = clk ? clk() : 0;
    fdctRef(blk);
    uint64_t t1 = clk ? clk() : 0;
    quantRef(blk, qmul, q, &hi, &lo);
    uint64_t t2 = clk ? clk() : 0;
    entropyBlock(&st->w, q, hi, lo, prevDc, chroma ? &huffDcC : &huffDcY, chroma ? &huffAcC : &huffAcY);
    if(clk)
    {
        uint64_t t3 = clk();
        enc->profile.dct += t1 - t0;
        enc->profile.quant += t2 - t1;
        enc->profile.entropy += t3 - t2;
        enc->profile.blocks++;
    }
}

static inline __attribute__((always_inline)) void encodeBlockFast(JpegEncoder *enc, ScanState *st, int16_t *blk,
                                                                  int chroma, int *prevDc)
{
    uint64_t (*clk)(void) = enc->clock;
    const uint32_t *qmul = chroma ? enc->qmulC : enc->qmulY;
    int16_t q[64];
    uint32_t hi, lo;
    uint64_t t0 = clk ? clk() : 0;
    fdctFast(blk);
    uint64_t t1 = clk ? clk() : 0;
    quantFast(blk, qmul, q, &hi, &lo);
    uint64_t t2 = clk ? clk() : 0;
    entropyBlock(&st->w, q, hi, lo, prevDc, chroma ? &huffDcC : &huffDcY, chroma ? &huffAcC : &huffAcY);
    if(clk)
    {
        uint64_t t3 = clk();
        enc->profile.dct += t1 - t0;
        enc->profile.quant += t2 - t1;
        enc->profile.entropy += t3 - t2;
        enc->profile.blocks++;
    }
}

// Packed image of changed MCUs, 4:4:4 with 8x8 MCUs (one block per
// component: 4:4:4 with 16x16 MCUs would need 12 blocks per MCU, the limit
// is 10). Every 16x16 source MCU spans two MCU rows of the packed image,
// so each row of 15 source MCUs is encoded as its top halves, then its
// bottom halves; the last row is padded with flat MCUs.
static inline __attribute__((always_inline)) int encodePacked444(JpegEncoder *enc, ScanState *st,
                                                                 const uint8_t *fb, uint32_t format,
                                                                 uint32_t stride, uint32_t mcusX,
                                                                 const uint16_t *mcuList, uint32_t n)
{
    uint64_t (*clk)(void) = enc->clock;
    for(uint32_t row = 0; row * mcusX < n; row++)
    {
        uint32_t first = row * mcusX, count = n - first < mcusX ? n - first : mcusX;
        for(uint32_t half = 0; half < 2; half++)
        {
            for(uint32_t i = 0; i < count; i++)
            {
                if(st->w.end - st->w.p < MCU_MAX_SIZE)
                    return 0;
                uint32_t idx = mcuList[first + i];
                uint32_t mx = (idx % mcusX) * 16, my = (idx / mcusX) * 16 + half * 8;
                int16_t yBlk[2][64] __attribute__((aligned(4))), cb[2][64] __attribute__((aligned(4))),
                        cr[2][64] __attribute__((aligned(4)));
                uint64_t t0 = clk ? clk() : 0;
                convertHalf444(yBlk, cb, cr, fb, format, stride, mx, my);
                if(clk)
                    enc->profile.convert += clk() - t0;
                for(int b = 0; b < 2; b++)
                {
                    encodeBlockFast(enc, st, yBlk[b], 0, &st->dcY);
                    encodeBlockFast(enc, st, cb[b], 1, &st->dcCb);
                    encodeBlockFast(enc, st, cr[b], 1, &st->dcCr);
                }
            }
            for(uint32_t i = count; i < mcusX; i++) // padding: 2 flat 8x8 MCUs per missing source MCU
            {
                if(st->w.end - st->w.p < 16)
                    return 0;
                for(int b = 0; b < 6; b++)
                {
                    const HuffTable *dc = b % 3 == 0 ? &huffDcY : &huffDcC, *ac = b % 3 == 0 ? &huffAcY : &huffAcC;
                    putBits(&st->w, dc->code[0], dc->size[0]);
                    putBits(&st->w, ac->code[0x00], ac->size[0x00]);
                }
            }
        }
    }
    return 1;
}

static inline __attribute__((always_inline)) int encodeScan(JpegEncoder *enc, ScanState *st, const uint8_t *fb,
                                                            uint32_t format, uint32_t stride,
                                                            uint32_t width, uint32_t height,
                                                            const uint16_t *mcuList, uint32_t mcuCount)
{
    uint64_t (*clk)(void) = enc->clock;
    uint32_t mcusX = width / 16;
    if(mcuList != NULL && !enc->reference)
        return encodePacked444(enc, st, fb, format, stride, mcusX, mcuList, mcuCount);
    uint32_t n = mcuList != NULL ? mcuCount : mcusX * (height / 16);
    for(uint32_t i = 0; i < n; i++)
    {
        {
            uint32_t idx = mcuList != NULL ? mcuList[i] : i;
            uint32_t mx = (idx % mcusX) * 16, my = (idx / mcusX) * 16;
            if(st->w.end - st->w.p < MCU_MAX_SIZE)
                return 0;

            uint64_t t0 = clk ? clk() : 0;
            if(enc->reference)
            {
                int32_t yBlk[4][64], cb[64], cr[64];
                convertMcuRef(yBlk, cb, cr, fb, format, stride, mx, my, NULL);
                if(clk)
                    enc->profile.convert += clk() - t0;
                for(int i = 0; i < 4; i++)
                    encodeBlockRef(enc, st, yBlk[i], 0, &st->dcY);
                encodeBlockRef(enc, st, cb, 1, &st->dcCb);
                encodeBlockRef(enc, st, cr, 1, &st->dcCr);
            }
            else
            {
                int16_t yBlk[4][64] __attribute__((aligned(4))), cb[64] __attribute__((aligned(4))),
                        cr[64] __attribute__((aligned(4)));
                uint32_t h = MCU_HASH_SEED;
                convertMcuFast(yBlk, cb, cr, fb, format, stride, mx, my, &h);
                if(st->mcuHashes != NULL)
                    st->mcuHashes[idx] = h;
                st->hash = rotr(st->hash, 7) ^ h;
                if(clk)
                    enc->profile.convert += clk() - t0;
                for(int i = 0; i < 4; i++)
                    encodeBlockFast(enc, st, yBlk[i], 0, &st->dcY);
                encodeBlockFast(enc, st, cb, 1, &st->dcCb);
                encodeBlockFast(enc, st, cr, 1, &st->dcCr);
            }
        }
    }

    // Pad the last MCU row of a packed image with flat MCUs (DC unchanged, no AC)
    if(mcuList != NULL && n % mcusX != 0)
    {
        for(uint32_t i = n % mcusX; i < mcusX; i++)
        {
            if(st->w.end - st->w.p < 16)
                return 0;
            for(int b = 0; b < 6; b++)
            {
                const HuffTable *dc = b < 4 ? &huffDcY : &huffDcC, *ac = b < 4 ? &huffAcY : &huffAcC;
                putBits(&st->w, dc->code[0], dc->size[0]);
                putBits(&st->w, ac->code[0x00], ac->size[0x00]);
            }
        }
    }
    return 1;
}

void jpegMcuHashes(const uint8_t *fb, uint32_t format, uint32_t stride,
                   uint32_t width, uint32_t height, uint32_t *hashes)
{
    uint32_t wpr = 4 * bytesPerPixel(format); // words per 16-pixel row of an MCU
    uint32_t mcusX = width / 16;
    for(uint32_t my = 0; my < height / 16; my++)
    {
        uint32_t *h = hashes + my * mcusX;
        for(uint32_t mx = 0; mx < mcusX; mx++)
            h[mx] = MCU_HASH_SEED;
        for(uint32_t y = 0; y < 16; y += 2)
        {
            const u32a *r0 = (const u32a *)(fb + (my * 16 + y) * stride);
            const u32a *r1 = (const u32a *)((const uint8_t *)r0 + stride);
            __builtin_prefetch((const uint8_t *)r0 + 2 * stride);
            __builtin_prefetch((const uint8_t *)r1 + 2 * stride);
            for(uint32_t mx = 0; mx < mcusX; mx++, r0 += wpr, r1 += wpr)
            {
                uint32_t a = h[mx];
                for(uint32_t k = 0; k < wpr; k += 4)
                {
                    a = hashStep(a, r0[k], r1[k]);
                    a = hashStep(a, r0[k + 1], r1[k + 1]);
                    a = hashStep(a, r0[k + 2], r1[k + 2]);
                    a = hashStep(a, r0[k + 3], r1[k + 3]);
                }
                h[mx] = a;
            }
        }
    }
}

size_t jpegEncode(JpegEncoder *enc, uint8_t *out, size_t outCap,
                  const uint8_t *fb, uint32_t format, uint32_t stride,
                  uint32_t width, uint32_t height, uint32_t *hash,
                  const uint16_t *mcuList, uint32_t mcuCount, uint32_t *mcuHashes)
{
    if(outCap < HEADER_MAX_SIZE + MCU_MAX_SIZE || (width & 15) || (height & 15) || format > JPEG_FMT_RGBA4)
        return 0;
    uint32_t mcusX = width / 16;
    if(mcuList != NULL && (mcuCount == 0 || mcuCount > mcusX * (height / 16)))
        return 0;
    uint32_t outHeight = mcuList != NULL ? (mcuCount + mcusX - 1) / mcusX * 16 : height;
    // The SIMD paths read whole words: rows must be word aligned
    if(!enc->reference && ((uintptr_t)fb & 3 || stride & 3))
        return 0;

    ScanState st = { .w = { .p = writeHeaders(enc, out, width, outHeight, mcuList != NULL && !enc->reference), .end = out + outCap, .buf = 0, .cnt = 0 },
                     .dcY = 0, .dcCb = 0, .dcCr = 0, .hash = 0x811C9DC5u,
                     .mcuHashes = enc->reference ? NULL : mcuHashes };

    int ok;
    switch(format) // one specialized copy of the scan loop per format
    {
        case JPEG_FMT_RGBA8:  ok = encodeScan(enc, &st, fb, JPEG_FMT_RGBA8, stride, width, height, mcuList, mcuCount); break;
        case JPEG_FMT_BGR8:   ok = encodeScan(enc, &st, fb, JPEG_FMT_BGR8, stride, width, height, mcuList, mcuCount); break;
        case JPEG_FMT_RGB565: ok = encodeScan(enc, &st, fb, JPEG_FMT_RGB565, stride, width, height, mcuList, mcuCount); break;
        case JPEG_FMT_RGB5A1: ok = encodeScan(enc, &st, fb, JPEG_FMT_RGB5A1, stride, width, height, mcuList, mcuCount); break;
        default:              ok = encodeScan(enc, &st, fb, JPEG_FMT_RGBA4, stride, width, height, mcuList, mcuCount); break;
    }
    if(!ok)
        return 0;

    flushBits(&st.w);
    if(enc->clock)
        enc->profile.frames++;
    if(st.w.end - st.w.p < 2)
        return 0;
    *st.w.p++ = 0xFF;
    *st.w.p++ = 0xD9;
    if(hash != NULL)
        *hash = enc->reference ? 0 : st.hash;
    return (size_t)(st.w.p - out);
}
