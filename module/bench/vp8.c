// Compact VP8 encoder for the codec comparison (RFC 6386). libvpx needs more than 2 MB for
// 240 x 400, too much for the module; this needs about 0.45 MB and no stack to speak of.
//
// Used of the format: key and inter frames that only refer to the previous frame, whole-macroblock
// motion vectors in half pixels (version 2: bilinear prediction), 16x16 intra prediction (no 4x4
// modes, no split vectors), no loop filter, coefficient and vector probabilities that follow the
// statistics of the previous frame. The format's inverse transforms are exact: no drift.
//
// Two passes, each of which can run on several cores:
//  1. bands of macroblock rows: conversion, motion search, transform, reconstruction. Bands do not
//     depend on each other: the first row of a band only uses intra modes that need no row above.
//  2. entropy coding, one job per token partition (rows i, i + n, ...), after the modes, which
//     are coded in between on the calling thread.
// Macroblocks whose pixels did not change are found by a hash, before the conversion.
//
// The probability tables are libvpx's, see third_party/vp8.

#include "codec.h"

// The color conversion and the SIMD helpers of Telescope's JPEG encoder, as a private copy
#define jpegInit           vp8JpegInit
#define jpegInitChroma     vp8JpegInitChroma
#define jpegBytesPerPixel  vp8JpegBytesPerPixel
#define jpegMcuHashes      vp8JpegMcuHashes
#define jpegEncode         vp8JpegEncode
#include "../source/jpeg.c"
#include "third_party/vp8/tables.h"

#define INLINE static inline __attribute__((always_inline))

// ---------------------------------------------------------------------------
// More ARMv6 helpers

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t s)
{
    uint32_t r;
    __asm__("usada8 %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(s));
    return r;
}
INLINE uint32_t shadd16(uint32_t a, uint32_t b)
{
    uint32_t r;
    __asm__("shadd16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
INLINE uint32_t uxtab16(uint32_t a, uint32_t b)
{
    uint32_t r;
    __asm__("uxtab16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
INLINE uint32_t uxtab16r8(uint32_t a, uint32_t b)
{
    uint32_t r;
    __asm__("uxtab16 %0, %1, %2, ror #8" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
INLINE uint32_t sat8x2(uint32_t a) // two signed 16-bit lanes to 0..255
{
    uint32_t r;
    __asm__("usat16 %0, #8, %1" : "=r"(r) : "r"(a) : "cc");
    return r;
}
INLINE uint32_t uqsub16(uint32_t a, uint32_t b) // unsigned, not below 0
{
    uint32_t r;
    __asm__("uqsub16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}
INLINE uint32_t ssat8x2(uint32_t a) // to -128..127
{
    uint32_t r;
    __asm__("ssat16 %0, #8, %1" : "=r"(r) : "r"(a) : "cc");
    return r;
}
#else
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t s)
{
    for(int i = 0; i < 32; i += 8)
    {
        int d = (int)((a >> i) & 0xFF) - (int)((b >> i) & 0xFF);
        s += (uint32_t)(d < 0 ? -d : d);
    }
    return s;
}
INLINE uint32_t shadd16(uint32_t a, uint32_t b) { return pack16((lo16(a) + lo16(b)) >> 1, (hi16(a) + hi16(b)) >> 1); }
INLINE uint32_t uxtab16(uint32_t a, uint32_t b) { return sadd16(a, b & 0x00FF00FF); }
INLINE uint32_t uxtab16r8(uint32_t a, uint32_t b) { return sadd16(a, (b >> 8) & 0x00FF00FF); }
INLINE uint32_t uqsub16(uint32_t a, uint32_t b)
{
    uint32_t al = a & 0xFFFF, bl = b & 0xFFFF, ah = a >> 16, bh = b >> 16;
    return (al > bl ? al - bl : 0) | (ah > bh ? ah - bh : 0) << 16;
}
INLINE int32_t clampTo(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }
INLINE uint32_t sat8x2(uint32_t a) { return pack16(clampTo(lo16(a), 0, 255), clampTo(hi16(a), 0, 255)); }
INLINE uint32_t ssat8x2(uint32_t a) { return pack16(clampTo(lo16(a), -128, 127), clampTo(hi16(a), -128, 127)); }
#endif

INLINE uint32_t ld32(const uint8_t *p)
{
    uint32_t v;
    __builtin_memcpy(&v, p, 4); // one (maybe unaligned) LDR
    return v;
}
INLINE void st32(uint8_t *p, uint32_t v) { *(u32a *)p = v; } // aligned
// Average of four bytes, rounded up
INLINE uint32_t avg4(uint32_t a, uint32_t b) { return (a | b) - (((a ^ b) >> 1) & 0x7F7F7F7Fu); }

// ---------------------------------------------------------------------------
// Encoder state

#define MAX_MBX     15
#define MAX_MBY     25
#define MAX_JOBS    6
#define MAX_PARTS   4
#define COEF_BYTES  480 // per macroblock: 25 end positions + 400 coefficients, and some escapes
#define MODE_BYTES  8192 // first partition, at most

enum { PRED_DC, PRED_V, PRED_H, PRED_TM };

typedef struct Mv { int16_t x, y; } Mv; // quarter pixels

typedef struct MbInfo {
    uint32_t nz;     // blocks with coefficients: bit 0..15 Y, 16..19 U, 20..23 V, 24 Y2; 0: skipped
    uint32_t coefs;  // offset of its coefficients in Enc.coefs
    uint8_t intra, yMode, uvMode, pad;
} MbInfo;

typedef struct Quant {
    int32_t dc, ac;          // steps
    uint32_t dcMul, acMul;   // 2^16 / step
    int32_t dcMin, acMin;    // smaller ones become 0
    int32_t dcRound, acRound;// added before the division
    uint32_t sadMin;         // blocks with less than this have no AC coefficients
} Quant;

typedef struct Bool {
    uint32_t low, range;
    int32_t count;
    uint8_t *p, *start;
} Bool;

// Occurrences of the 12 tokens per context; noEob: those coded right after a zero (no end node)
typedef struct Stats {
    uint16_t token[4 * 8 * 3][12];
    uint16_t noEob[4 * 8 * 3];
} Stats;

typedef struct Enc {
    uint32_t width, height, mbx, mby, cores;
    CodecEnv env;
    bool needKey, haveStats;
    int quality;
    uint32_t lambda;            // SAD per bit
    uint32_t qindex;
    Quant qy1, qy2, quv;
    uint8_t *ref, *cur;         // reconstructed images, Y then U then V, no border
    uint8_t *image[2];
    uint8_t *coefs;
    Mv *mvs, *mvsBefore;        // of this frame and the one before
    Mv mvStore[2][MAX_MBX * MAX_MBY];
    MbInfo mb[MAX_MBX * MAX_MBY];
    uint32_t hash[MAX_MBX * MAX_MBY];
    uint16_t costs[MAX_MBX * MAX_MBY]; // of the last search

    uint8_t prob[4 * 8 * 3][11];
    uint8_t mvProb[2][19];
    uint16_t mvCount[2][19][2];
    uint16_t cost[257];         // of a bool, 1/256 bits
    Stats stats[MAX_PARTS];

    // this frame
    const CodecFrame *frame;
    bool key;
    uint32_t bands, parts;
    uint32_t partCap;
    uint8_t *part[MAX_PARTS];
    uint32_t partSize[MAX_PARTS];
} Enc;

// ---------------------------------------------------------------------------
// Bool coder

INLINE void boolStart(Bool *b, uint8_t *p)
{
    b->low = 0;
    b->range = 255;
    b->count = -24;
    b->p = b->start = p;
}

static __attribute__((noinline)) void boolCarry(uint8_t *p)
{
    while(*--p == 0xFF)
        *p = 0;
    ++*p;
}

INLINE void putBool(Bool *b, uint32_t bit, uint32_t prob)
{
    uint32_t split = 1 + (((b->range - 1) * prob) >> 8);
    uint32_t low = b->low, range;
    if(bit)
    {
        low += split;
        range = b->range - split;
    }
    else
        range = split;
    int shift = __builtin_clz(range) - 24;
    b->range = range << shift;
    int32_t count = b->count + shift;
    if(count >= 0)
    {
        int offset = shift - count;
        if((low << (offset - 1)) & 0x80000000u)
            boolCarry(b->p);
        *b->p++ = (uint8_t)(low >> (24 - offset));
        low = (low << offset) & 0xFFFFFF;
        shift = count;
        count -= 8;
    }
    b->low = low << shift;
    b->count = count;
}

static void putLiteral(Bool *b, uint32_t v, int bits)
{
    while(bits-- > 0)
        putBool(b, (v >> bits) & 1, 128);
}

static uint32_t boolEnd(Bool *b)
{
    for(int i = 0; i < 32; i++)
        putBool(b, 0, 128);
    return (uint32_t)(b->p - b->start);
}

// ---------------------------------------------------------------------------
// Quantizers

static const uint8_t dcSteps[128] = {
    4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17, 17, 18, 19, 20, 20, 21, 21, 22, 22, 23, 23, 24, 25, 25, 26,
    27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 46, 47, 48, 49, 50, 51, 52, 53,
    54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 76, 77, 78, 79, 80, 81,
    82, 83, 84, 85, 86, 87, 88, 89, 91, 93, 95, 96, 98, 100, 101, 102, 104, 106, 108, 110, 112, 114, 116, 118, 122, 124,
    126, 128, 130, 132, 134, 136, 138, 140, 143, 145, 148, 151, 154, 157,
};
static const uint16_t acSteps[128] = {
    4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33,
    34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 60, 62, 64, 66,
    68, 70, 72, 74, 76, 78, 80, 82, 84, 86, 88, 90, 92, 94, 96, 98, 100, 102, 104, 106, 108, 110, 112, 114, 116, 119,
    122, 125, 128, 131, 134, 137, 140, 143, 146, 149, 152, 155, 158, 161, 164, 167, 170, 173, 177, 181, 185, 189, 193,
    197, 201, 205, 209, 213, 217, 221, 225, 229, 234, 239, 245, 249, 254, 259, 264, 269, 274, 279, 284,
};

static void setQuant(Quant *q, int dc, int ac)
{
    q->dc = dc;
    q->ac = ac;
    q->dcMul = (65536u + (uint32_t)dc - 1) / (uint32_t)dc;
    q->acMul = (65536u + (uint32_t)ac - 1) / (uint32_t)ac;
    q->dcRound = dc * 7 / 16;
    q->acRound = ac * 5 / 16; // fewer bits for hardly more error
    q->dcMin = dc - q->dcRound;
    q->acMin = ac - q->acRound;
    q->sadMin = (uint32_t)q->acMin * 2; // below 7/6 there is provably none, and up to 2 hardly ever
}

// Quantizer index for the PSNR of Telescope's JPEG at qualities 0, 10 .. 100 (measured)
static const uint8_t qualityIndex[11] = { 127, 105, 79, 67, 60, 53, 45, 34, 22, 11, 0 };

static void setQuality(Enc *e, int quality)
{
    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    uint32_t i = (uint32_t)quality / 10, f = (uint32_t)quality % 10;
    uint32_t qi = f == 0 ? qualityIndex[i] : (qualityIndex[i] * (10 - f) + qualityIndex[i + 1] * f + 5) / 10;
    e->quality = quality;
    e->qindex = qi;
    int dc = dcSteps[qi], ac = acSteps[qi];
    int ac2 = ac * 155 / 100;
    setQuant(&e->qy1, dc, ac);
    setQuant(&e->qy2, dc * 2, ac2 < 8 ? 8 : ac2);
    setQuant(&e->quv, dc > 132 ? 132 : dc, ac);
    e->lambda = (uint32_t)ac * 5 / 16 + 1;
}

// ---------------------------------------------------------------------------
// Transforms

// Residual src - pred, forward DCT: coefficient DC = sum / 2, natural order
static __attribute__((noinline)) void fdct4(const uint8_t *src, const uint8_t *pred, uint32_t stride, int16_t *out)
{
    // Vertical; lanes (x0, x2) in e, (x1, x3) in o
    uint32_t e[4], o[4];
    {
        uint32_t s0 = *(const u32a *)src, s1 = *(const u32a *)(src + 16), s2 = *(const u32a *)(src + 32), s3 = *(const u32a *)(src + 48);
        uint32_t p0 = *(const u32a *)pred, p1 = *(const u32a *)(pred + stride);
        uint32_t p2 = *(const u32a *)(pred + 2 * stride), p3 = *(const u32a *)(pred + 3 * stride);
        for(int k = 0; k < 2; k++)
        {
            uint32_t *d = k ? o : e;
            uint32_t r0, r1, r2, r3;
            if(k == 0)
            {
                r0 = ssub16(uxtb16(s0), uxtb16(p0)); r1 = ssub16(uxtb16(s1), uxtb16(p1));
                r2 = ssub16(uxtb16(s2), uxtb16(p2)); r3 = ssub16(uxtb16(s3), uxtb16(p3));
            }
            else
            {
                r0 = ssub16(uxtb16r8(s0), uxtb16r8(p0)); r1 = ssub16(uxtb16r8(s1), uxtb16r8(p1));
                r2 = ssub16(uxtb16r8(s2), uxtb16r8(p2)); r3 = ssub16(uxtb16r8(s3), uxtb16r8(p3));
            }
            uint32_t a = sadd16(r0, r3), b = sadd16(r1, r2), c = ssub16(r1, r2), f = ssub16(r0, r3);
            d[0] = sadd16(a, b);
            d[2] = ssub16(a, b);
            d[1] = sadd16(pmul(35468, c), pmul(85627, f));
            d[3] = ssub16(pmul(35468, f), pmul(85627, c));
        }
    }
    // Horizontal, two rows at a time
    for(int r = 0; r < 4; r += 2)
    {
        uint32_t x0 = pkhbt(e[r], e[r + 1]), x2 = pkhtb(e[r + 1], e[r]);
        uint32_t x1 = pkhbt(o[r], o[r + 1]), x3 = pkhtb(o[r + 1], o[r]);
        uint32_t a = sadd16(x0, x3), b = sadd16(x1, x2), c = ssub16(x1, x2), f = ssub16(x0, x3);
        const uint32_t one = 0x00010001;
        uint32_t c0 = shadd16(sadd16(a, b), one), c2 = shadd16(ssub16(a, b), one);
        uint32_t c1 = shadd16(sadd16(pmul(35468, c), pmul(85627, f)), one);
        uint32_t c3 = shadd16(ssub16(pmul(35468, f), pmul(85627, c)), one);
        u32a *w = (u32a *)(out + 4 * r);
        w[0] = pkhbt(c0, c1); w[1] = pkhbt(c2, c3);
        w[2] = pkhtb(c1, c0); w[3] = pkhtb(c3, c2);
    }
}

// The format's inverse transform of `c` (natural order), added to the prediction in dst
static __attribute__((noinline)) void idct4(const int16_t *c, uint8_t *dst, uint32_t stride)
{
    const u32a *s = (const u32a *)c;
    uint32_t t[2][4];
    for(int k = 0; k < 2; k++) // vertical, columns (0 1), (2 3)
    {
        uint32_t i0 = s[k], i4 = s[2 + k], i8 = s[4 + k], i12 = s[6 + k];
        uint32_t a = sadd16(i0, i8), b = ssub16(i0, i8);
        uint32_t cc = ssub16(pmul(35468, i4), sadd16(i12, pmul(20091, i12)));
        uint32_t d = sadd16(sadd16(i4, pmul(20091, i4)), pmul(35468, i12));
        t[k][0] = sadd16(a, d);
        t[k][3] = ssub16(a, d);
        t[k][1] = sadd16(b, cc);
        t[k][2] = ssub16(b, cc);
    }
    for(int r = 0; r < 4; r += 2) // horizontal, rows (r, r + 1)
    {
        uint32_t i0 = pkhbt(t[0][r], t[0][r + 1]), i1 = pkhtb(t[0][r + 1], t[0][r]);
        uint32_t i2 = pkhbt(t[1][r], t[1][r + 1]), i3 = pkhtb(t[1][r + 1], t[1][r]);
        i0 = sadd16(i0, 0x00040004);
        uint32_t a = sadd16(i0, i2), b = ssub16(i0, i2);
        uint32_t cc = ssub16(pmul(35468, i1), sadd16(i3, pmul(20091, i3)));
        uint32_t d = sadd16(sadd16(i1, pmul(20091, i1)), pmul(35468, i3));
        uint32_t x0 = sadd16(a, d), x3 = ssub16(a, d), x1 = sadd16(b, cc), x2 = ssub16(b, cc);
        x0 = shadd16(shadd16(shadd16(x0, 0), 0), 0);
        x1 = shadd16(shadd16(shadd16(x1, 0), 0), 0);
        x2 = shadd16(shadd16(shadd16(x2, 0), 0), 0);
        x3 = shadd16(shadd16(shadd16(x3, 0), 0), 0);
        u32a *d0 = (u32a *)dst, *d1 = (u32a *)(dst + stride);
        uint32_t p = *d0, q = *d1;
        *d0 = sat8x2(uxtab16(pkhbt(x0, x2), p)) | sat8x2(uxtab16r8(pkhbt(x1, x3), p)) << 8;
        *d1 = sat8x2(uxtab16(pkhtb(x2, x0), q)) | sat8x2(uxtab16r8(pkhtb(x3, x1), q)) << 8;
        dst += 2 * stride;
    }
}

INLINE void addDc4(int dc, uint8_t *dst, uint32_t stride)
{
    uint32_t v = PACK16((dc + 4) >> 3, (dc + 4) >> 3);
    if(v == 0)
        return;
    for(int r = 0; r < 4; r++, dst += stride)
    {
        uint32_t p = *(u32a *)dst;
        *(u32a *)dst = sat8x2(uxtab16(v, p)) | sat8x2(uxtab16r8(v, p)) << 8;
    }
}

static void walsh(const int16_t *in, int16_t *out)
{
    int32_t t[16];
    for(int i = 0; i < 4; i++)
    {
        int a = in[4 * i] + in[4 * i + 2], d = in[4 * i + 1] + in[4 * i + 3];
        int c = in[4 * i + 1] - in[4 * i + 3], b = in[4 * i] - in[4 * i + 2];
        t[4 * i] = a + d; t[4 * i + 1] = b + c; t[4 * i + 2] = b - c; t[4 * i + 3] = a - d;
    }
    for(int i = 0; i < 4; i++)
    {
        int a = t[i] + t[8 + i], d = t[4 + i] + t[12 + i], c = t[4 + i] - t[12 + i], b = t[i] - t[8 + i];
        out[i] = (int16_t)((a + d + 1) >> 1);
        out[4 + i] = (int16_t)((b + c + 1) >> 1);
        out[8 + i] = (int16_t)((b - c + 1) >> 1);
        out[12 + i] = (int16_t)((a - d + 1) >> 1);
    }
}

static void inverseWalsh(const int16_t *in, int16_t *out)
{
    int32_t t[16];
    for(int i = 0; i < 4; i++)
    {
        int a = in[i] + in[12 + i], b = in[4 + i] + in[8 + i], c = in[4 + i] - in[8 + i], d = in[i] - in[12 + i];
        t[i] = a + b; t[4 + i] = c + d; t[8 + i] = a - b; t[12 + i] = d - c;
    }
    for(int i = 0; i < 16; i += 4)
    {
        int a = t[i] + t[i + 3], b = t[i + 1] + t[i + 2], c = t[i + 1] - t[i + 2], d = t[i] - t[i + 3];
        out[i] = (int16_t)((a + b + 3) >> 3);
        out[i + 1] = (int16_t)((c + d + 3) >> 3);
        out[i + 2] = (int16_t)((a - b + 3) >> 3);
        out[i + 3] = (int16_t)((d - c + 3) >> 3);
    }
}

// Which of c[1..15] are not below q->acMin: bit i for c[i]
INLINE uint32_t acMask(const int16_t *c, const Quant *q)
{
    const u32a *w = (const u32a *)c;
    const uint32_t up = (uint32_t)(q->acMin - 1) * 0x00010001u, top = up * 2;
    uint32_t mask = 0;
#pragma GCC unroll 8
    for(int i = 0; i < 8; i++) // |x| <= t for both lanes: x + t is in 0..2t
    {
        uint32_t t = uqsub16(sadd16(i ? w[i] : w[0] & 0xFFFF0000u, up), top);
        if(t != 0)
            mask |= ((t & 0xFFFF ? 1u : 0u) | (t >> 16 ? 2u : 0u)) << (2 * i);
    }
    return mask;
}

// Sum of absolute differences of a 4x4 block; *sum: of the differences
INLINE uint32_t sad4(const uint8_t *src, const uint8_t *pred, uint32_t stride, int *sum)
{
    uint32_t d = 0, a = 0, b = 0;
#pragma GCC unroll 4
    for(int y = 0; y < 4; y++, src += 16, pred += stride)
    {
        uint32_t s = *(const u32a *)src, p = *(const u32a *)pred;
        d = usada8(s, p, d);
        a = usada8(s, 0, a);
        b = usada8(p, 0, b);
    }
    *sum = (int)a - (int)b;
    return d;
}

// Natural order -> place in the zigzag order
static const uint8_t unzigzag4[16] = { 0, 1, 5, 6, 2, 4, 7, 12, 3, 8, 11, 13, 9, 10, 14, 15 };

// Quantizes the coefficients of `mask` (bit i: c[i], natural order), the others become 0, and
// appends the block to *out: end position, a byte for each coefficient before it (zigzag order;
// -128: too large, its 16 bits are in a list after them). c gets the dequantized values.
// Returns the end position, `first` for an empty block.
static __attribute__((noinline)) int quantBlock(int16_t *c, const Quant *q, uint32_t mask, int first, uint8_t **out)
{
    uint8_t *o = *out;
    int eob = first, sum = 0, big = 0;
    int16_t bigs[16];
    uint32_t level[4] = { 0, 0, 0, 0 }, rest = mask;
    uint8_t *l = (uint8_t *)level;
    while(rest != 0)
    {
        int i = 31 - __builtin_clz(rest);
        rest &= ~(1u << i);
        int k = unzigzag4[i], v = c[i], s = v >> 31, a = (v ^ s) - s;
        int m = i ? (int)(((uint32_t)(a + q->acRound) * q->acMul) >> 16) : (int)(((uint32_t)(a + q->dcRound) * q->dcMul) >> 16);
        m = m > 2047 ? 2047 : m;
        sum += m;
        c[i] = (int16_t)(((m * (i ? q->ac : q->dc)) ^ s) - s);
        m = (m ^ s) - s;
        if(m > 127 || m < -127)
        {
            bigs[big++] = (int16_t)(k << 12 | (m & 0xFFF));
            m = -128;
        }
        l[k] = (uint8_t)m;
        if(k >= eob)
            eob = k + 1;
    }
    // A lone +-1 at a high frequency costs many bits and is hardly visible
    if(sum == 1 && eob > 6)
    {
        mask = 0;
        eob = first;
    }
    for(uint32_t zero = ~mask & (first ? 0xFFFEu : 0xFFFFu); zero != 0;)
    {
        int i = 31 - __builtin_clz(zero);
        zero &= ~(1u << i);
        c[i] = 0;
    }
    *o++ = (uint8_t)eob;
    for(int k = first; k < eob; k++)
        *o++ = l[k];
    for(int k = 0; k < big; k++) // few, any order: with their position
    {
        *o++ = (uint8_t)bigs[k];
        *o++ = (uint8_t)(bigs[k] >> 8);
    }
    *out = o;
    return eob;
}

INLINE bool dcZero(int v, const Quant *q)
{
    int s = v >> 31;
    return (v ^ s) - s < q->dcMin;
}

// ---------------------------------------------------------------------------
// Prediction

// dst aligned, stride = image stride. hx, hy: half a pixel to the right, down
static __attribute__((noinline)) void predLuma(uint8_t *dst, const uint8_t *ref, uint32_t stride, int hx, int hy)
{
    if(!hx && !hy)
    {
        for(int y = 0; y < 16; y++, dst += stride, ref += stride)
        {
            uint32_t a = ld32(ref), b = ld32(ref + 4), c = ld32(ref + 8), d = ld32(ref + 12);
            st32(dst, a); st32(dst + 4, b); st32(dst + 8, c); st32(dst + 12, d);
        }
    }
    else if(!hx || !hy)
    {
        uint32_t off = hx ? 1 : stride;
        for(int y = 0; y < 16; y++, dst += stride, ref += stride)
            for(int x = 0; x < 16; x += 4)
                st32(dst + x, avg4(ld32(ref + x), ld32(ref + x + off)));
    }
    else
        for(int x = 0; x < 16; x += 4) // the format's order: horizontal, rounded, then vertical
        {
            const uint8_t *r = ref + x;
            uint8_t *d = dst + x;
            uint32_t a = avg4(ld32(r), ld32(r + 1));
            for(int y = 0; y < 16; y++, d += stride)
            {
                r += stride;
                uint32_t b = avg4(ld32(r), ld32(r + 1));
                st32(d, avg4(a, b));
                a = b;
            }
        }
}

INLINE uint32_t blend4(uint32_t a, uint32_t b, uint32_t m) // m / 8 of b, rounded
{
    uint32_t n = 8 - m;
    uint32_t e = (uxtb16(a) * n + uxtb16(b) * m + 0x00040004) >> 3 & 0x00FF00FF;
    uint32_t o = (uxtb16r8(a) * n + uxtb16r8(b) * m + 0x00040004) >> 3 & 0x00FF00FF;
    return e | o << 8;
}

static __attribute__((noinline)) void predChroma(uint8_t *dst, const uint8_t *ref, uint32_t stride, uint32_t mx, uint32_t my)
{
    if(!mx && !my)
    {
        for(int y = 0; y < 8; y++, dst += stride, ref += stride)
        {
            uint32_t a = ld32(ref), b = ld32(ref + 4);
            st32(dst, a); st32(dst + 4, b);
        }
        return;
    }
    for(int x = 0; x < 8; x += 4)
    {
        const uint8_t *r = ref + x;
        uint8_t *d = dst + x;
        if(!my)
            for(int y = 0; y < 8; y++, d += stride, r += stride)
                st32(d, blend4(ld32(r), ld32(r + 1), mx));
        else
        {
            uint32_t a = mx ? blend4(ld32(r), ld32(r + 1), mx) : ld32(r);
            for(int y = 0; y < 8; y++, d += stride)
            {
                r += stride;
                uint32_t b = mx ? blend4(ld32(r), ld32(r + 1), mx) : ld32(r);
                st32(d, blend4(a, b, my));
                a = b;
            }
        }
    }
}

// Sums of absolute differences x 2 of half of the pixels: 4x1 pieces like the black squares of a
// chessboard. (Every other row would be simpler, but in pixel art drawn at twice the size or more
// most rows equal the next one: the search ended a pixel or half a pixel off.)
// src: 16 bytes per row, aligned. They stop early once above `limit`.
static __attribute__((noinline)) uint32_t sad16(const uint8_t *src, const uint8_t *ref, uint32_t stride, uint32_t limit)
{
    uint32_t s = 0;
    limit = limit / 2 + (limit & 1);
    for(int y = 0; y < 4; y++)
    {
#pragma GCC unroll 2
        for(int k = 0; k < 2; k++, src += 32)
        {
            const u32a *w = (const u32a *)src;
            uint32_t a = w[0], b = w[2], c = w[5], d = w[7];
            uint32_t ra = ld32(ref), rb = ld32(ref + 8);
            ref += stride;
            uint32_t rc = ld32(ref + 4), rd = ld32(ref + 12);
            ref += stride;
            s = usada8(a, ra, s);
            s = usada8(b, rb, s);
            s = usada8(c, rc, s);
            s = usada8(d, rd, s);
        }
        if(s >= limit)
            break;
    }
    return s * 2;
}

// Against the average of ref and ref + off
static __attribute__((noinline)) uint32_t sad16Half(const uint8_t *src, const uint8_t *ref, uint32_t stride,
                                                    uint32_t off, uint32_t limit)
{
    uint32_t s = 0;
    limit = limit / 2 + (limit & 1);
    for(int y = 0; y < 4; y++)
    {
#pragma GCC unroll 2
        for(int k = 0; k < 2; k++, src += 32)
        {
            const u32a *w = (const u32a *)src;
            s = usada8(w[0], avg4(ld32(ref), ld32(ref + off)), s);
            s = usada8(w[2], avg4(ld32(ref + 8), ld32(ref + 8 + off)), s);
            ref += stride;
            s = usada8(w[5], avg4(ld32(ref + 4), ld32(ref + 4 + off)), s);
            s = usada8(w[7], avg4(ld32(ref + 12), ld32(ref + 12 + off)), s);
            ref += stride;
        }
        if(s >= limit)
            break;
    }
    return s * 2;
}

static void fill(uint8_t *dst, uint32_t stride, uint32_t n, uint32_t v)
{
    for(uint32_t y = 0; y < n; y++, dst += stride)
        for(uint32_t x = 0; x < n; x += 4)
            st32(dst + x, v * 0x01010101u);
}

// Intra prediction of an n x n block from the reconstruction around it
static void predIntra(uint8_t *dst, uint32_t stride, uint32_t n, int mode, bool left, bool above)
{
    const uint8_t *up = dst - stride;
    if(mode == PRED_DC)
    {
        uint32_t sum = 0, cnt = 0;
        if(above)
        {
            for(uint32_t i = 0; i < n; i++)
                sum += up[i];
            cnt += n;
        }
        if(left)
        {
            for(uint32_t i = 0; i < n; i++)
                sum += dst[(int32_t)(i * stride) - 1];
            cnt += n;
        }
        fill(dst, stride, n, cnt == 0 ? 128 : (sum + cnt / 2) / cnt);
    }
    else if(mode == PRED_V)
    {
        if(!above)
            fill(dst, stride, n, 127);
        else
            for(uint32_t x = 0; x < n; x += 4)
            {
                uint32_t v = *(const u32a *)(up + x);
                for(uint32_t y = 0; y < n; y++)
                    st32(dst + y * stride + x, v);
            }
    }
    else if(mode == PRED_H)
        for(uint32_t y = 0; y < n; y++)
        {
            uint8_t *d = dst + y * stride;
            uint32_t v = (left ? d[-1] : 129) * 0x01010101u;
            for(uint32_t x = 0; x < n; x += 4)
                st32(d + x, v);
        }
    else // TM, only used with both neighbours
    {
        int corner = up[-1];
        for(uint32_t y = 0; y < n; y++)
        {
            uint8_t *d = dst + y * stride;
            int k = d[-1] - corner;
            uint32_t kk = PACK16(k, k);
            for(uint32_t x = 0; x < n; x += 4)
            {
                uint32_t u = *(const u32a *)(up + x);
                st32(d + x, sat8x2(uxtab16(kk, u)) | sat8x2(uxtab16r8(kk, u)) << 8);
            }
        }
    }
}

static uint32_t sadBlock(const uint8_t *src, uint32_t srcStride, const uint8_t *p, uint32_t stride, uint32_t n)
{
    uint32_t s = 0;
    for(uint32_t y = 0; y < n; y++)
        for(uint32_t x = 0; x < n; x += 4)
            s = usada8(*(const u32a *)(src + y * srcStride + x), *(const u32a *)(p + y * stride + x), s);
    return s;
}

// ---------------------------------------------------------------------------
// Pass 1

typedef struct Source { // one macroblock as bytes, 16 per row (chroma too: U at 0, V at 8)
    uint8_t y[256] __attribute__((aligned(8)));
    uint8_t uv[128] __attribute__((aligned(8)));
} Source;

INLINE uint32_t bytes4(uint32_t a, uint32_t b) // (p0 p1) (p2 p3), -128..127 -> bytes
{
    a = a & 0x00FF00FF;
    b = b & 0x00FF00FF;
    return ((a | a >> 8) & 0xFFFF) | (b | b >> 8) << 16;
}

static __attribute__((noinline)) void loadSource(Source *s, const CodecFrame *f, uint32_t x0, uint32_t y0)
{
    int16_t y[4][64] __attribute__((aligned(4))), cb[64] __attribute__((aligned(4))), cr[64] __attribute__((aligned(4)));
    uint32_t h = 0;
    switch(f->format)
    {
        case JPEG_FMT_RGBA8: convertMcuFast(y, cb, cr, f->fb, JPEG_FMT_RGBA8, f->stride, x0, y0, &h); break;
        case JPEG_FMT_BGR8: convertMcuFast(y, cb, cr, f->fb, JPEG_FMT_BGR8, f->stride, x0, y0, &h); break;
        case JPEG_FMT_RGB565: convertMcuFast(y, cb, cr, f->fb, JPEG_FMT_RGB565, f->stride, x0, y0, &h); break;
        case JPEG_FMT_RGB5A1: convertMcuFast(y, cb, cr, f->fb, JPEG_FMT_RGB5A1, f->stride, x0, y0, &h); break;
        default: convertMcuFast(y, cb, cr, f->fb, JPEG_FMT_RGBA4, f->stride, x0, y0, &h); break;
    }
    u32a *d = (u32a *)s->y;
    for(int b = 0; b < 4; b += 2)
    {
        const u32a *l = (const u32a *)y[b], *r = (const u32a *)y[b + 1];
        for(int i = 0; i < 8; i++, l += 4, r += 4, d += 4)
        {
            d[0] = bytes4(l[0], l[1]) ^ 0x80808080u;
            d[1] = bytes4(l[2], l[3]) ^ 0x80808080u;
            d[2] = bytes4(r[0], r[1]) ^ 0x80808080u;
            d[3] = bytes4(r[2], r[3]) ^ 0x80808080u;
        }
    }
    d = (u32a *)s->uv;
    const u32a *u = (const u32a *)cb, *v = (const u32a *)cr;
    for(int i = 0; i < 8; i++, u += 4, v += 4, d += 4) // pure blue and red reach +128
    {
        d[0] = bytes4(ssat8x2(u[0]), ssat8x2(u[1])) ^ 0x80808080u;
        d[1] = bytes4(ssat8x2(u[2]), ssat8x2(u[3])) ^ 0x80808080u;
        d[2] = bytes4(ssat8x2(v[0]), ssat8x2(v[1])) ^ 0x80808080u;
        d[3] = bytes4(ssat8x2(v[2]), ssat8x2(v[3])) ^ 0x80808080u;
    }
}

// Transforms the residual against the prediction in `cur`, adds what is left of it after the
// quantization, stores the coefficients. Returns MbInfo.nz.
static uint32_t codeResidual(Enc *e, const Source *s, uint8_t *dy, uint8_t *du, uint8_t *dv, uint8_t **out)
{
    int16_t c[24][16] __attribute__((aligned(4))), dc[16], y2[16];
    uint32_t w = e->width, cw = w / 2, nz = 0;
    uint8_t *start = *out, *o;
    uint8_t eob[24];
    uint32_t full[16]; // mask of the AC coefficients

    for(int b = 0; b < 16; b++)
    {
        uint32_t x = (b & 3) * 4, y = (b >> 2) * 4;
        const uint8_t *src = s->y + y * 16 + x, *pred = dy + y * w + x;
        int sum;
        // No coefficient is larger than 0.86 x the sum of absolute differences
        full[b] = 0;
        if(sad4(src, pred, w, &sum) >= e->qy1.sadMin)
        {
            fdct4(src, pred, w, c[b]);
            full[b] = acMask(c[b], &e->qy1);
        }
        dc[b] = (int16_t)((sum + 1) >> 1); // exactly fdct4's
    }
    o = start;
    walsh(dc, y2);
    if(quantBlock(y2, &e->qy2, acMask(y2, &e->qy2) | !dcZero(y2[0], &e->qy2), 0, &o) > 0)
        nz = 1u << 24;
    for(int b = 0; b < 16; b++)
    {
        if(full[b])
            eob[b] = (uint8_t)quantBlock(c[b], &e->qy1, full[b], 1, &o);
        else
            eob[b] = *o++ = 1;
        nz |= (eob[b] > 1 ? 1u : 0u) << b;
    }
    for(int b = 16; b < 24; b++)
    {
        uint32_t x = (b & 1) * 4, y = ((b >> 1) & 1) * 4;
        bool v = b >= 20;
        const uint8_t *src = s->uv + y * 16 + x + (v ? 8 : 0), *pred = (v ? dv : du) + y * cw + x;
        int sum;
        uint32_t mask = 0;
        bool ac = sad4(src, pred, cw, &sum) >= e->quv.sadMin;
        if(ac)
        {
            fdct4(src, pred, cw, c[b]);
            mask = acMask(c[b], &e->quv);
        }
        mask |= !dcZero((sum + 1) >> 1, &e->quv);
        if(mask == 0)
        {
            eob[b] = *o++ = 0;
            continue;
        }
        if(!ac)
            memset(c[b], 0, sizeof(c[b]));
        c[b][0] = (int16_t)((sum + 1) >> 1);
        eob[b] = (uint8_t)quantBlock(c[b], &e->quv, mask, 0, &o);
        nz |= (eob[b] > 0 ? 1u : 0u) << b;
    }
    if(nz == 0)
        return 0;
    *out = o;

    if(nz & 1u << 24)
        inverseWalsh(y2, dc);
    else
        memset(dc, 0, sizeof(dc));
    for(int b = 0; b < 16; b++)
    {
        uint8_t *d = dy + (b >> 2) * 4 * w + (b & 3) * 4;
        if(eob[b] > 1)
        {
            c[b][0] = dc[b];
            idct4(c[b], d, w);
        }
        else
            addDc4(dc[b], d, w);
    }
    for(int b = 16; b < 24; b++)
    {
        uint8_t *d = (b >= 20 ? dv : du) + ((b >> 1) & 1) * 4 * cw + (b & 1) * 4;
        if(eob[b] > 1)
            idct4(c[b], d, cw);
        else if(eob[b] == 1)
            addDc4(c[b][0], d, cw);
    }
    return nz;
}

typedef struct Search {
    const uint8_t *src, *ref; // ref: this macroblock's place in the reference
    uint32_t stride, lambda;
    int minX, maxX, minY, maxY; // whole pixels
    Mv pred;                  // about what the vector is coded against
    uint32_t best;            // cost: SAD + lambda * bits
    int x, y;
} Search;

INLINE uint32_t mvBits(int d) // rough, d in quarter pixels
{
    d = d < 0 ? -d : d;
    return d == 0 ? 2 : 3 + 2 * (32 - (uint32_t)__builtin_clz((uint32_t)d));
}

static bool tryMv(Search *s, int x, int y, bool isPred)
{
    if(x < s->minX || x > s->maxX || y < s->minY || y > s->maxY)
        return false;
    uint32_t cost = s->lambda * (isPred ? 2 : 3 + mvBits(4 * x - s->pred.x) + mvBits(4 * y - s->pred.y));
    if(cost >= s->best)
        return false;
    cost += sad16(s->src, s->ref + y * (int)s->stride + x, s->stride, s->best - cost);
    if(cost >= s->best)
        return false;
    s->best = cost;
    s->x = x;
    s->y = y;
    return true;
}

// Returns the vector; *cost: about its SAD
static Mv searchMotion(Enc *e, const Source *src, uint32_t mx, uint32_t my, uint32_t firstRow, uint32_t *cost)
{
    uint32_t i = my * e->mbx + mx;
    Search s = { .src = src->y, .ref = e->ref + (my * e->width + mx) * 16, .stride = e->width, .lambda = e->lambda,
                 .minX = -(int)mx * 16, .maxX = (int)(e->mbx - 1 - mx) * 16, .minY = -(int)my * 16,
                 .maxY = (int)(e->mby - 1 - my) * 16, .best = ~0u };
    s.best = sad16(src->y, s.ref, s.stride, ~0u);
    // Nothing worth coding would remain
    if(s.best <= (uint32_t)e->qy1.ac * 16)
    {
        *cost = s.best;
        return (Mv){ 0, 0 };
    }

    Mv cand[5];
    uint32_t n = 0;
    const Mv zero = { 0, 0 };
    Mv left = mx > 0 ? e->mvs[i - 1] : zero, up = my > firstRow ? e->mvs[i - e->mbx] : e->mvsBefore[i];
    cand[n++] = left;
    cand[n++] = up;
    if(my > firstRow && mx + 1 < e->mbx)
        cand[n++] = e->mvs[i - e->mbx + 1];
    cand[n++] = e->mvsBefore[i];
    if(my + 1 < e->mby)
        cand[n++] = e->mvsBefore[i + e->mbx];
    s.pred = left.x | left.y ? left : up;
    for(uint32_t k = 0; k < n; k++)
    {
        int x = cand[k].x >> 2, y = cand[k].y >> 2;
        bool seen = (x | y) == 0;
        for(uint32_t j = 0; j < k && !seen; j++)
            seen = x == cand[j].x >> 2 && y == cand[j].y >> 2;
        if(!seen)
            tryMv(&s, x, y, k < 2);
    }

    uint32_t good = (uint32_t)e->qy1.ac * 20;
    if(s.best > good)
    {
        static const int8_t dirs[4][2] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };
        // As good as around here: only the last pixel
        uint32_t usual = mx > 0 ? (e->costs[i - 1] + e->costs[i]) / 2u : e->costs[i];
        int step = s.best > 256 * 10 && s.best > usual + usual / 2 ? 4 : 1, from = -1;
        for(int budget = 12; step > 0 && budget > 0; budget--)
        {
            int x = s.x, y = s.y, went = -1;
            for(int d = 0; d < 4; d++)
                if(d != from && tryMv(&s, x + dirs[d][0] * step, y + dirs[d][1] * step, false))
                    went = d;
            if(went >= 0)
                from = went ^ 2; // that point is known
            else
            {
                step >>= 1;
                from = -1;
            }
        }
    }

    // Half pixels
    Mv mv = { (int16_t)(s.x * 4), (int16_t)(s.y * 4) };
    if(s.best > good)
    {
        const uint8_t *r = s.ref + s.y * (int)s.stride + s.x;
        uint32_t extra = s.lambda * 4, hx = ~0u, hy = ~0u, v;
        int dx = 0, dy = 0;
        uint32_t limit = s.best > extra ? s.best - extra : 0;
        if(s.x < s.maxX && (v = sad16Half(src->y, r, s.stride, 1, limit)) < limit)
            hx = v, dx = 2;
        if(!dx && s.x > s.minX && (v = sad16Half(src->y, r - 1, s.stride, 1, limit)) < limit)
            hx = v, dx = -2;
        if(s.y < s.maxY && (v = sad16Half(src->y, r, s.stride, s.stride, limit)) < limit)
            hy = v, dy = 2;
        if(!dy && s.y > s.minY && (v = sad16Half(src->y, r - s.stride, s.stride, s.stride, limit)) < limit)
            hy = v, dy = -2;
        if(dx && dy) // both: the diagonal one is usually better still, if they are alike
        {
            uint32_t lo = hx < hy ? hx : hy, hi = hx < hy ? hy : hx;
            if(hi - lo > lo / 8)
            {
                if(hx < hy)
                    dy = 0;
                else
                    dx = 0;
            }
            s.best = lo;
        }
        else if(dx || dy)
            s.best = dx ? hx : hy;
        mv.x = (int16_t)(mv.x + dx);
        mv.y = (int16_t)(mv.y + dy);
    }
    *cost = s.best;
    return mv;
}

// Mean absolute deviation x 256: about the SAD of a good intra prediction
static uint32_t activity(const uint8_t *y)
{
    const u32a *w = (const u32a *)y;
    uint32_t sum = 0, dev = 0;
    for(int i = 0; i < 64; i++)
        sum = usada8(w[i], 0, sum);
    uint32_t mean = (sum >> 8) * 0x01010101u;
    for(int i = 0; i < 64; i++)
        dev = usada8(w[i], mean, dev);
    return dev;
}

static void bandJob(void *arg, uint32_t job)
{
    Enc *e = arg;
    const CodecFrame *f = e->frame;
    uint32_t first = e->mby * job / e->bands, last = e->mby * (job + 1) / e->bands;
    uint32_t w = e->width, cw = w / 2, luma = w * e->height;
    uint8_t *out = e->coefs + first * e->mbx * COEF_BYTES;
    uint32_t hashes[MAX_MBX];
    Source src;

    for(uint32_t my = first; my < last; my++)
    {
        vp8JpegMcuHashes(f->fb + my * 16 * f->stride, f->format, f->stride, e->width, 16, hashes);
        for(uint32_t mx = 0; mx < e->mbx; mx++)
        {
            uint32_t i = my * e->mbx + mx;
            uint32_t yOff = (my * w + mx) * 16, cOff = luma + (my * cw + mx) * 8;
            uint8_t *dy = e->cur + yOff, *du = e->cur + cOff, *dv = du + luma / 4;
            MbInfo *mb = &e->mb[i];
            mb->nz = 0;
            mb->intra = 0;
            e->mvs[i] = (Mv){ 0, 0 };
            bool same = !e->key && hashes[mx] == e->hash[i];
            e->hash[i] = hashes[mx];
            if(same)
            {
                predLuma(dy, e->ref + yOff, w, 0, 0);
                predChroma(du, e->ref + cOff, cw, 0, 0);
                predChroma(dv, e->ref + cOff + luma / 4, cw, 0, 0);
                continue;
            }

            loadSource(&src, f, mx * 16, my * 16);
            bool intra = e->key;
            if(!intra)
            {
                uint32_t cost;
                Mv mv = searchMotion(e, &src, mx, my, first, &cost);
                e->costs[i] = (uint16_t)(cost > 65535 ? 65535 : cost);
                if(cost > 256 * 5 && activity(src.y) + 8 * e->lambda + 256 < cost)
                    intra = true;
                else
                {
                    e->mvs[i] = mv;
                    predLuma(dy, e->ref + yOff + (mv.y >> 2) * (int)w + (mv.x >> 2), w, mv.x & 2, mv.y & 2);
                    const uint8_t *rc = e->ref + cOff + (mv.y >> 3) * (int)cw + (mv.x >> 3);
                    predChroma(du, rc, cw, mv.x & 7, mv.y & 7);
                    predChroma(dv, rc + luma / 4, cw, mv.x & 7, mv.y & 7);
                }
            }
            if(intra)
            {
                bool above = my > first, left = mx > 0;
                // Without the row above (another core's): only modes that do not read it. At the
                // image's top DC does not either.
                static const uint8_t all[4] = { PRED_DC, PRED_V, PRED_H, PRED_TM };
                uint32_t bestY = ~0u, bestC = ~0u;
                int yMode = PRED_H, uvMode = PRED_H, lastY = -1, lastC = -1;
                for(int k = 0; k < 4; k++)
                {
                    int m = all[k];
                    if((m == PRED_DC && !above && my != 0) || (m == PRED_V && !above) || (m == PRED_TM && !(above && left)))
                        continue;
                    predIntra(dy, w, 16, m, left, above);
                    uint32_t v = sadBlock(src.y, 16, dy, w, 16);
                    lastY = m;
                    if(v < bestY)
                        bestY = v, yMode = m;
                    predIntra(du, cw, 8, m, left, above);
                    predIntra(dv, cw, 8, m, left, above);
                    v = sadBlock(src.uv, 16, du, cw, 8) + sadBlock(src.uv + 8, 16, dv, cw, 8);
                    lastC = m;
                    if(v < bestC)
                        bestC = v, uvMode = m;
                }
                if(lastY != yMode)
                    predIntra(dy, w, 16, yMode, left, above);
                if(lastC != uvMode)
                {
                    predIntra(du, cw, 8, uvMode, left, above);
                    predIntra(dv, cw, 8, uvMode, left, above);
                }
                mb->intra = 1;
                mb->yMode = (uint8_t)yMode;
                mb->uvMode = (uint8_t)uvMode;
            }

            mb->coefs = (uint32_t)(out - e->coefs);
            // Room for the worst case (every coefficient 3 bytes) without running into the next
            // band's part. Enough unless nearly all coefficients of a band are huge (425 bytes per
            // macroblock with all coefficients below 128): then a prediction stays as it is.
            if((uint32_t)(out - e->coefs) + 25 + 1200 <= last * e->mbx * COEF_BYTES)
                mb->nz = codeResidual(e, &src, dy, du, dv, &out);
        }
    }
}

// ---------------------------------------------------------------------------
// Pass 2: tokens

static const uint8_t bands4[17] = { 0, 1, 2, 3, 6, 4, 5, 6, 6, 6, 6, 6, 6, 6, 6, 7, 0 };
static const uint8_t cat3[] = { 173, 148, 140 }, cat4[] = { 176, 155, 140, 135 }, cat5[] = { 180, 157, 141, 134, 130 };
static const uint8_t cat6[] = { 254, 254, 243, 230, 196, 177, 153, 140, 133, 130, 129 };

// One block; returns the coefficients behind it
static __attribute__((noinline)) const uint8_t *putBlock(Enc *e, Stats *st, Bool *bp, const uint8_t *c, uint32_t type,
                                                         uint32_t ctx)
{
    Bool b = *bp;
    int k = type == 0 ? 1 : 0, eob = *c++;
    uint32_t t = (type * 8 + bands4[k]) * 3 + ctx;
    const uint8_t *p = e->prob[t];
    if(eob <= k)
    {
        st->token[t][0]++;
        putBool(&b, 0, p[0]);
        *bp = b;
        return c;
    }
    putBool(&b, 1, p[0]);
    const uint8_t *bigs = c + eob - k, *end = bigs;
    for(;;)
    {
        int v = (int8_t)*c++;
        k++;
        if(v == 0)
        {
            st->token[t][1]++;
            putBool(&b, 0, p[1]);
            t = (type * 8 + bands4[k]) * 3;
            p = e->prob[t];
            st->noEob[t]++; // the next token has no end node
            continue;
        }
        if(v == -128)
        {
            const uint8_t *x = bigs; // the one with this position
            while((x[1] >> 4) != k - 1)
                x += 2;
            v = ((int)((uint32_t)(x[0] | x[1] << 8) << 20)) >> 20;
            end += 2;
        }
        uint32_t sign = (uint32_t)v >> 31;
        int a = v < 0 ? -v : v;
        putBool(&b, 1, p[1]);
        uint32_t next = (type * 8 + bands4[k]) * 3;
        if(a == 1)
        {
            st->token[t][2]++;
            putBool(&b, 0, p[2]);
            next += 1;
        }
        else
        {
            putBool(&b, 1, p[2]);
            next += 2;
            if(a <= 4)
            {
                st->token[t][a + 1]++;
                putBool(&b, 0, p[3]);
                if(a == 2)
                    putBool(&b, 0, p[4]);
                else
                {
                    putBool(&b, 1, p[4]);
                    putBool(&b, a == 4, p[5]);
                }
            }
            else
            {
                putBool(&b, 1, p[3]);
                if(a <= 10)
                {
                    putBool(&b, 0, p[6]);
                    if(a <= 6)
                    {
                        st->token[t][6]++;
                        putBool(&b, 0, p[7]);
                        putBool(&b, a == 6, 159);
                    }
                    else
                    {
                        st->token[t][7]++;
                        putBool(&b, 1, p[7]);
                        putBool(&b, (uint32_t)(a - 7) >> 1, 165);
                        putBool(&b, (uint32_t)(a - 7) & 1, 145);
                    }
                }
                else
                {
                    const uint8_t *cp;
                    int bits, rest;
                    putBool(&b, 1, p[6]);
                    if(a <= 34)
                    {
                        putBool(&b, 0, p[8]);
                        bool big = a > 18;
                        putBool(&b, big, p[9]);
                        cp = big ? cat4 : cat3;
                        bits = big ? 4 : 3;
                        rest = a - (big ? 19 : 11);
                        st->token[t][big ? 9 : 8]++;
                    }
                    else
                    {
                        putBool(&b, 1, p[8]);
                        bool big = a > 66;
                        putBool(&b, big, p[10]);
                        cp = big ? cat6 : cat5;
                        bits = big ? 11 : 5;
                        rest = a - (big ? 67 : 35);
                        st->token[t][big ? 11 : 10]++;
                    }
                    while(bits-- > 0)
                        putBool(&b, ((uint32_t)rest >> bits) & 1, *cp++);
                }
            }
        }
        putBool(&b, sign, 128);
        if(k == 16)
            break;
        t = next;
        p = e->prob[t];
        if(k == eob)
        {
            st->token[t][0]++;
            putBool(&b, 0, p[0]);
            break;
        }
        putBool(&b, 1, p[0]);
    }
    *bp = b;
    return end;
}

static void tokenJob(void *arg, uint32_t part)
{
    Enc *e = arg;
    Stats *st = &e->stats[part];
    Bool b;
    boolStart(&b, e->part[part]);
    const uint8_t *end = e->part[part] + e->partCap;
    e->partSize[part] = 0;
    for(uint32_t my = part; my < e->mby; my += e->parts)
        for(uint32_t mx = 0; mx < e->mbx; mx++)
        {
            uint32_t i = my * e->mbx + mx, nz = e->mb[i].nz;
            if(nz == 0)
                continue;
            if(end - b.p < 4096) // more than any macroblock takes
                return;
            uint32_t l = mx > 0 ? e->mb[i - 1].nz : 0, a = my > 0 ? e->mb[i - e->mbx].nz : 0;
            const uint8_t *c = e->coefs + e->mb[i].coefs;
            c = putBlock(e, st, &b, c, 1, ((l >> 24) & 1) + ((a >> 24) & 1));
            for(uint32_t k = 0; k < 16; k++)
            {
                uint32_t lc = k & 3 ? nz >> (k - 1) : l >> (k + 3), ac = k > 3 ? nz >> (k - 4) : a >> (k + 12);
                c = putBlock(e, st, &b, c, 0, (lc & 1) + (ac & 1));
            }
            for(uint32_t k = 16; k < 24; k++)
            {
                uint32_t lc = k & 1 ? nz >> (k - 1) : l >> (k + 1), ac = k & 2 ? nz >> (k - 2) : a >> (k + 2);
                c = putBlock(e, st, &b, c, 2, (lc & 1) + (ac & 1));
            }
        }
    e->partSize[part] = boolEnd(&b);
}

// ---------------------------------------------------------------------------
// First partition: header and modes

static const uint8_t defaultMvProb[2][19] = {
    { 162, 128, 225, 146, 172, 147, 214, 39, 156, 128, 129, 132, 75, 145, 178, 206, 239, 254, 254 },
    { 164, 128, 204, 170, 119, 235, 140, 230, 228, 128, 130, 130, 74, 148, 180, 203, 236, 254, 254 },
};
static const uint8_t mvUpdateProb[2][19] = {
    { 237, 246, 253, 253, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 250, 250, 252, 254, 254 },
    { 231, 243, 245, 253, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 251, 251, 254, 254, 254 },
};
static const uint8_t modeContexts[6][4] = {
    { 7, 1, 1, 143 }, { 14, 18, 14, 107 }, { 135, 64, 57, 68 }, { 60, 56, 128, 65 }, { 159, 134, 128, 34 }, { 234, 188, 128, 28 },
};

static uint32_t probOf(uint32_t zeros, uint32_t ones)
{
    uint32_t p = zeros + ones ? (zeros * 256 + (zeros + ones) / 2) / (zeros + ones) : 128;
    return p < 1 ? 1 : (p > 255 ? 255 : p);
}

// -log2(p / 256) in 1/256 bits
static void buildCosts(uint16_t *cost)
{
    cost[0] = 8 * 256 + 255;
    for(uint32_t p = 1; p <= 256; p++)
    {
        uint32_t n = 31 - (uint32_t)__builtin_clz(p), x = p << (15 - n), frac = 0;
        for(int i = 0; i < 8; i++) // binary logarithm by squaring
        {
            x = (x * x) >> 15;
            frac <<= 1;
            if(x >= 65536)
            {
                x >>= 1;
                frac |= 1;
            }
        }
        cost[p] = (uint16_t)(8 * 256 - (n * 256 + frac));
    }
}

static int32_t gain(const Enc *e, uint32_t zeros, uint32_t ones, uint32_t from, uint32_t to)
{
    return (int32_t)zeros * ((int32_t)e->cost[from] - e->cost[to]) +
           (int32_t)ones * ((int32_t)e->cost[256 - from] - e->cost[256 - to]);
}

// Adapts the coefficient probabilities to the last frame's statistics, and sends the changes
static void putCoefProbs(Enc *e, Bool *b)
{
    for(uint32_t t = 0; t < 4 * 8 * 3; t++)
    {
        uint32_t c[12], total = 0, noEob = 0;
        for(uint32_t k = 0; k < 12; k++)
            c[k] = 0;
        if(e->haveStats)
            for(uint32_t j = 0; j < MAX_PARTS; j++)
            {
                for(uint32_t k = 0; k < 12; k++)
                    c[k] += e->stats[j].token[t][k];
                noEob += e->stats[j].noEob[t];
            }
        for(uint32_t k = 0; k < 12; k++)
            total += c[k];
        uint32_t n[11][2];
        if(total != 0)
        {
            uint32_t low = c[3] + c[4] + c[5], c12 = c[6] + c[7], c34 = c[8] + c[9], c56 = c[10] + c[11];
            uint32_t high = c12 + c34 + c56, some = total - c[0];
            n[0][0] = c[0];              n[0][1] = some > noEob ? some - noEob : 0;
            n[1][0] = c[1];              n[1][1] = some - c[1];
            n[2][0] = c[2];              n[2][1] = low + high;
            n[3][0] = low;               n[3][1] = high;
            n[4][0] = c[3];              n[4][1] = c[4] + c[5];
            n[5][0] = c[4];              n[5][1] = c[5];
            n[6][0] = c12;               n[6][1] = c34 + c56;
            n[7][0] = c[6];              n[7][1] = c[7];
            n[8][0] = c34;               n[8][1] = c56;
            n[9][0] = c[8];              n[9][1] = c[9];
            n[10][0] = c[10];            n[10][1] = c[11];
        }
        for(uint32_t k = 0; k < 11; k++)
        {
            uint32_t up = vp8CoefUpdateProbs[t][k], old = e->prob[t][k], now = old;
            if(total != 0 && n[k][0] + n[k][1] != 0)
            {
                now = probOf(n[k][0], n[k][1]);
                int32_t price = 8 * 256 + (int32_t)e->cost[256 - up] - e->cost[up];
                if(now == old || gain(e, n[k][0], n[k][1], old, now) <= price)
                    now = old;
            }
            putBool(b, now != old, up);
            if(now != old)
            {
                putLiteral(b, now, 8);
                e->prob[t][k] = (uint8_t)now;
            }
        }
    }
}

// One component of a vector difference: writes it (b), or counts its bools (cnt)
static void putMvComponent(Bool *b, int v, const uint8_t *p, uint16_t (*cnt)[2])
{
#define MVBOOL(bit, i) do { uint32_t bit_ = (bit); putBool(b, bit_, p[i]); cnt[i][bit_]++; } while(0)
    uint32_t x = (uint32_t)(v < 0 ? -v : v);
    if(x < 8)
    {
        MVBOOL(0, 0);
        MVBOOL(x >> 2, 2);
        uint32_t hi = x >> 2, mid = (x >> 1) & 1;
        MVBOOL(mid, 3 + 3 * hi);
        MVBOOL(x & 1, 4 + 3 * hi + mid);
        if(x == 0)
            return;
    }
    else
    {
        MVBOOL(1, 0);
        for(uint32_t i = 0; i < 3; i++)
            MVBOOL((x >> i) & 1, 9 + i);
        for(uint32_t i = 9; i > 3; i--)
            MVBOOL((x >> i) & 1, 9 + i);
        if(x & 0xFFF0)
            MVBOOL((x >> 3) & 1, 9 + 3);
    }
    MVBOOL(v < 0, 1);
#undef MVBOOL
}

static void putMvProbs(Enc *e, Bool *b)
{
    for(uint32_t c = 0; c < 2; c++)
        for(uint32_t i = 0; i < 19; i++)
        {
            uint32_t n0 = e->mvCount[c][i][0], n1 = e->mvCount[c][i][1], old = e->mvProb[c][i], up = mvUpdateProb[c][i];
            uint32_t x = probOf(n0, n1) >> 1, now = x ? x << 1 : 1;
            bool change = n0 + n1 != 0 && now != old &&
                          gain(e, n0, n1, old, now) > 7 * 256 + (int32_t)e->cost[256 - up] - e->cost[up];
            putBool(b, change, up);
            if(change)
            {
                putLiteral(b, x, 7);
                e->mvProb[c][i] = (uint8_t)now;
            }
            e->mvCount[c][i][0] = (uint16_t)(n0 / 2); // older frames count less
            e->mvCount[c][i][1] = (uint16_t)(n1 / 2);
        }
}

INLINE bool mvSame(Mv a, Mv b) { return a.x == b.x && a.y == b.y; }

INLINE Mv clampMv(Mv v, int minX, int maxX, int minY, int maxY)
{
    v.x = (int16_t)(v.x < minX ? minX : (v.x > maxX ? maxX : v.x));
    v.y = (int16_t)(v.y < minY ? minY : (v.y > maxY ? maxY : v.y));
    return v;
}

static void putInterMode(Enc *e, Bool *b, uint32_t mx, uint32_t my)
{
    uint32_t i = my * e->mbx + mx;
    Mv mv = e->mvs[i], near[4] = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } };
    uint32_t cnt[4] = { 0, 0, 0, 0 }, n = 0;
    // The format's list of neighbouring vectors: above, left, above left
    const int32_t at[3] = { my > 0 ? (int32_t)(i - e->mbx) : -1, mx > 0 ? (int32_t)i - 1 : -1,
                            mx > 0 && my > 0 ? (int32_t)(i - e->mbx) - 1 : -1 };
    for(uint32_t k = 0; k < 3; k++)
    {
        if(at[k] < 0 || e->mb[at[k]].intra)
            continue;
        uint32_t weight = k < 2 ? 2 : 1;
        Mv v = e->mvs[at[k]];
        if((v.x | v.y) == 0)
            cnt[0] += weight;
        else
        {
            if(n == 0 || !mvSame(v, near[n]))
                near[++n] = v;
            cnt[n] += weight;
        }
    }
    if(cnt[3] && mvSame(near[3], near[1]))
        cnt[1]++;
    cnt[3] = 0; // no split vectors
    if(cnt[2] > cnt[1])
    {
        uint32_t c = cnt[1];
        cnt[1] = cnt[2];
        cnt[2] = c;
        Mv v = near[1];
        near[1] = near[2];
        near[2] = v;
    }
    if(cnt[1] >= cnt[0])
        near[0] = near[1];
    int minX = -(int)(mx * 64 + 64), maxX = (int)((e->mbx - 1 - mx) * 64 + 64);
    int minY = -(int)(my * 64 + 64), maxY = (int)((e->mby - 1 - my) * 64 + 64);
    Mv best = clampMv(near[0], minX, maxX, minY, maxY);

    const uint32_t p0 = modeContexts[cnt[0]][0], p1 = modeContexts[cnt[1]][1], p2 = modeContexts[cnt[2]][2], p3 = modeContexts[cnt[3]][3];
    if((mv.x | mv.y) == 0)
    {
        putBool(b, 0, p0);
        return;
    }
    putBool(b, 1, p0);
    if(mvSame(mv, clampMv(near[1], minX, maxX, minY, maxY)))
    {
        putBool(b, 0, p1);
        return;
    }
    putBool(b, 1, p1);
    if(mvSame(mv, clampMv(near[2], minX, maxX, minY, maxY)))
    {
        putBool(b, 0, p2);
        return;
    }
    putBool(b, 1, p2);
    putBool(b, 0, p3); // new vector
    putMvComponent(b, mv.y - best.y, e->mvProb[0], e->mvCount[0]);
    putMvComponent(b, mv.x - best.x, e->mvProb[1], e->mvCount[1]);
}

static void putUvMode(Bool *b, uint32_t m, const uint8_t *p)
{
    putBool(b, m != PRED_DC, p[0]);
    if(m != PRED_DC)
    {
        putBool(b, m != PRED_V, p[1]);
        if(m != PRED_V)
            putBool(b, m == PRED_TM, p[2]);
    }
}

static uint32_t putFirstPartition(Enc *e, uint8_t *out)
{
    static const uint8_t uvKey[3] = { 142, 114, 183 }, uvInter[3] = { 162, 101, 204 };
    Bool b;
    boolStart(&b, out);
    if(e->key)
        putLiteral(&b, 0, 2);      // color space, clamping needed
    putLiteral(&b, 0, 1);          // no segments
    putLiteral(&b, 0, 1 + 6 + 3);  // no loop filter
    putLiteral(&b, 0, 1);          // no loop filter deltas
    putLiteral(&b, (uint32_t)__builtin_ctz(e->parts), 2);
    putLiteral(&b, e->qindex, 7);
    putLiteral(&b, 0, 5);          // no quantizer deltas
    if(!e->key)
        putLiteral(&b, 0, 2 + 2 + 2 + 2); // golden and altref frames stay, no sign bias
    putLiteral(&b, 1, 1);          // the probabilities stay
    if(!e->key)
        putLiteral(&b, 1, 1);      // this is the next reference
    putCoefProbs(e, &b);

    uint32_t n = e->mbx * e->mby, skipped = 0, intras = 0;
    for(uint32_t i = 0; i < n; i++)
    {
        skipped += e->mb[i].nz == 0;
        intras += e->mb[i].intra;
    }
    uint32_t skipProb = probOf(n - skipped, skipped), interProb = probOf(intras, n - intras);
    putLiteral(&b, 1, 1);
    putLiteral(&b, skipProb, 8);
    if(!e->key)
    {
        putLiteral(&b, interProb, 8);
        putLiteral(&b, 255, 8);    // always the last frame
        putLiteral(&b, 128, 8);
        putLiteral(&b, 0, 2);      // default intra mode probabilities
        putMvProbs(e, &b);
    }
    for(uint32_t my = 0, i = 0; my < e->mby; my++)
        for(uint32_t mx = 0; mx < e->mbx; mx++, i++)
        {
            const MbInfo *mb = &e->mb[i];
            if(b.p - out > MODE_BYTES - 128) // does not happen: 20 bytes per macroblock
                return 0;
            putBool(&b, mb->nz == 0, skipProb);
            uint32_t m = mb->yMode;
            if(e->key)
            {
                putBool(&b, 1, 145); // not 4x4
                putBool(&b, m >= PRED_H, 156);
                if(m < PRED_H)
                    putBool(&b, m == PRED_V, 163);
                else
                    putBool(&b, m == PRED_TM, 128);
                putUvMode(&b, mb->uvMode, uvKey);
                continue;
            }
            putBool(&b, !mb->intra, interProb);
            if(mb->intra)
            {
                putBool(&b, m != PRED_DC, 112);
                if(m != PRED_DC)
                {
                    putBool(&b, m == PRED_TM, 86);
                    if(m == PRED_TM)
                        putBool(&b, 0, 37); // not 4x4
                    else
                        putBool(&b, m == PRED_H, 140);
                }
                putUvMode(&b, mb->uvMode, uvInter);
            }
            else
            {
                putBool(&b, 0, 255);
                putInterMode(e, &b, mx, my);
            }
        }
    return boolEnd(&b);
}

// ---------------------------------------------------------------------------

#define ALIGN32(n) (((n) + 31) & ~(size_t)31)

static size_t vp8WorkSize(uint32_t w, uint32_t h, uint32_t cores)
{
    (void)cores;
    if((w & 15) || (h & 15) || w == 0 || h == 0 || w / 16 > MAX_MBX || h / 16 > MAX_MBY)
        return 0;
    // + a cache line to align
    return 32 + ALIGN32(sizeof(Enc)) + 2 * ALIGN32(w * h * 3 / 2) + w / 16 * (h / 16) * COEF_BYTES;
}

static Enc *encOf(void *work) { return (Enc *)ALIGN32((uintptr_t)work); }

static bool vp8Init(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    size_t need = vp8WorkSize(w, h, env->cores);
    if(need == 0 || size < need)
        return false;
    Enc *e = encOf(work);
    memset(e, 0, sizeof(*e));
    e->width = w;
    e->height = h;
    e->mbx = w / 16;
    e->mby = h / 16;
    e->env = *env;
    e->cores = env->cores < 1 ? 1 : (env->cores > 3 ? 3 : env->cores);
    e->bands = e->cores == 1 ? 1 : 2 * e->cores;
    e->parts = e->cores == 1 ? 1 : (e->cores == 2 ? 2 : 4);
    e->image[0] = (uint8_t *)e + ALIGN32(sizeof(Enc));
    e->image[1] = e->image[0] + ALIGN32(w * h * 3 / 2);
    e->coefs = e->image[1] + ALIGN32(w * h * 3 / 2);
    e->cur = e->image[0];
    e->ref = e->image[1];
    e->mvs = e->mvStore[0];
    e->mvsBefore = e->mvStore[1];
    e->needKey = true;
    buildCosts(e->cost);
    return true;
}

static void runJobs(Enc *e, void (*job)(void *, uint32_t), uint32_t n)
{
    if(n == 1)
        job(e, 0);
    else
        e->env.run(e->env.user, job, e, n);
}

static size_t vp8Encode(void *work, const CodecFrame *f, int quality, bool key, uint8_t *out, size_t cap)
{
    Enc *e = encOf(work);
    if(f->width != e->width || f->height != e->height || f->format > JPEG_FMT_RGBA4 || cap < 0x8000)
    {
        e->needKey = true;
        return 0;
    }
    if(quality != e->quality)
    {
        if(quality > e->quality)
            memset(e->hash, 0, sizeof(e->hash)); // unchanged blocks get the better quality, too
        setQuality(e, quality);
    }
    e->frame = f;
    e->key = key || e->needKey;
    e->needKey = true; // until this frame is complete
    if(e->key)
    {
        memcpy(e->prob, vp8DefaultCoefProbs, sizeof(e->prob));
        memcpy(e->mvProb, defaultMvProb, sizeof(e->mvProb));
        memset(e->mvsBefore, 0, sizeof(e->mvStore[0]));
    }

    runJobs(e, bandJob, e->bands);

    uint32_t head = e->key ? 10 : 3;
    uint32_t first = putFirstPartition(e, out + head);
    if(first == 0)
        return 0;
    if(e->haveStats)
        for(uint32_t j = 0; j < MAX_PARTS; j++) // older frames count less
        {
            uint16_t *s = (uint16_t *)&e->stats[j];
            for(uint32_t i = 0; i < sizeof(Stats) / 2; i++)
                s[i] >>= 1;
        }
    e->partCap = (uint32_t)((cap - MODE_BYTES) / e->parts) & ~3u;
    for(uint32_t i = 0; i < e->parts; i++)
        e->part[i] = out + MODE_BYTES + i * e->partCap;
    runJobs(e, tokenJob, e->parts);
    e->haveStats = true;

    uint8_t *p = out + head + first;
    for(uint32_t i = 0; i < e->parts; i++)
    {
        if(e->partSize[i] == 0)
            return 0; // no room
        if(i + 1 < e->parts)
        {
            *p++ = (uint8_t)e->partSize[i];
            *p++ = (uint8_t)(e->partSize[i] >> 8);
            *p++ = (uint8_t)(e->partSize[i] >> 16);
        }
    }
    for(uint32_t i = 0; i < e->parts; i++)
    {
        memmove(p, e->part[i], e->partSize[i]);
        p += e->partSize[i];
    }

    uint32_t tag = first << 5 | 1u << 4 | 2u << 1 | (e->key ? 0u : 1u); // shown, version 2
    out[0] = (uint8_t)tag;
    out[1] = (uint8_t)(tag >> 8);
    out[2] = (uint8_t)(tag >> 16);
    if(e->key)
    {
        out[3] = 0x9D;
        out[4] = 0x01;
        out[5] = 0x2A;
        out[6] = (uint8_t)e->width;
        out[7] = (uint8_t)(e->width >> 8);
        out[8] = (uint8_t)e->height;
        out[9] = (uint8_t)(e->height >> 8);
    }

    uint8_t *img = e->ref;
    e->ref = e->cur;
    e->cur = img;
    Mv *m = e->mvsBefore;
    e->mvsBefore = e->mvs;
    e->mvs = m;
    e->needKey = false;
    return (size_t)(p - out);
}

const Codec codecVp8 = { "vp8", vp8WorkSize, vp8Init, vp8Encode };
