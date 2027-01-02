/*
*   Telescope3DS codec comparison: MPEG-1 video (ISO/IEC 11172-2), I and P pictures only.
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

// Stream: sequence header (own quantizer matrices) + GOP header + I picture for a key frame, P
// pictures otherwise; one packet = one picture. Half-pel vectors. Each job of env->run encodes
// some macroblock rows as one slice, predicting only from the previous picture, so the
// result does not depend on the order of the jobs. Values are full range (as in JPEG), which
// MPEG-1 cannot signal: the viewer has to convert accordingly.
// A decoder that waits for the next start code to end a picture (JSMpeg, pl_mpeg) needs one
// appended by the viewer (e.g. 00 00 01 00), else it shows every picture one packet late.
//
// pl_mpeg and JSMpeg have an approximate inverse DCT (and pl_mpeg rounds negative coefficients down
// instead of towards 0): their errors add up between key frames (pl_mpeg: 2.3 levels rms after 150
// pictures of a race). With the DCT of idctAdd and that rounding fixed they match exactly.
//
// Memory: the previous picture, the one being built, and ~20 bytes per macroblock.
//
// Speed (ARM11): unchanged macroblocks are found by hash and cost no conversion, and no copy
// either once both pictures hold them; searches use USADA8 on every other row, starting from
// the neighbors' vectors; blocks with a small difference skip DCT, quantization and IDCT; the
// IDCT skips empty rows.

#include <string.h>

// The color conversion, DCT and block hashes of the JPEG encoder
#define jpegInit          mpeg1JpegInit
#define jpegInitChroma    mpeg1JpegInitChroma
#define jpegBytesPerPixel mpeg1JpegBytesPerPixel
#define jpegMcuHashes     mpeg1JpegMcuHashes
#define jpegEncode        mpeg1JpegEncode
#include "../source/jpeg.c"
#include "codec.h"

#define MAX_MBS     (15 * 25)
#define MAX_JOBS    9
#define MB_MAX_SIZE 1500  // bytes: 6 blocks of 64 coefficients, all escapes

// Tuning (see tests/codecs/evaluate.py)
#ifndef ZERO_SAD
#define ZERO_SAD    10    // an 8x8 block whose SAD is below this x quantizer step is not coded
#endif
#ifndef ZERO_SAD_C
#define ZERO_SAD_C  18    // the same for the color blocks
#endif
#ifndef INTER_SLOPE
#define INTER_SLOPE 3     // matrices: 8 for the lowest frequency, + this for the highest
#endif
#ifndef INTRA_SLOPE
#define INTRA_SLOPE 14
#endif
#ifndef LAMBDA
#define LAMBDA      12    // eighths of a SAD unit per vector bit and quantizer step
#endif
#ifndef INTRA_BIAS
#define INTRA_BIAS  0     // intra must win by this (SAD of a macroblock)
#endif
#ifndef INTRA_ROUND
#define INTRA_ROUND 26000 // of 65536: quantizer rounding, 32768 = to nearest
#endif
#ifndef INTER_ROUND
#define INTER_ROUND 1000  // 0 = to zero (levels are reconstructed half a step higher)
#endif
#ifndef DENSE_SAD
#define DENSE_SAD   32u   // above this x quantizer step a block is expected to have many coefficients
#endif
#ifndef COARSE_SAD
#define COARSE_SAD  2000  // predicted vectors worse than this (per macroblock): search a grid
#endif
#ifndef GOOD_SAD
#define GOOD_SAD    30    // a vector better than this x quantizer step: stop searching
#endif
#ifndef HALF_SKIP
#define HALF_SKIP   7     // a half-pel this many eighths as bad as the whole one: do not try the opposite one
#endif
#define REFRESH     100   // a macroblock is coded as intra after this many differences (the standard: 132)

// ---------------------------------------------------------------------------
// ARMv6 helpers that jpeg.c does not have (C emulation elsewhere)

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
static inline uint32_t usada8(uint32_t a, uint32_t b, uint32_t c) { return __usada8(a, b, c); }
static inline uint32_t usat16_8(uint32_t a) { return (uint32_t)__usat16((int16x2_t)a, 8); }
static inline uint32_t uxtab16(uint32_t a, uint32_t b) { return (uint32_t)__uxtab16((int16x2_t)a, b); }
static inline uint32_t uqadd8(uint32_t a, uint32_t b) { return __uqadd8(a, b); }
static inline uint32_t uqsub8(uint32_t a, uint32_t b) { return __uqsub8(a, b); }
static inline uint32_t bswap(uint32_t a) { return __rev(a); }
static inline uint32_t uqsub16(uint32_t a, uint32_t b) { return (uint32_t)__uqsub16((uint16x2_t)a, (uint16x2_t)b); }
static inline int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return __smlabt((int32_t)a, (int32_t)b, c); }
static inline int32_t smlsd(uint32_t a, uint32_t b, int32_t c) { return __smlsd((int16x2_t)a, (int16x2_t)b, c); }
static inline int32_t smuad(uint32_t a, uint32_t b) { return __smuad((int16x2_t)a, (int16x2_t)b); }
static inline int32_t smusd(uint32_t a, uint32_t b) { return __smusd((int16x2_t)a, (int16x2_t)b); }
#define KEEP(x) __asm__("" : "+r"(x)) // in a register, not rebuilt from a constant every time
#else
static inline uint32_t usada8(uint32_t a, uint32_t b, uint32_t c)
{
    for(int i = 0; i < 32; i += 8)
    {
        int d = (int)((a >> i) & 0xFF) - (int)((b >> i) & 0xFF);
        c += (uint32_t)(d < 0 ? -d : d);
    }
    return c;
}
static inline uint32_t clip8(int32_t a) { return a < 0 ? 0 : (a > 255 ? 255 : (uint32_t)a); }
static inline uint32_t usat16_8(uint32_t a) { return clip8((int16_t)a) | clip8((int16_t)(a >> 16)) << 16; }
static inline uint32_t uxtab16(uint32_t a, uint32_t b) { return sadd16(a, uxtb16(b)); }
static inline uint32_t uqadd8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
        r |= clip8((int32_t)((a >> i & 0xFF) + (b >> i & 0xFF))) << i;
    return r;
}
static inline uint32_t uqsub8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
        r |= clip8((int32_t)(a >> i & 0xFF) - (int32_t)(b >> i & 0xFF)) << i;
    return r;
}
static inline uint32_t bswap(uint32_t a) { return __builtin_bswap32(a); }
static inline uint32_t uqsub16(uint32_t a, uint32_t b)
{
    uint32_t l = (a & 0xFFFF) > (b & 0xFFFF) ? (a & 0xFFFF) - (b & 0xFFFF) : 0, h = a >> 16 > b >> 16 ? (a >> 16) - (b >> 16) : 0;
    return l | h << 16;
}
static inline int32_t smlabt(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * hi16(b) + c; }
static inline int32_t smlsd(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * lo16(b) - hi16(a) * hi16(b) + c; }
static inline int32_t smuad(uint32_t a, uint32_t b) { return lo16(a) * lo16(b) + hi16(a) * hi16(b); }
static inline int32_t smusd(uint32_t a, uint32_t b) { return lo16(a) * lo16(b) - hi16(a) * hi16(b); }
#define KEEP(x) (void)0
#endif

// One LDR/STR (the ARM11 allows unaligned ones, devkitARM's default; a packed struct becomes 4 LDRB)
static inline uint32_t load32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline void storeUnaligned(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static inline uint32_t aligned32(const uint8_t *p) { return *(const u32a *)p; }
typedef uint16_t __attribute__((may_alias)) uint16a;
static inline void store16(uint8_t *p, uint32_t v) { *(uint16a *)p = (uint16_t)v; }
static inline void store32(uint8_t *p, uint32_t v) { *(u32a *)p = v; }

// Averages of 4 bytes, rounded up (UHADD8 rounds down)
static inline uint32_t avg4(uint32_t a, uint32_t b) { return ~uhadd8(~a, ~b); }

// ---------------------------------------------------------------------------
// Variable length codes (annex B), as size << 8 | code; DC sizes as size << 12 | code

static const uint8_t acMax[32] = {
    40, 18, 5, 4, 3, 3, 3, 2, 2, 2, 2, 2,
    2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1,
};
static const uint8_t acFirst[32] = {
    0, 40, 58, 63, 67, 70, 73, 76, 78, 80, 82, 84,
    86, 88, 90, 92, 94, 96, 97, 98, 99, 100, 101, 102,
    103, 104, 105, 106, 107, 108, 109, 110,
};
static const uint16_t acCode[111] = {
    0x0203, 0x0404, 0x0505, 0x0706, 0x0826, 0x0821, 0x0A0A, 0x0C1D, 0x0C18, 0x0C13, 0x0C10, 0x0D1A,
    0x0D19, 0x0D18, 0x0D17, 0x0E1F, 0x0E1E, 0x0E1D, 0x0E1C, 0x0E1B, 0x0E1A, 0x0E19, 0x0E18, 0x0E17,
    0x0E16, 0x0E15, 0x0E14, 0x0E13, 0x0E12, 0x0E11, 0x0E10, 0x0F18, 0x0F17, 0x0F16, 0x0F15, 0x0F14,
    0x0F13, 0x0F12, 0x0F11, 0x0F10, 0x0303, 0x0606, 0x0825, 0x0A0C, 0x0C1B, 0x0D16, 0x0D15, 0x0F1F,
    0x0F1E, 0x0F1D, 0x0F1C, 0x0F1B, 0x0F1A, 0x0F19, 0x1013, 0x1012, 0x1011, 0x1010, 0x0405, 0x0704,
    0x0A0B, 0x0C14, 0x0D14, 0x0507, 0x0824, 0x0C1C, 0x0D13, 0x0506, 0x0A0F, 0x0C12, 0x0607, 0x0A09,
    0x0D12, 0x0605, 0x0C1E, 0x1014, 0x0604, 0x0C15, 0x0707, 0x0C11, 0x0705, 0x0D11, 0x0827, 0x0D10,
    0x0823, 0x101A, 0x0822, 0x1019, 0x0820, 0x1018, 0x0A0E, 0x1017, 0x0A0D, 0x1016, 0x0A08, 0x1015,
    0x0C1F, 0x0C1A, 0x0C19, 0x0C17, 0x0C16, 0x0D1F, 0x0D1E, 0x0D1D, 0x0D1C, 0x0D1B, 0x101F, 0x101E,
    0x101D, 0x101C, 0x101B,
};
static const uint16_t incrCode[33] = {
    0x0101, 0x0303, 0x0302, 0x0403, 0x0402, 0x0503, 0x0502, 0x0707, 0x0706, 0x080B, 0x080A, 0x0809,
    0x0808, 0x0807, 0x0806, 0x0A17, 0x0A16, 0x0A15, 0x0A14, 0x0A13, 0x0A12, 0x0B23, 0x0B22, 0x0B21,
    0x0B20, 0x0B1F, 0x0B1E, 0x0B1D, 0x0B1C, 0x0B1B, 0x0B1A, 0x0B19, 0x0B18,
};
static const uint16_t cbpCode[64] = {
    0x0901, 0x050B, 0x0509, 0x060D, 0x040D, 0x0717, 0x0713, 0x081F, 0x040C, 0x0716, 0x0712, 0x081E,
    0x0513, 0x081B, 0x0817, 0x0813, 0x040B, 0x0715, 0x0711, 0x081D, 0x0511, 0x0819, 0x0815, 0x0811,
    0x060F, 0x080F, 0x080D, 0x0903, 0x050F, 0x080B, 0x0807, 0x0907, 0x040A, 0x0714, 0x0710, 0x081C,
    0x060E, 0x080E, 0x080C, 0x0902, 0x0510, 0x0818, 0x0814, 0x0810, 0x050E, 0x080A, 0x0806, 0x0906,
    0x0512, 0x081A, 0x0816, 0x0812, 0x050D, 0x0809, 0x0805, 0x0905, 0x050C, 0x0808, 0x0804, 0x0904,
    0x0307, 0x050A, 0x0508, 0x060C,
};
static const uint16_t mvCode[17] = {
    0x0101, 0x0201, 0x0301, 0x0401, 0x0603, 0x0705, 0x0704, 0x0703, 0x090B, 0x090A, 0x0909, 0x0A11,
    0x0A10, 0x0A0F, 0x0A0E, 0x0A0D, 0x0A0C,
};
static const uint16_t dcCodeY[9] = {
    0x3004, 0x2000, 0x2001, 0x3005, 0x3006, 0x400E, 0x501E, 0x603E, 0x707E,
};
static const uint16_t dcCodeC[9] = {
    0x2000, 0x2001, 0x2002, 0x3006, 0x400E, 0x501E, 0x603E, 0x707E, 0x80FE,
};

// ---------------------------------------------------------------------------

typedef struct Vector { int16_t x, y; } Vector; // half-pels

typedef struct MbState {
    uint32_t hash;
    Vector mv;
    uint8_t age;     // differences coded since it was last intra
    uint8_t still;   // the picture before holds the same pixels here
    uint8_t settled; // unchanged, and nothing more to refine
    uint8_t pad;
} MbState;

typedef struct Quant {
    uint32_t mul[64];  // as JpegEncoder.qmul, zigzag order
    uint16_t step[64]; // quantizer_scale * matrix, zigzag order
    uint32_t zero[32]; // pairs of the largest DCT outputs with level 0, in the DCT's order
} Quant;

typedef struct Mpeg1 {
    CodecEnv env;
    uint32_t width, height, mbsX, mbsY;
    uint32_t cur;          // picture being built: 0 or 1
    bool valid;            // the other one holds the last packet's picture
    uint8_t scale;         // quantizer_scale the tables below are for
    uint8_t temporal;
    uint8_t fCode;
    Quant intra, inter;
    MbState mb[2][MAX_MBS];
    uint8_t *pic[2];       // Y, Cb, Cr, rows without gaps
    // Of the picture being encoded
    CodecFrame frame;
    bool key, copyAll;
    Vector global;         // most used vector of the last picture
    uint32_t numJobs;
    uint8_t *out;
    struct { uint8_t *start, *end; uint32_t size; } jobs[MAX_JOBS];
} Mpeg1;

// Matrices as in jpeg.c's flat tables: rising linearly with the frequency. Zigzag order.
static uint32_t matrixStep(bool inter, int k)
{
    int i = zigzag[k], f = (i >> 3) + (i & 7);
    return inter ? 8 + (uint32_t)(f * INTER_SLOPE + 7) / 14 : 8 + (uint32_t)(f * INTRA_SLOPE + 7) / 14;
}

static void setScale(Mpeg1 *m, uint32_t scale)
{
    if(m->scale == scale)
        return;
    m->scale = (uint8_t)scale;
    for(int t = 0; t < 2; t++)
    {
        Quant *q = t ? &m->inter : &m->intra;
        for(int k = 0; k < 64; k++)
        {
            uint32_t step = scale * matrixStep(t, k); // eighths
            int i = zigzag[k];
            q->step[k] = (uint16_t)step;
            uint32_t mul = (uint32_t)(65536.0f / ((float)step * (float)aanScale[i >> 3] * (float)aanScale[i & 7]) + 0.5f);
            q->mul[k] = mul;
            ((uint16a *)q->zero)[zigzagT[k]] = (uint16_t)((65535 - (t ? INTER_ROUND : INTRA_ROUND)) / mul);
        }
    }
}

// Index in the DCT's output -> zigzag position
static const uint8_t unzigzagT[64] = {
     0,  2,  3,  9, 10, 20, 21, 35,  1,  4,  8, 11, 19, 22, 34, 36,
     5,  7, 12, 18, 23, 33, 37, 48,  6, 13, 17, 24, 32, 38, 47, 49,
    14, 16, 25, 31, 39, 46, 50, 57, 15, 26, 30, 40, 45, 51, 56, 58,
    27, 29, 41, 44, 52, 55, 59, 62, 28, 42, 43, 53, 54, 60, 61, 63,
};

// ---------------------------------------------------------------------------
// Bit writer

typedef struct Bits {
    uint8_t *p;
    uint32_t buf;
    uint32_t room; // free bits in buf: 1..32
} Bits;

static inline void put(Bits *b, uint32_t v, uint32_t n) // v < 2^n, n <= 31
{
    if(n < b->room)
    {
        b->buf = b->buf << n | v;
        b->room -= n;
        return;
    }
    n -= b->room;
    storeUnaligned(b->p, bswap((b->room == 32 ? 0 : b->buf << b->room) | v >> n));
    b->p += 4;
    b->buf = v;
    b->room = 32 - n;
}

static inline void putCode(Bits *b, uint32_t code) { put(b, code & 0xFF, code >> 8); }

static uint8_t *finishBits(Bits *b) // pads with zeros
{
    uint32_t used = 32 - b->room;
    uint32_t v = used ? b->buf << b->room : 0;
    while(used > 0)
    {
        *b->p++ = (uint8_t)(v >> 24);
        v <<= 8;
        used = used > 8 ? used - 8 : 0;
    }
    return b->p;
}

// ---------------------------------------------------------------------------
// Blocks

// As quantFast, with adjustable rounding: for blocks with many coefficients
static __attribute__((noinline)) void quantDense(const int16_t *__restrict blk, const uint32_t *__restrict mul,
                                                 int16_t *__restrict q, uint32_t round, uint32_t *maskOut)
{
    uint32_t mask[2] = { 0, 0 }, neg = 65535 - 2 * round;
#pragma GCC unroll 16
    for(int k = 0; k < 64; k += 4)
    {
        int32_t v0 = blk[zigzagT[k]] * (int32_t)mul[k], v1 = blk[zigzagT[k + 1]] * (int32_t)mul[k + 1];
        int32_t v2 = blk[zigzagT[k + 2]] * (int32_t)mul[k + 2], v3 = blk[zigzagT[k + 3]] * (int32_t)mul[k + 3];
        int32_t m0 = (v0 + (int32_t)round + (int32_t)((uint32_t)(v0 >> 31) & neg)) >> 16;
        int32_t m1 = (v1 + (int32_t)round + (int32_t)((uint32_t)(v1 >> 31) & neg)) >> 16;
        int32_t m2 = (v2 + (int32_t)round + (int32_t)((uint32_t)(v2 >> 31) & neg)) >> 16;
        int32_t m3 = (v3 + (int32_t)round + (int32_t)((uint32_t)(v3 >> 31) & neg)) >> 16;
        uint32_t any = (uint32_t)(m0 | m1 | m2 | m3);
        if(any != 0)
        {
            q[k] = (int16_t)m0;
            q[k + 1] = (int16_t)m1;
            q[k + 2] = (int16_t)m2;
            q[k + 3] = (int16_t)m3;
            uint32_t bits = (m0 != 0 ? 8u : 0u) | (m1 != 0 ? 4u : 0u) | (m2 != 0 ? 2u : 0u) | (m3 != 0 ? 1u : 0u);
            mask[k >> 5] |= bits << (28 - (k & 31));
        }
    }
    maskOut[0] = mask[0];
    maskOut[1] = mask[1];
}

// The same for differences with few coefficients: two at a time
// are compared with the largest values that give 0, only the others are multiplied.
static __attribute__((noinline)) void quantSparse(const int16_t *blk, const Quant *quant, int16_t *q, int32_t round,
                                                 uint32_t *maskOut)
{
    uint32_t mask[2] = { 0, 0 };
    const u32a *w = (const u32a *)blk;
    const uint32_t *t = quant->zero;
    for(int i = 0; i < 64; i += 8, w += 4, t += 4)
    {
        uint32_t t0 = t[0], t1 = t[1], t2 = t[2], t3 = t[3];
        uint32_t big[4] = { uqsub16(sadd16(w[0], t0), t0 * 2), uqsub16(sadd16(w[1], t1), t1 * 2),
                            uqsub16(sadd16(w[2], t2), t2 * 2), uqsub16(sadd16(w[3], t3), t3 * 2) };
        if((big[0] | big[1] | big[2] | big[3]) == 0)
            continue;
        for(int j = 0; j < 8; j++)
        {
            uint32_t b = big[j >> 1];
            if(b == 0)
            {
                j++;
                continue;
            }
            if((j & 1 ? b >> 16 : b & 0xFFFF) == 0)
                continue;
            uint32_t k = unzigzagT[i + j];
            int32_t v = blk[i + j], sign = v >> 31;
            int32_t m = (((v ^ sign) - sign) * (int32_t)quant->mul[k] + round) >> 16;
            if(m == 0) // rounding of the limits
                continue;
            q[k] = (int16_t)((m ^ sign) - sign);
            mask[k >> 5] |= 0x80000000u >> (k & 31);
        }
    }
    maskOut[0] = mask[0];
    maskOut[1] = mask[1];
}

// Coefficients of a block after the DC of an intra block: codes, and the values a decoder gets
static __attribute__((noinline)) uint32_t putCoefs(Bits *b, const int16_t *q, const uint32_t *mask,
                                                   const Quant *quant, bool intra, int16_t *coef)
{
    uint32_t rows = 0;
    int last = intra ? 0 : -1;
    for(int half = 0; half < 2; half++)
    {
        uint32_t m = mask[half];
        if(half == 0 && intra)
            m &= 0x7FFFFFFF;
        while(m != 0)
        {
            int z = __builtin_clz(m);
            m &= ~(0x80000000u >> z);
            int k = half * 32 + z;
            uint32_t run = (uint32_t)(k - last - 1);
            last = k;
            int32_t v = q[k], sign = v >> 31;
            uint32_t level = (uint32_t)((v ^ sign) - sign);
            if(level > 255)
                level = 255;
            uint32_t s = (uint32_t)sign & 1;

            if(k == 0 && level == 1) // the first coefficient has a shorter code for this
                put(b, 2 | s, 2);
            else if(run < 32 && level <= acMax[run])
            {
                uint32_t c = acCode[acFirst[run] + level - 1];
                put(b, (c & 0xFF) << 1 | s, (c >> 8) + 1);
            }
            else if(level < 128)
                put(b, 1u << 14 | run << 8 | ((uint32_t)(s ? -(int32_t)level : (int32_t)level) & 0xFF), 20);
            else
                put(b, 1u << 22 | run << 16 | (s ? 0x8000 | (256 - level) : level), 28);

            uint32_t r = intra ? level * quant->step[k] >> 3 : (2 * level + 1) * quant->step[k] >> 4;
            r = (r - 1) | 1; // odd values only
            r = r > 2047 ? 2047 : r;
            int i = zigzag[k];
            coef[i] = (int16_t)(s ? -(int32_t)r : (int32_t)r);
            rows |= 1u << (i >> 3);
        }
    }
    put(b, 2, 2); // end of block
    return rows;
}

// Inverse DCT, added to pred (NULL: 0). The usual 14-bit integer one (rows, then columns),
// with the rounding of ffmpeg's default, so that its pictures stay identical to ours.
#define C1 22725
#define C2 21407
#define C3 19266
#define C4 16383
#define C5 12873
#define C6 8867
#define C7 4520

// One dimension. Inputs as pairs (0, 2), (4, 6), (1, 3), (5, 7); OUT(i, value << shift)
#define IDCT1(e02, e46, o13, o57, bias, high, OUT)                                            \
    {                                                                                         \
        int32_t a0, a1, a2, a3, b0, b1, b2, b3;                                               \
        a0 = smlad(e02, PACK16(C4, C2), bias);                                                \
        a3 = smlsd(e02, PACK16(C4, C2), bias);                                                \
        a1 = smlad(e02, PACK16(C4, C6), bias);                                                \
        a2 = smlsd(e02, PACK16(C4, C6), bias);                                                \
        b0 = smuad(o13, PACK16(C1, C3));                                                      \
        b1 = smusd(o13, PACK16(C3, C7));                                                      \
        b2 = smusd(o13, PACK16(C5, C1));                                                      \
        b3 = smusd(o13, PACK16(C7, C5));                                                      \
        if(high)                                                                              \
        {                                                                                     \
            a0 = smlad(e46, PACK16(C4, C6), a0);                                              \
            a3 = smlsd(e46, PACK16(C4, C6), a3);                                              \
            a1 = smlad(e46, PACK16(-C4, -C2), a1);                                            \
            a2 = smlsd(e46, PACK16(-C4, -C2), a2);                                            \
            b0 = smlad(o57, PACK16(C5, C7), b0);                                              \
            b1 = smlad(o57, PACK16(-C1, -C5), b1);                                            \
            b2 = smlad(o57, PACK16(C7, C3), b2);                                              \
            b3 = smlsd(o57, PACK16(C3, C1), b3);                                              \
        }                                                                                     \
        OUT(0, a0 + b0); OUT(7, a0 - b0);                                                     \
        OUT(1, a1 + b1); OUT(6, a1 - b1);                                                     \
        OUT(2, a2 + b2); OUT(5, a2 - b2);                                                     \
        OUT(3, a3 + b3); OUT(4, a3 - b3);                                                     \
    }

// pred NULL: 0. Clears the rows of coef that it used.
static __attribute__((noinline)) void idctAdd(int16_t *coef, uint32_t rows, const uint8_t *pred,
                                              uint32_t predStride, uint8_t *dst, uint32_t stride)
{
    // Columns after the first pass, rows in the order 0 2 4 6 1 3 5 7: pairs for the second one
    int16_t t[64] __attribute__((aligned(8))), r[64] __attribute__((aligned(8)));
    for(int y = 0; y < 8; y++)
    {
        int16_t *d = t + (y >> 1) + (y & 1) * 4;
        u32a *s = (u32a *)(coef + y * 8);
        uint32_t w0 = 0, w1 = 0, w2 = 0, w3 = 0;
        if(rows >> y & 1)
        {
            w0 = s[0]; w1 = s[1]; w2 = s[2]; w3 = s[3];
            s[0] = s[1] = s[2] = s[3] = 0;
        }
        else if(y > 3 && (rows & 0xF0) == 0)
            break; // the second pass does not read them
        if((w0 >> 16 | w1 | w2 | w3) == 0)
        {
            int16_t v = (int16_t)(w0 << 3);
            d[0] = d[8] = d[16] = d[24] = d[32] = d[40] = d[48] = d[56] = v;
            continue;
        }
#define OUT(i, v) d[(i) * 8] = (int16_t)((v) >> 11)
        uint32_t e = pkhbt(w0, w1), o = pkhtb(w1, w0);
        if((w2 | w3) == 0)
            IDCT1(e, 0, o, 0, 1 << 10, 0, OUT)
        else
            IDCT1(e, pkhbt(w2, w3), o, pkhtb(w3, w2), 1 << 10, 1, OUT)
#undef OUT
    }

#define OUT(i, v) o[(i) * 8] = (int16_t)((v) >> 20)
    const u32a *c = (const u32a *)t;
    if(rows & 0xF0)
        for(int16_t *o = r; o < r + 8; o++, c += 4)
            IDCT1(c[0], c[1], c[2], c[3], C4 * 32, 1, OUT)
    else
        for(int16_t *o = r; o < r + 8; o++, c += 4)
            IDCT1(c[0], 0, c[2], 0, C4 * 32, 0, OUT)
#undef OUT

    const u32a *s = (const u32a *)r;
    for(int y = 0; y < 8; y++, s += 4, dst += stride)
    {
        uint32_t p0 = 0, p1 = 0;
        if(pred != NULL)
        {
            p0 = aligned32(pred);
            p1 = aligned32(pred + 4);
            pred += predStride;
        }
        uint32_t e0 = pkhbt(s[0], s[1]), o0 = pkhtb(s[1], s[0]), e1 = pkhbt(s[2], s[3]), o1 = pkhtb(s[3], s[2]);
        store32(dst, usat16_8(uxtab16(e0, p0)) | usat16_8(sadd16(o0, uxtb16r8(p0))) << 8);
        store32(dst + 4, usat16_8(uxtab16(e1, p1)) | usat16_8(sadd16(o1, uxtb16r8(p1))) << 8);
    }
}

// Only the DC is there (word aligned dst and pred)
static void dcAdd(int dc, const uint8_t *pred, uint32_t predStride, uint8_t *dst, uint32_t stride)
{
    int32_t v = (C4 * (dc * 8 + 32)) >> 20;
    uint32_t n = (uint32_t)(v < 0 ? -v : v);
    n = (n > 255 ? 255 : n) * 0x01010101u;
    for(int y = 0; y < 8; y++, pred += predStride, dst += stride)
    {
        uint32_t p0 = aligned32(pred), p1 = aligned32(pred + 4);
        store32(dst, v < 0 ? uqsub8(p0, n) : uqadd8(p0, n));
        store32(dst + 4, v < 0 ? uqsub8(p1, n) : uqadd8(p1, n));
    }
}

static inline void copyBlock(const uint8_t *src, uint32_t srcStride, uint8_t *dst, uint32_t stride, uint32_t w, uint32_t h)
{
    for(; h > 0; h--, src += srcStride, dst += stride)
        for(uint32_t x = 0; x < w; x += 4)
            store32(dst + x, aligned32(src + x));
}

// ---------------------------------------------------------------------------
// Source macroblock

typedef struct Source {
    uint8_t y[256], c[2][64];
} __attribute__((aligned(8))) Source;

// Y, Cb, Cr as in jpeg.c, straight to bytes. Sums are Q15, results positive.
#define Y15     16384
#define C15     (16383 + (128 << 15)) // 16384 would make the largest one 256

// Luma and chroma in loops of their own: all constants stay in registers
static __attribute__((noinline)) void loadBgr8(Source *s, const uint8_t *fb, uint32_t stride)
{
    uint32_t kBR = PACK16(YC_B, YC_R), kG = PACK16(YC_G, 0);
    int32_t half = Y15;
    KEEP(kBR);
    KEEP(kG);
    KEEP(half);
    u32a *d = (u32a *)s->y;
    const uint8_t *row = fb;
    for(int y = 0; y < 16; y++, row += stride)
    {
        __builtin_prefetch(row + 2 * stride);
        __builtin_prefetch(row + 2 * stride + 47);
        const u32a *p = (const u32a *)row;
        for(int x = 0; x < 4; x++)
        {
            uint32_t e0 = *p++, e1 = *p++, e2 = *p++;
            uint32_t o0 = uxtb16r8(e0), o1 = uxtb16r8(e1), o2 = uxtb16r8(e2); // (G0, B1) (R1, G2) (B3, R3)
            e0 = uxtb16(e0);                                                  // (B0, R0)
            e1 = uxtb16(e1);                                                  // (G1, B2)
            e2 = uxtb16(e2);                                                  // (R2, G3)
            uint32_t l0 = (uint32_t)smlabb(o0, kG, smlad(e0, kBR, half));
            uint32_t l1 = (uint32_t)smlatb(o0, kBR, smlabb(e1, kG, smlabt(o1, kBR, half)));
            uint32_t l2 = (uint32_t)smlatb(e1, kBR, smlatb(o1, kG, smlabt(e2, kBR, half)));
            uint32_t l3 = (uint32_t)smlatb(e2, kG, smlad(o2, kBR, half));
            uint32_t v = l0 >> 15;
            v |= l1 >> 15 << 8;
            v |= l2 >> 15 << 16;
            v |= l3 >> 15 << 24;
            *d++ = v;
        }
    }

    uint32_t kU = PACK16(CB_B, CB_R), kV = PACK16(CR_B, CR_R), kUVg = PACK16(CB_G, CR_G);
    int32_t mid = 2 * C15;
    KEEP(kU);
    KEEP(kV);
    KEEP(kUVg);
    KEEP(mid);
    uint8_t *cb = s->c[0];
    for(int y = 0; y < 8; y++, fb += 2 * stride)
    {
        const uint8_t *p = fb;
        for(int x = 0; x < 4; x++, p += 12, cb += 2)
        {
            uint32_t m0 = uhadd8(aligned32(p), aligned32(p + stride)); // averages of two rows
            uint32_t m1 = uhadd8(aligned32(p + 4), aligned32(p + stride + 4));
            uint32_t m2 = uhadd8(aligned32(p + 8), aligned32(p + stride + 8));
            uint32_t e0 = uxtb16(m0), o0 = uxtb16r8(m0), e1 = uxtb16(m1), o1 = uxtb16r8(m1);
            uint32_t e2 = uxtb16(m2), o2 = uxtb16r8(m2);
            uint32_t brA = e0 + pkhbt(o0 >> 16, o1), gA = o0 + e1;      // pixels 0 + 1; green: low half
            uint32_t brB = o2 + pkhtb(e2 << 16, e1), gB = (o1 >> 16) + (e2 >> 16); // 2 + 3
            uint32_t uA = (uint32_t)smlabb(gA, kUVg, smlad(brA, kU, mid)), vA = (uint32_t)smlabt(gA, kUVg, smlad(brA, kV, mid));
            uint32_t uB = (uint32_t)smlabb(gB, kUVg, smlad(brB, kU, mid)), vB = (uint32_t)smlabt(gB, kUVg, smlad(brB, kV, mid));
            store16(cb, uA >> 16 | uB >> 16 << 8);
            store16(cb + 64, vA >> 16 | vB >> 16 << 8);
        }
    }
}

static __attribute__((noinline)) void loadRgba8(Source *s, const uint8_t *fb, uint32_t stride)
{
    for(int y = 0; y < 16; y++)
    {
        __builtin_prefetch(fb + y * stride + 64);
        __builtin_prefetch(fb + y * stride + 96);
    }
    for(int y = 0; y < 8; y++)
    {
        uint8_t *d = s->y + y * 32;
        const u32a *p = (const u32a *)(fb + (uint32_t)y * 2 * stride), *q = (const u32a *)((const uint8_t *)p + stride);
        uint32_t cb = 0, cr = 0;
        for(int x = 0; x < 16; x += 2) // 2x2 pixels
        {
            uint32_t br[4], g[4], w[4] = { p[x], p[x + 1], q[x], q[x + 1] };
            int32_t l[4];
#pragma GCC unroll 4
            for(int i = 0; i < 4; i++) // bytes A, B, G, R
            {
                br[i] = uxtb16r8(w[i]);
                g[i] = uxtb16(w[i]);
                l[i] = smlatb(g[i], YC_G, smlad(br[i], PACK16(YC_B, YC_R), Y15));
            }
            store16(d + x, (uint32_t)l[0] >> 15 | ((uint32_t)l[1] >> 15) << 8);
            store16(d + 16 + x, (uint32_t)l[2] >> 15 | ((uint32_t)l[3] >> 15) << 8);
            uint32_t sbr = br[0] + br[1] + br[2] + br[3], sg = (g[0] >> 16) + (g[1] >> 16) + (g[2] >> 16) + (g[3] >> 16);
            cb = cb >> 8 | ((uint32_t)smlabb(sg, (uint32_t)CB_G, smlad(sbr, PACK16(CB_B, CB_R), 4 * C15)) >> 17) << 24;
            cr = cr >> 8 | ((uint32_t)smlabb(sg, (uint32_t)CR_G, smlad(sbr, PACK16(CR_B, CR_R), 4 * C15)) >> 17) << 24;
            if((x & 6) == 6)
            {
                store32(s->c[0] + y * 8 + x / 2 - 3, cb);
                store32(s->c[1] + y * 8 + x / 2 - 3, cr);
            }
        }
    }
}

// 16-bit formats, two pixels per multiplication: all sums of Y * 256 fit in 16 bits.
// Shift and largest value of each component; weights in 1/256 and, for chroma, 1/2^15.
static inline __attribute__((always_inline)) void load16(Source *s, const uint8_t *fb, uint32_t stride, uint32_t rs,
                                                         uint32_t rm, uint32_t gs, uint32_t gm, uint32_t bs, uint32_t bm)
{
    const uint32_t yr = (uint32_t)(.299 * 65280 / rm), yg = (uint32_t)(.587 * 65280 / gm), yb = (uint32_t)(.114 * 65280 / bm);
#define C16(k, max) ((int32_t)((k) * 255 * 32768 / 4 / (max)))
    for(int y = 0; y < 16; y++)
        __builtin_prefetch(fb + y * stride + 32);
    for(int y = 0; y < 8; y++)
    {
        uint8_t *d = s->y + y * 32;
        const u32a *p = (const u32a *)(fb + (uint32_t)y * 2 * stride), *q = (const u32a *)((const uint8_t *)p + stride);
        uint32_t cb = 0, cr = 0;
        for(int x = 0; x < 8; x++)
        {
            uint32_t a = p[x], b = q[x];
            uint32_t ra = a >> rs & rm * 0x10001, ga = a >> gs & gm * 0x10001, ba = a >> bs & bm * 0x10001;
            uint32_t rb = b >> rs & rm * 0x10001, gb = b >> gs & gm * 0x10001, bb = b >> bs & bm * 0x10001;
            uint32_t l = ra * yr + ga * yg + ba * yb + 0x00800080u, m = rb * yr + gb * yg + bb * yb + 0x00800080u;
            store16(d + 2 * x, (l >> 8 & 0xFF) | (l >> 24) << 8);
            store16(d + 16 + 2 * x, (m >> 8 & 0xFF) | (m >> 24) << 8);
            ra += rb;
            ga += gb;
            ba += bb;
            int32_t r = (int32_t)((ra & 0xFFFF) + (ra >> 16)), g = (int32_t)((ga & 0xFFFF) + (ga >> 16)), c = (int32_t)((ba & 0xFFFF) + (ba >> 16));
            cb = cb >> 8 | ((uint32_t)(C15 - r * C16(.168736, rm) - g * C16(.331264, gm) + c * C16(.5, bm)) >> 15) << 24;
            cr = cr >> 8 | ((uint32_t)(C15 + r * C16(.5, rm) - g * C16(.418688, gm) - c * C16(.081312, bm)) >> 15) << 24;
            if((x & 3) == 3)
            {
                store32(s->c[0] + y * 8 + x - 3, cb);
                store32(s->c[1] + y * 8 + x - 3, cr);
            }
        }
    }
}

static __attribute__((noinline)) void loadRgb565(Source *s, const uint8_t *fb, uint32_t stride) { load16(s, fb, stride, 11, 31, 5, 63, 0, 31); }
static __attribute__((noinline)) void loadRgb5a1(Source *s, const uint8_t *fb, uint32_t stride) { load16(s, fb, stride, 11, 31, 6, 31, 1, 31); }
static __attribute__((noinline)) void loadRgba4(Source *s, const uint8_t *fb, uint32_t stride) { load16(s, fb, stride, 12, 15, 8, 15, 4, 15); }

static void loadSource(Source *s, const CodecFrame *f, uint32_t x, uint32_t y)
{
    const uint8_t *fb = f->fb + y * f->stride + x * bytesPerPixel(f->format);
    switch(f->format)
    {
        case JPEG_FMT_RGBA8:  loadRgba8(s, fb, f->stride); break;
        case JPEG_FMT_BGR8:   loadBgr8(s, fb, f->stride); break;
        case JPEG_FMT_RGB565: loadRgb565(s, fb, f->stride); break;
        case JPEG_FMT_RGB5A1: loadRgb5a1(s, fb, f->stride); break;
        default:              loadRgba4(s, fb, f->stride); break;
    }
}

// Pixels of a block, level shifted, for the DCT
static inline void unpackBlock(const uint8_t *src, uint32_t stride, int16_t *blk)
{
    u32a *d = (u32a *)blk;
    for(int y = 0; y < 8; y++, src += stride, d += 4)
        for(int i = 0; i < 2; i++)
        {
            uint32_t w = aligned32(src + 4 * i), e = ssub16(uxtb16(w), 0x00800080), o = ssub16(uxtb16r8(w), 0x00800080);
            d[2 * i] = pkhbt(e, o);
            d[2 * i + 1] = pkhtb(o, e);
        }
}

// ---------------------------------------------------------------------------
// Prediction

// Copies or interpolates (half-pel: bit0 of x and y) w x h pixels, exactly as decoders do
static inline __attribute__((always_inline)) void predict(const uint8_t *ref, uint32_t stride, int x, int y,
                                                          uint8_t *dst, uint32_t w, uint32_t h)
{
    ref += (y >> 1) * (int)stride + (x >> 1);
    if(!(x & 1) && !(y & 1))
    {
        for(; h > 0; h--, ref += stride, dst += w)
            for(uint32_t i = 0; i < w; i += 4)
                store32(dst + i, load32(ref + i));
    }
    else if(!(y & 1))
    {
        for(; h > 0; h--, ref += stride, dst += w)
            for(uint32_t i = 0; i < w; i += 4)
                store32(dst + i, avg4(load32(ref + i), load32(ref + i + 1)));
    }
    else if(!(x & 1))
    {
        for(uint32_t i = 0; i < w; i += 4)
        {
            const uint8_t *r = ref + i;
            uint32_t a = load32(r);
            for(uint32_t k = 0; k < h; k++)
            {
                r += stride;
                uint32_t b = load32(r);
                store32(dst + k * w + i, avg4(a, b));
                a = b;
            }
        }
    }
    else
    {
        for(uint32_t i = 0; i < w; i += 4)
        {
            const uint8_t *r = ref + i;
            uint32_t p = load32(r), q = load32(r + 1);
            uint32_t e = uxtb16(p) + uxtb16(q), o = uxtb16r8(p) + uxtb16r8(q);
            for(uint32_t k = 0; k < h; k++)
            {
                r += stride;
                p = load32(r);
                q = load32(r + 1);
                uint32_t e1 = uxtb16(p) + uxtb16(q), o1 = uxtb16r8(p) + uxtb16r8(q);
                store32(dst + k * w + i, ((e + e1 + 0x00020002u) >> 2 & 0x00FF00FFu) |
                                         ((o + o1 + 0x00020002u) >> 2 & 0x00FF00FFu) << 8);
                e = e1;
                o = o1;
            }
        }
    }
}

static __attribute__((noinline)) void predictLuma(const uint8_t *ref, uint32_t stride, int x, int y, uint8_t *dst)
{
    predict(ref, stride, x, y, dst, 16, 16);
}

static __attribute__((noinline)) void predictChroma(const uint8_t *ref, uint32_t stride, int x, int y, uint8_t *dst)
{
    predict(ref, stride, x, y, dst, 8, 8);
}

// Every other row, x2; stops once it is above `limit`, with an estimate of the whole
static __attribute__((noinline)) uint32_t sadHalf(const uint8_t *src, const uint8_t *ref, uint32_t stride, uint32_t limit)
{
    uint32_t sad = 0;
    limit >>= 1;
    for(int y = 0; y < 8; y += 2, src += 64, ref += 4 * stride)
    {
        const uint8_t *r = ref + 2 * stride;
        sad = usada8(aligned32(src), load32(ref), sad);
        sad = usada8(aligned32(src + 4), load32(ref + 4), sad);
        sad = usada8(aligned32(src + 8), load32(ref + 8), sad);
        sad = usada8(aligned32(src + 12), load32(ref + 12), sad);
        sad = usada8(aligned32(src + 32), load32(r), sad);
        sad = usada8(aligned32(src + 36), load32(r + 4), sad);
        sad = usada8(aligned32(src + 40), load32(r + 8), sad);
        sad = usada8(aligned32(src + 44), load32(r + 12), sad);
        if(sad >= limit)
            return y == 0 ? sad * 8 : (y == 2 ? sad * 4 : (y == 4 ? sad * 8 / 3 : sad * 2));
    }
    return sad * 2;
}

// The same for the average of two positions: half-pels (dist 1 or stride)
static __attribute__((noinline)) uint32_t sadHalfPel(const uint8_t *src, const uint8_t *ref, uint32_t stride,
                                                     uint32_t dist, uint32_t limit)
{
    uint32_t sad = 0;
    limit >>= 1;
    for(int y = 0; y < 8; y++, src += 32, ref += 2 * stride)
    {
        for(int x = 0; x < 16; x += 4)
            sad = usada8(~aligned32(src + x), uhadd8(~load32(ref + x), ~load32(ref + dist + x)), sad); // = avg4
        if(sad >= limit)
            return ~0u >> 1;
    }
    return sad * 2;
}

static inline uint32_t sad8x8(const uint8_t *a, uint32_t aStride, const uint8_t *b, uint32_t bStride)
{
    uint32_t sad = 0;
    for(int y = 0; y < 8; y++, a += aStride, b += bStride)
    {
        sad = usada8(aligned32(a), aligned32(b), sad);
        sad = usada8(aligned32(a + 4), aligned32(b + 4), sad);
    }
    return sad;
}

static inline void difference(const uint8_t *a, uint32_t aStride, const uint8_t *b, uint32_t bStride, int16_t *d)
{
    u32a *o = (u32a *)d;
    for(int y = 0; y < 8; y++, a += aStride, b += bStride, o += 4)
        for(int x = 0; x < 2; x++)
        {
            uint32_t p = aligned32(a + 4 * x), q = aligned32(b + 4 * x);
            uint32_t e = ssub16(uxtb16(p), uxtb16(q)), f = ssub16(uxtb16r8(p), uxtb16r8(q)); // (0, 2), (1, 3)
            o[2 * x] = pkhbt(e, f);
            o[2 * x + 1] = pkhtb(f, e);
        }
}

// ---------------------------------------------------------------------------
// Slices

typedef struct Slice {
    Bits b;
    int dcY, dcCb, dcCr;
    bool intraBefore;
    Vector pred;
    uint32_t skipped; // macroblocks since the last coded one
    Source src;
    uint8_t predY[256], predC[2][64];
    int16_t q[6][64];
    uint32_t mask[6][2];
    int16_t coef[64]; // all 0 between blocks
} __attribute__((aligned(8))) Slice;

static void putSkipped(Slice *s)
{
    uint32_t n = s->skipped;
    for(; n >= 33; n -= 33)
        put(&s->b, 8, 11);
    putCode(&s->b, incrCode[n]);
    s->skipped = 0;
}

static void putVector(Bits *b, int d, uint32_t fCode)
{
    int range = 16 << (fCode - 1);
    if(d < -range)
        d += 2 * range;
    else if(d >= range)
        d -= 2 * range;
    if(d == 0)
    {
        put(b, 1, 1);
        return;
    }
    uint32_t a = (uint32_t)(d < 0 ? -d : d) - 1, c = mvCode[(a >> (fCode - 1)) + 1];
    put(b, (c & 0xFF) << 1 | (d < 0), (c >> 8) + 1);
    if(fCode > 1)
        put(b, a & ((1u << (fCode - 1)) - 1), fCode - 1);
}

// About the bits of a vector component, for the search
static inline uint32_t vectorBits(int d)
{
    uint32_t a = (uint32_t)(d < 0 ? -d : d);
    return a == 0 ? 1 : 2 * (32 - (uint32_t)__builtin_clz(a)) + 1;
}

static void codeIntra(Mpeg1 *m, Slice *s, uint32_t x, uint32_t y)
{
    uint8_t *pic = m->pic[m->cur];
    uint32_t size = m->width * m->height;
    putSkipped(s);
    if(m->key)
        put(&s->b, 1, 1);
    else
        put(&s->b, 3, 5);
    if(!s->intraBefore)
        s->dcY = s->dcCb = s->dcCr = 0; // = 1024, with level shifted samples
    for(int i = 0; i < 6; i++)
    {
        int16_t blk[64] __attribute__((aligned(8))), *coef = s->coef;
        if(i < 4)
            unpackBlock(s->src.y + (i >> 1) * 128 + (i & 1) * 8, 16, blk);
        else
            unpackBlock(s->src.c[i - 4], 8, blk);
        int *dcPred = i < 4 ? &s->dcY : (i == 4 ? &s->dcCb : &s->dcCr);
        fdctFast(blk);
        int dc = (blk[0] + 32) >> 6; // DC step 8, and the DCT's factor 8
        dc = dc > 127 ? 127 : dc;    // -128: 0 after the shift, which the DC may be
        int d = dc - *dcPred;
        *dcPred = dc;
        uint32_t mag = (uint32_t)(d < 0 ? -d : d), n = mag == 0 ? 0 : 32 - (uint32_t)__builtin_clz(mag);
        uint32_t c = i < 4 ? dcCodeY[n] : dcCodeC[n];
        put(&s->b, c & 0xFFF, c >> 12);
        if(n != 0)
            put(&s->b, (uint32_t)(d < 0 ? d + (1 << n) - 1 : d), n);
        quantDense(blk, m->intra.mul, s->q[i], INTRA_ROUND, s->mask[i]);

        uint32_t rows = putCoefs(&s->b, s->q[i], s->mask[i], &m->intra, true, coef) | 1;
        coef[0] = (int16_t)((dc + 128) * 8);
        if(i < 4)
            idctAdd(coef, rows, NULL, 0, pic + (y + (uint32_t)(i >> 1) * 8) * m->width + x + (i & 1) * 8, m->width);
        else
            idctAdd(coef, rows, NULL, 0, pic + size + (uint32_t)(i - 4) * (size / 4) + y / 2 * (m->width / 2) + x / 2,
                    m->width / 2);
    }
    s->intraBefore = true;
    s->pred = (Vector){ 0, 0 };
}

static void copyMb(Mpeg1 *m, uint32_t x, uint32_t y)
{
    const uint8_t *from = m->pic[m->cur ^ 1];
    uint8_t *to = m->pic[m->cur];
    uint32_t w = m->width, size = w * m->height, c = size + y / 2 * (w / 2) + x / 2;
    copyBlock(from + y * w + x, w, to + y * w + x, w, 16, 16);
    copyBlock(from + c, w / 2, to + c, w / 2, 8, 8);
    c += size / 4;
    copyBlock(from + c, w / 2, to + c, w / 2, 8, 8);
}

// Returns the best vector; *best is its cost (every other row's SAD x 2 + vector bits)
static __attribute__((noinline)) Vector search(Mpeg1 *m, Slice *s, uint32_t i, uint32_t x, uint32_t y, uint32_t *best)
{
    const MbState *old = m->mb[m->cur ^ 1], *now = m->mb[m->cur];
    const uint8_t *src = s->src.y, *ref = m->pic[m->cur ^ 1] + y * m->width + x;
    int stride = (int)m->width, lambda = 1 + m->scale * LAMBDA / 8;
    int lim = (16 << (m->fCode - 1)) / 2 - 1; // whole pixels
    int x0 = -(int)x > -lim ? -(int)x : -lim, y0 = -(int)y > -lim ? -(int)y : -lim;
    int x1 = (int)(m->width - 16 - x) < lim ? (int)(m->width - 16 - x) : lim;
    int y1 = (int)(m->height - 16 - y) < lim ? (int)(m->height - 16 - y) : lim;
    int px = s->pred.x >> 1, py = s->pred.y >> 1;
#define MV_COST(vx, vy) ((uint32_t)lambda * (vectorBits((vx) - px) + vectorBits((vy) - py)))

    Vector cand[7];
    uint32_t n = 0, col = i % m->mbsX;
    cand[n++] = s->pred;
    cand[n++] = old[i].mv;
    cand[n++] = m->global;
    if(col > 0)
        cand[n++] = now[i - 1].mv;
    if(col + 1 < m->mbsX)
        cand[n++] = old[i + 1].mv;
    if(i >= m->mbsX)
        cand[n++] = old[i - m->mbsX].mv;
    if(i + m->mbsX < m->mbsX * m->mbsY)
        cand[n++] = old[i + m->mbsX].mv;

    int bx = 0, by = 0;
    uint32_t cost = sadHalf(src, ref, m->width, ~0u >> 1); // the zero vector: no cost, it may save all
    int seen[7], numSeen = 0;
    for(uint32_t k = 0; k < n && cost >= (uint32_t)GOOD_SAD * m->scale; k++)
    {
        int vx = (cand[k].x + 1) >> 1, vy = (cand[k].y + 1) >> 1;
        vx = vx < x0 ? x0 : (vx > x1 ? x1 : vx);
        vy = vy < y0 ? y0 : (vy > y1 ? y1 : vy);
        int id = vy * 256 + vx;
        bool dup = id == 0;
        for(int j = 0; j < numSeen; j++)
            dup |= seen[j] == id;
        if(dup)
            continue;
        seen[numSeen++] = id;
        uint32_t c = MV_COST(vx, vy);
        if(c < cost)
        {
            c += sadHalf(src, ref + vy * stride + vx, m->width, cost - c);
            if(c < cost)
                cost = c, bx = vx, by = vy;
        }
    }

    if(cost > COARSE_SAD && ((col ^ i / m->mbsX ^ m->temporal) & 1) == 0) // new motion (half of them; the others follow): a grid of every 4th pixel, compared at every 4th row
    {
        uint32_t coarse = ~0u;
        int gx = 0, gy = 0;
        for(int vy = y0 + (-y0 & 3); vy <= y1 && vy <= 16; vy += 4)
        {
            if(vy < -16)
                continue;
            for(int vx = x0 + (-x0 & 3); vx <= x1 && vx <= 16; vx += 4)
            {
                if(vx < -16)
                    continue;
                const uint8_t *r = ref + vy * stride + vx;
                uint32_t sad = 0;
                for(int k = 0; k < 4; k++)
                {
                    const uint8_t *a = src + k * 64, *b = r + k * 4 * stride;
                    sad = usada8(aligned32(a), load32(b), sad);
                    sad = usada8(aligned32(a + 4), load32(b + 4), sad);
                    sad = usada8(aligned32(a + 8), load32(b + 8), sad);
                    sad = usada8(aligned32(a + 12), load32(b + 12), sad);
                }
                if(sad < coarse)
                    coarse = sad, gx = vx, gy = vy;
            }
        }
        // Refine it (steps 2, 1), then see whether it beats the predicted ones
        uint32_t c = ~0u >> 1;
        for(int step = 2; step > 0; step--)
        {
            int ox = gx, oy = gy;
            for(int k = 0; k < 9; k++)
            {
                int vx = ox + (k % 3 - 1) * step, vy = oy + (k / 3 - 1) * step;
                if(vx < x0 || vx > x1 || vy < y0 || vy > y1)
                    continue;
                uint32_t e = sadHalf(src, ref + vy * stride + vx, m->width, c);
                if(e < c)
                    c = e, gx = vx, gy = vy;
            }
        }
        c += MV_COST(gx, gy);
        if(c < cost)
            cost = c, bx = gx, by = gy;
    }

    if(cost < (uint32_t)GOOD_SAD * m->scale)
    {
        *best = cost;
        return (Vector){ (int16_t)(bx * 2), (int16_t)(by * 2) };
    }

    // Small diamond, not going back where it came from
    static const int8_t dir[4][2] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };
    int from = -1;
    for(int step = 0; step < 12; step++)
    {
        int b = -1;
        for(int k = 0; k < 4; k++)
        {
            int vx = bx + dir[k][0], vy = by + dir[k][1];
            if(k == from || vx < x0 || vx > x1 || vy < y0 || vy > y1)
                continue;
            uint32_t c = MV_COST(vx, vy);
            if(c >= cost)
                continue;
            c += sadHalf(src, ref + vy * stride + vx, m->width, cost - c);
            if(c < cost)
                cost = c, b = k;
        }
        if(b < 0)
            break;
        bx += dir[b][0];
        by += dir[b][1];
        from = b ^ 2;
    }

    // Half-pels beside it, and the corner between the better ones
    Vector v = { (int16_t)(bx * 2), (int16_t)(by * 2) };
    if(cost > 128u + 16u * m->scale)
    {
        const uint8_t *r = ref + by * stride + bx;
        uint32_t base = MV_COST(bx, by), sad[4];
        int hx = 0, hy = 0;
        uint32_t limit = cost - (base < cost ? base : 0);
        sad[0] = bx > x0 ? sadHalfPel(src, r - 1, m->width, 1, limit) : ~0u >> 1;
        sad[1] = bx < x1 && sad[0] * 8 > limit * HALF_SKIP ? sadHalfPel(src, r, m->width, 1, limit) : ~0u >> 1;
        sad[2] = by > y0 ? sadHalfPel(src, r - stride, m->width, m->width, limit) : ~0u >> 1;
        sad[3] = by < y1 && sad[2] * 8 > limit * HALF_SKIP ? sadHalfPel(src, r, m->width, m->width, limit) : ~0u >> 1;
        uint32_t h = sad[0] < sad[1] ? sad[0] : sad[1], w = sad[2] < sad[3] ? sad[2] : sad[3];
        if(h < limit)
            hx = sad[0] < sad[1] ? -1 : 1;
        if(w < limit)
            hy = sad[2] < sad[3] ? -1 : 1;
        if(hx != 0 && hy != 0) // both help: the corner (estimated by the diagonal) or the better one
        {
            uint32_t least = h < w ? h : w;
            const uint8_t *q = r + (hy < 0 ? -stride : 0) + (hx < 0 ? -1 : 0);
            uint32_t d = sadHalfPel(src, hx == hy ? q : q + 1, m->width, m->width + (hx == hy ? 1u : -1u), least);
            if(d < least)
                h = d;
            else if(h < w)
                hy = 0;
            else
                hx = 0, h = w;
        }
        else if(hy != 0)
            h = w;
        if(hx != 0 || hy != 0)
        {
            v.x = (int16_t)(v.x + hx);
            v.y = (int16_t)(v.y + hy);
            cost = h + base;
        }
    }
    *best = cost;
    return v;
#undef MV_COST
}

// Sum of differences to the mean: about the cost of an intra macroblock
static uint32_t activity(const uint8_t *y)
{
    uint32_t sum = 0, sad = 0;
    for(int i = 0; i < 256; i += 4)
        sum = usada8(aligned32(y + i), 0, sum);
    uint32_t mean = ((sum + 128) >> 8) * 0x01010101u;
    for(int i = 0; i < 256; i += 4)
        sad = usada8(aligned32(y + i), mean, sad);
    return sad;
}

// Transforms the difference of a block. Returns whether anything of it is coded.
static bool codeBlock(Mpeg1 *m, Slice *s, int i, const uint8_t *src, const uint8_t *pred, uint32_t stride)
{
    uint32_t sad = sad8x8(src, stride, pred, stride);
    if(sad < (uint32_t)(i < 4 ? ZERO_SAD : ZERO_SAD_C) * m->scale)
        return false;
    int16_t blk[64] __attribute__((aligned(8)));
    difference(src, stride, pred, stride, blk);
    fdctFast(blk);
    if(sad > DENSE_SAD * m->scale)
        quantDense(blk, m->inter.mul, s->q[i], INTER_ROUND, s->mask[i]);
    else
        quantSparse(blk, &m->inter, s->q[i], INTER_ROUND, s->mask[i]);
    uint32_t a = s->mask[i][0], b = s->mask[i][1];
    if((a | b) == 0)
        return false;
    // A single +-1 costs more bits than it is worth
    if((b == 0 && (a & (a - 1)) == 0) || (a == 0 && (b & (b - 1)) == 0))
    {
        int k = a ? __builtin_clz(a) : 32 + __builtin_clz(b);
        if(k > 0 && s->q[i][k] >= -1 && s->q[i][k] <= 1)
            return false;
    }
    return true;
}

static void encodeJob(void *arg, uint32_t job)
{
    Mpeg1 *m = arg;
    Slice slice, *s = &slice;
    uint32_t row0 = m->mbsY * job / m->numJobs, row1 = m->mbsY * (job + 1) / m->numJobs;
    uint32_t first = row0 * m->mbsX, last = row1 * m->mbsX - 1, w = m->width, size = w * m->height;
    uint8_t *end = m->jobs[job].end;
    MbState *now = m->mb[m->cur];
    const MbState *old = m->mb[m->cur ^ 1];
    const uint8_t *ref = m->pic[m->cur ^ 1];
    uint8_t *pic = m->pic[m->cur];

    m->jobs[job].size = 0;
    s->b = (Bits){ m->jobs[job].start, 0, 32 };
    s->dcY = s->dcCb = s->dcCr = 0;
    s->intraBefore = true;
    s->pred = (Vector){ 0, 0 };
    s->skipped = 0;
    memset(s->coef, 0, sizeof(s->coef));
    if((uint32_t)(end - s->b.p) < MB_MAX_SIZE)
        return;
    put(&s->b, 1, 24);
    put(&s->b, row0 + 1, 8);
    put(&s->b, (uint32_t)m->scale << 1, 6); // quantizer_scale, no extra information

    uint32_t hashes[15];
    for(uint32_t i = first; i <= last; i++)
    {
        uint32_t col = i % m->mbsX, x = col * 16, y = i / m->mbsX * 16;
        if(col == 0)
            jpegMcuHashes(m->frame.fb + y * m->frame.stride, m->frame.format, m->frame.stride, w, 16, hashes);
        if((uint32_t)(end - s->b.p) < MB_MAX_SIZE)
            return; // size 0: does not fit
        MbState *n = &now[i];
        const MbState *o = &old[i];
        n->hash = hashes[col];
        n->mv = (Vector){ 0, 0 };
        n->still = n->settled = 0;

        bool same = !m->key && hashes[col] == o->hash, edge = i == first || i == last;
        uint32_t cbp = 0;
        Vector mv = { 0, 0 };
        if(same && o->settled)
        {
            n->age = o->age;
            n->settled = 1;
            n->still = 1;
            if(!o->still || m->copyAll)
                copyMb(m, x, y);
        }
        else
        {
            loadSource(&s->src, &m->frame, x, y);
            bool intra = m->key || o->age + (i & 31) >= REFRESH;
            if(!intra && !same)
            {
                uint32_t cost;
                mv = search(m, s, i, x, y, &cost);
                intra = cost > 1500 && cost > activity(s->src.y) + INTRA_BIAS;
            }
            if(intra)
            {
                codeIntra(m, s, x, y);
                n->age = 0;
                continue;
            }

            predictLuma(ref + y * w + x, w, mv.x, mv.y, s->predY);
            int cx = mv.x / 2, cy = mv.y / 2;
            uint32_t c = size + y / 2 * (w / 2) + x / 2;
            predictChroma(ref + c, w / 2, cx, cy, s->predC[0]);
            predictChroma(ref + c + size / 4, w / 2, cx, cy, s->predC[1]);
            for(int b = 0; b < 4; b++)
                if(codeBlock(m, s, b, s->src.y + (b >> 1) * 128 + (b & 1) * 8, s->predY + (b >> 1) * 128 + (b & 1) * 8, 16))
                    cbp |= 32u >> b;
            for(int b = 0; b < 2; b++)
                if(codeBlock(m, s, 4 + b, s->src.c[b], s->predC[b], 8))
                    cbp |= 2u >> b;

            uint8_t *dy = pic + y * w + x;
            if(cbp == 0)
            {
                n->settled = same;
                n->still = mv.x == 0 && mv.y == 0;
            }
            for(int b = 0; b < 4; b++)
                if(!(cbp & (32u >> b)))
                    copyBlock(s->predY + (b >> 1) * 128 + (b & 1) * 8, 16, dy + (uint32_t)(b >> 1) * 8 * w + (b & 1) * 8, w, 8, 8);
            for(uint32_t b = 0; b < 2; b++)
                if(!(cbp & (2u >> b)))
                    copyBlock(s->predC[b], 8, pic + c + b * (size / 4), w / 2, 8, 8);
            n->age = (uint8_t)(o->age + (cbp != 0 || mv.x != 0 || mv.y != 0));
            n->mv = mv;
        }

        bool moved = mv.x != 0 || mv.y != 0;
        s->intraBefore = false;
        if(cbp == 0 && !moved && !edge)
        {
            s->skipped++;
            s->pred = (Vector){ 0, 0 };
            continue;
        }
        putSkipped(s);
        if(cbp != 0 && !moved)
        {
            put(&s->b, 1, 2);
            s->pred = (Vector){ 0, 0 };
        }
        else
        {
            put(&s->b, 1, cbp != 0 ? 1 : 3);
            putVector(&s->b, mv.x - s->pred.x, m->fCode);
            putVector(&s->b, mv.y - s->pred.y, m->fCode);
            s->pred = mv;
        }
        if(cbp == 0)
            continue;
        putCode(&s->b, cbpCode[cbp]);
        uint32_t c = size + y / 2 * (w / 2) + x / 2;
        for(int b = 0; b < 6; b++)
        {
            if(!(cbp & (32u >> b)))
                continue;
            int16_t *coef = s->coef;
            uint32_t rows = putCoefs(&s->b, s->q[b], s->mask[b], &m->inter, false, coef);
            const uint8_t *p = b < 4 ? s->predY + (b >> 1) * 128 + (b & 1) * 8 : s->predC[b - 4];
            uint8_t *d = b < 4 ? pic + (y + (uint32_t)(b >> 1) * 8) * w + x + (b & 1) * 8 : pic + c + (uint32_t)(b - 4) * (size / 4);
            uint32_t ps = b < 4 ? 16 : 8, ds = b < 4 ? w : w / 2;
            if(s->mask[b][0] == 0x80000000u && s->mask[b][1] == 0)
            {
                dcAdd(coef[0], p, ps, d, ds);
                coef[0] = 0;
            }
            else
                idctAdd(coef, rows, p, ps, d, ds);
        }
    }
    m->jobs[job].size = (uint32_t)(finishBits(&s->b) - m->jobs[job].start);
}

// ---------------------------------------------------------------------------

static size_t workSize(uint32_t w, uint32_t h, uint32_t cores)
{
    (void)cores;
    if(w != 240 || h == 0 || (h & 15) || h > 400)
        return 0;
    return sizeof(Mpeg1) + 2 * (w * h * 3 / 2);
}

static bool init(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    size_t need = workSize(w, h, env->cores);
    if(need == 0 || size < need || ((uintptr_t)work & 7))
        return false;
    Mpeg1 *m = work;
    memset(m, 0, sizeof(*m));
    m->env = *env;
    m->width = w;
    m->height = h;
    m->mbsX = w / 16;
    m->mbsY = h / 16;
    m->pic[0] = (uint8_t *)(m + 1);
    m->pic[1] = m->pic[0] + w * h * 3 / 2;
    return true;
}

// quantizer_scale with about the PSNR of jpeg.c at this quality. Not 1: levels end at 255, which cuts
// off strong edges (larger and worse than 2).
static uint32_t qualityScale(int quality)
{
    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    int s = quality < 50 ? 800 / quality : ((100 - quality) * 32 + 50) / 100;
    return s < 2 ? 2 : (s > 31 ? 31 : (uint32_t)s);
}

static uint8_t *putHeaders(Mpeg1 *m, uint8_t *out)
{
    Bits b = { out, 0, 32 };
    if(m->key)
    {
        put(&b, 1, 24);
        put(&b, 0xB3, 8);
        put(&b, m->width, 12);
        put(&b, m->height, 12);
        put(&b, 1, 4);        // square pixels
        put(&b, 8, 4);        // 60 pictures/s
        put(&b, 0x3FFFF, 18); // variable bit rate
        put(&b, 1, 1);
        put(&b, 1023, 10);    // buffer size
        put(&b, 0, 1);
        for(int t = 0; t < 2; t++)
        {
            put(&b, 1, 1);
            for(int k = 0; k < 64; k++)
                put(&b, matrixStep(t, k), 8);
        }
        finishBits(&b);
        b.buf = 0;
        b.room = 32;
        put(&b, 1, 24);
        put(&b, 0xB8, 8);
        put(&b, 1u << 12, 25); // time code 0 (with its marker bit)
        put(&b, 2, 2);         // closed
        finishBits(&b);
        b.buf = 0;
        b.room = 32;
    }
    put(&b, 1, 24);
    put(&b, 0, 8);
    put(&b, m->temporal, 10);
    put(&b, m->key ? 1 : 2, 3);
    put(&b, 0xFFFF, 16); // vbv_delay: variable bit rate
    if(!m->key)
        put(&b, m->fCode, 4); // half-pel vectors
    put(&b, 0, 1);
    return finishBits(&b);
}

static size_t encode(void *work, const CodecFrame *frame, int quality, bool key, uint8_t *out, size_t cap)
{
    Mpeg1 *m = work;
    if(frame->width != m->width || frame->height != m->height || frame->format > JPEG_FMT_RGBA4 ||
       ((uintptr_t)frame->fb & 3) || (frame->stride & 3) || cap < 256)
        return 0;
    m->frame = *frame;
    m->key = key || !m->valid;
    m->copyAll = false;
    m->valid = false;
    m->temporal = m->key ? 0 : (uint8_t)(m->temporal + 1);

    // Vector range and the most used vector, from the last picture's
    m->fCode = 2;
    m->global = (Vector){ 0, 0 };
    uint32_t n = m->mbsX * m->mbsY;
    if(!m->key)
    {
        int most = 0, votes = 0;
        for(uint32_t i = 0; i < n; i++)
        {
            Vector v = m->mb[m->cur ^ 1][i].mv;
            int a = v.x < 0 ? -v.x : v.x, b = v.y < 0 ? -v.y : v.y;
            most = a > most ? a : most;
            most = b > most ? b : most;
            if(a + b == 0)
                continue;
            if(votes == 0) // majority vote: one pass, no table
                m->global = v;
            votes += m->global.x == v.x && m->global.y == v.y ? 1 : (votes > 0 ? -1 : 1);
        }
        m->fCode = most == 0 ? 2 : (most <= 10 ? 1 : (most <= 26 ? 2 : 3));
    }

    for(uint32_t scale = qualityScale(quality);;)
    {
        setScale(m, scale);
        uint8_t *p = putHeaders(m, out);
        uint32_t cores = m->env.cores;
        m->numJobs = cores <= 1 ? 1 : (cores * 3 > MAX_JOBS ? MAX_JOBS : cores * 3);
        m->numJobs = m->numJobs > m->mbsY ? m->mbsY : m->numJobs;
        size_t room = cap - (size_t)(p - out);
        for(uint32_t i = 0; i < m->numJobs; i++)
        {
            m->jobs[i].start = p + room * i / m->numJobs;
            m->jobs[i].end = p + room * (i + 1) / m->numJobs;
        }
        if(m->numJobs == 1)
            encodeJob(m, 0);
        else
            m->env.run(m->env.user, encodeJob, m, m->numJobs);

        bool ok = true;
        for(uint32_t i = 0; i < m->numJobs; i++)
            ok &= m->jobs[i].size != 0;
        if(ok)
        {
            for(uint32_t i = 0; i < m->numJobs; i++)
            {
                if(p != m->jobs[i].start)
                    memmove(p, m->jobs[i].start, m->jobs[i].size);
                p += m->jobs[i].size;
            }
            m->cur ^= 1;
            m->valid = true;
            return (size_t)(p - out);
        }
        // Too large: once more with a coarser quantizer (the picture before is still there,
        // but parts of the one being built are not what `still` promises)
        if(scale >= 31)
            return 0;
        scale = scale * 2 > 31 ? 31 : scale * 2;
        m->copyAll = true;
    }
}

const Codec codecMpeg1 = { "mpeg1", workSize, init, encode };
