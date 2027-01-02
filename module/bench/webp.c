// WebP frames (lossy, i.e. VP8 key frames): a compact one-pass encoder for the ARM11.
//
// Packet, little-endian:
//   u8 kind     0 whole image, 1 changed blocks, 2 nothing changed (no more data)
//   u8 strips   n
//   u16 0
//   kind 1: bitmap of the 16x16 blocks that changed (15 per row, bit i = byte i / 8, bit i % 8),
//           (blocks + 7) / 8 bytes, and zeros up to a multiple of 4 bytes
//   n times:    u32 size, a WebP file of `size` bytes, zeros up to a multiple of 4. Strip i holds the
//               block rows [rows * i / n, rows * (i + 1) / n) of the image; size 0: nothing in it changed
// The viewer decodes each WebP and copies the blocks set in the bitmap (kind 0: all) from it to the same
// place of its image: unlike in the packed JPEGs, blocks are not moved. The other blocks of a strip hold
// no picture. They cost next to nothing (a skip flag), and those next to a changed block have about the
// right color: decoders interpolate the 4:2:0 color across block edges.
//
// Strips are independent images, so that each can be encoded on a core of its own.
//
// Encoder: per block the best of the 4 16x16 predictions by SAD (USADA8); if that is not good, the
// best of the 4 simple predictions for each 4x4 block. Coefficient probabilities are those of the last
// frame's statistics, so one pass is enough. No rate-distortion search.

#include <string.h>
#include "codec.h"
#include "../source/jpeg.h"
#include "third_party/libwebp/vp8_tables.h"

typedef uint32_t __attribute__((may_alias)) u32a;

#define INLINE static inline __attribute__((always_inline))
#define NOINLINE static __attribute__((noinline))
#ifdef T_PROFILE
#define PART NOINLINE
#else
#define PART static
#endif

// ---------------------------------------------------------------------------
// ARMv6 SIMD (C elsewhere)

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
#include <arm_acle.h>
INLINE uint32_t sadd16(uint32_t a, uint32_t b) { return (uint32_t)__sadd16((int16x2_t)a, (int16x2_t)b); }
INLINE uint32_t ssub16(uint32_t a, uint32_t b) { return (uint32_t)__ssub16((int16x2_t)a, (int16x2_t)b); }
INLINE uint32_t shadd16(uint32_t a, uint32_t b) { return (uint32_t)__shadd16((int16x2_t)a, (int16x2_t)b); }
INLINE uint32_t uhadd8(uint32_t a, uint32_t b) { return __uhadd8(a, b); }
INLINE uint32_t uqadd8(uint32_t a, uint32_t b) { return __uqadd8(a, b); }
INLINE uint32_t uqsub8(uint32_t a, uint32_t b) { return __uqsub8(a, b); }
INLINE uint32_t uqsub16(uint32_t a, uint32_t b) { return (uint32_t)__uqsub16((uint16x2_t)a, (uint16x2_t)b); }
INLINE uint32_t uxtb16(uint32_t a) { return __uxtb16(a); }
INLINE uint32_t uxtb16r8(uint32_t a) { return __uxtb16(__ror(a, 8)); }
INLINE uint32_t ror16(uint32_t a) { return __ror(a, 16); }
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t c) { return __usada8(a, b, c); }
INLINE int32_t smlad(uint32_t a, uint32_t b, int32_t c) { return __smlad((int16x2_t)a, (int16x2_t)b, c); }
INLINE int32_t smlabb(uint32_t a, uint32_t b, int32_t c) { return __smlabb((int32_t)a, (int32_t)b, c); }
INLINE int32_t smlatb(uint32_t a, uint32_t b, int32_t c) { return __smlatb((int32_t)a, (int32_t)b, c); }
INLINE int32_t smusd(uint32_t a, uint32_t b) { return __smusd((int16x2_t)a, (int16x2_t)b); }
INLINE uint32_t usat16(uint32_t a) { return (uint32_t)__usat16((int16x2_t)a, 8); }
INLINE int32_t smulwb(int32_t a, uint32_t b) { int32_t r; __asm__("smulwb %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
INLINE int32_t smulwt(int32_t a, uint32_t b) { int32_t r; __asm__("smulwt %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
INLINE uint32_t pkhbt(uint32_t lo, uint32_t hi) { uint32_t r; __asm__("pkhbt %0, %1, %2, lsl #16" : "=r"(r) : "r"(lo), "r"(hi)); return r; }
INLINE uint32_t pkhtb(uint32_t hi, uint32_t lo) { uint32_t r; __asm__("pkhtb %0, %1, %2, asr #16" : "=r"(r) : "r"(hi), "r"(lo)); return r; }
#else
INLINE int32_t lo16(uint32_t a) { return (int16_t)(a & 0xFFFF); }
INLINE int32_t hi16(uint32_t a) { return (int16_t)(a >> 16); }
INLINE uint32_t pack16(int32_t lo, int32_t hi) { return ((uint32_t)lo & 0xFFFF) | ((uint32_t)hi << 16); }
INLINE uint32_t sadd16(uint32_t a, uint32_t b) { return pack16(lo16(a) + lo16(b), hi16(a) + hi16(b)); }
INLINE uint32_t ssub16(uint32_t a, uint32_t b) { return pack16(lo16(a) - lo16(b), hi16(a) - hi16(b)); }
INLINE uint32_t shadd16(uint32_t a, uint32_t b) { return pack16((lo16(a) + lo16(b)) >> 1, (hi16(a) + hi16(b)) >> 1); }
INLINE uint32_t uhadd8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
        r |= ((((a >> i) & 0xFF) + ((b >> i) & 0xFF)) >> 1) << i;
    return r;
}
INLINE uint32_t uqadd8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
    {
        uint32_t s = ((a >> i) & 0xFF) + ((b >> i) & 0xFF);
        r |= (s > 255 ? 255 : s) << i;
    }
    return r;
}
INLINE uint32_t uqsub8(uint32_t a, uint32_t b)
{
    uint32_t r = 0;
    for(int i = 0; i < 32; i += 8)
    {
        uint32_t x = (a >> i) & 0xFF, y = (b >> i) & 0xFF;
        r |= (x > y ? x - y : 0) << i;
    }
    return r;
}
INLINE uint32_t uqsub16(uint32_t a, uint32_t b)
{
    uint32_t al = a & 0xFFFF, bl = b & 0xFFFF, ah = a >> 16, bh = b >> 16;
    return (al > bl ? al - bl : 0) | (ah > bh ? ah - bh : 0) << 16;
}
INLINE uint32_t uxtb16(uint32_t a) { return a & 0x00FF00FF; }
INLINE uint32_t uxtb16r8(uint32_t a) { return (a >> 8) & 0x00FF00FF; }
INLINE uint32_t ror16(uint32_t a) { return (a >> 16) | (a << 16); }
INLINE uint32_t usada8(uint32_t a, uint32_t b, uint32_t c)
{
    for(int i = 0; i < 32; i += 8)
    {
        int32_t d = (int32_t)((a >> i) & 0xFF) - (int32_t)((b >> i) & 0xFF);
        c += (uint32_t)(d < 0 ? -d : d);
    }
    return c;
}
INLINE int32_t smlad(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * lo16(b) + hi16(a) * hi16(b) + c; }
INLINE int32_t smlabb(uint32_t a, uint32_t b, int32_t c) { return lo16(a) * lo16(b) + c; }
INLINE int32_t smlatb(uint32_t a, uint32_t b, int32_t c) { return hi16(a) * lo16(b) + c; }
INLINE int32_t smusd(uint32_t a, uint32_t b) { return lo16(a) * lo16(b) - hi16(a) * hi16(b); }
INLINE int32_t sat8(int32_t v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }
INLINE uint32_t usat16(uint32_t a) { return pack16(sat8(lo16(a)), sat8(hi16(a))); }
INLINE int32_t smulwb(int32_t a, uint32_t b) { return (int32_t)(((int64_t)a * lo16(b)) >> 16); }
INLINE int32_t smulwt(int32_t a, uint32_t b) { return (int32_t)(((int64_t)a * hi16(b)) >> 16); }
INLINE uint32_t pkhbt(uint32_t lo, uint32_t hi) { return (lo & 0xFFFF) | (hi << 16); }
INLINE uint32_t pkhtb(uint32_t hi, uint32_t lo) { return (hi & 0xFFFF0000) | (lo >> 16); }
#endif

#define PACK16(lo, hi) (((uint32_t)(uint16_t)(int16_t)(lo)) | ((uint32_t)(uint16_t)(int16_t)(hi) << 16))
INLINE uint32_t pmul(int32_t c, uint32_t x) { return pkhbt((uint32_t)smulwb(c, x), (uint32_t)smulwt(c, x)); } // both lanes * c >> 16
INLINE uint32_t rd(const uint8_t *p) { return *(const u32a *)p; }
INLINE void wr(uint8_t *p, uint32_t v) { *(u32a *)p = v; }
INLINE uint32_t rhadd8(uint32_t a, uint32_t b) { return ~uhadd8(~a, ~b); } // (a + b + 1) >> 1

// ---------------------------------------------------------------------------

// Tuned on recordings of games (equal luma PSNR)
#ifndef T_LAMBDA
#define T_LAMBDA 10             // SAD worth 1/8 bit, 1/256 of the AC quantizer step
#endif
#ifndef T_FILTER
#define T_FILTER 150            // loop filter strength
#endif
#ifndef T_BIAS_Y
#define T_BIAS_Y 90             // rounding of AC coefficients, of 256
#endif
#ifndef T_BIAS_C
#define T_BIAS_C 105
#endif

#define MAX_STRIPS  3
#define MAX_MBX     15
#define MAX_MCUS    (MAX_MBX * 25)
#define MODES_CAP   0x3000      // partition 0 of a strip: header, probabilities and modes
#define MB_MAX_SIZE 0x2000      // room in the output that one block may need
#define FILE_HEADER 30          // RIFF, VP8 chunk and VP8 frame headers

#define S 32                    // row length of the block being built: 1 row above, 4 bytes to the left
#define Y0 (S + 4)

enum { M_DC, M_TM, M_VE, M_HE, M_RD, M_VR, M_LD, M_VL, M_HD, M_HU, NUM_MODES };
enum { MB_EMPTY, MB_COLOR, MB_CODED }; // not shown / not shown, next to a changed block / shown

typedef struct BoolWriter {     // the arithmetic coder of VP8
    uint8_t *p, *start;
    uint32_t low, range;
    int32_t count;              // bits in `low` beyond the next byte to write, -24..-1
} BoolWriter;

typedef struct Quant {
    uint16_t q[2], iq[2];       // [DC, AC]
    uint32_t bias[2];
    uint16_t zero[2];           // up to this, a coefficient becomes 0
} Quant;

typedef uint8_t Probs[4][8][3][11];

typedef struct Strip {
    struct Webp *w;
    const CodecFrame *f;
    uint8_t *out;
    size_t cap, size;           // size 0 after encoding: failed
    uint32_t row0, rows;        // block rows of the image
    bool used;
    BoolWriter modes, tokens;
    uint32_t coded, skipped;    // statistics for the skip probability
    uint8_t skipProb;
    uint8_t leftNz[12] __attribute__((aligned(4))), topNz[MAX_MBX][12] __attribute__((aligned(4))); // Y, U, V, Y2; 3 unused
    uint8_t leftMode[4] __attribute__((aligned(4))), topMode[MAX_MBX][4] __attribute__((aligned(4)));
    uint8_t topY[MAX_MBX * 16 + 4] __attribute__((aligned(4)));
    uint8_t topU[2][MAX_MBX * 8] __attribute__((aligned(4)));
    // The block being encoded: source, and reconstruction with the pixels around it
    uint8_t srcY[256] __attribute__((aligned(4))), srcC[2][64] __attribute__((aligned(4)));
    uint8_t y[S * 17] __attribute__((aligned(4))), c[2][S * 9] __attribute__((aligned(4)));
    int16_t level[25][16] __attribute__((aligned(4))); // zigzag order; 0..15 Y, 16..19 U, 20..23 V, 24 Y2
    int8_t last[25];            // last nonzero coefficient, -1: none
    uint8_t mode4[16];
    Probs probs;
    uint32_t stats[4][8][3][11]; // bits seen << 16 | ones
    uint8_t modeBuf[MODES_CAP];
} Strip;

typedef struct Webp {
    CodecEnv env;
    uint32_t width, height, strips;
    int quality;
    uint32_t qIndex, filter;
    Quant y1, y2, uv;
    uint32_t lambda;            // SAD per bit, 1/256
    uint32_t cur;
    uint32_t hash[2][MAX_MCUS];
    uint8_t type[MAX_MCUS];
    uint8_t modeCost[10][10][10]; // [above][left][mode], 1/8 bits
    bool full;
    Strip strip[MAX_STRIPS];
} Webp;

// ---------------------------------------------------------------------------
// Arithmetic coder

static void boolInit(BoolWriter *b, uint8_t *p)
{
    *b = (BoolWriter){ .p = p, .start = p, .low = 0, .range = 255, .count = -24 };
}

static __attribute__((noinline, cold)) void boolCarry(uint8_t *p)
{
    while(*--p == 0xFF) // never runs past the start: the first byte can't overflow
        *p = 0;
    ++*p;
}

INLINE void boolPut(BoolWriter *b, uint32_t bit, uint32_t prob)
{
    uint32_t split = 1 + (((b->range - 1) * prob) >> 8), range = split, low = b->low;
    if(bit)
    {
        low += split;
        range = b->range - split;
    }
    int32_t shift = __builtin_clz(range) - 24, count = b->count + shift;
    range <<= shift;
    if(count >= 0)
    {
        int32_t offset = shift - count;
        uint8_t *p = b->p;
        if((low << (offset - 1)) & 0x80000000u)
            boolCarry(p);
        *p = (uint8_t)(low >> (24 - offset));
        b->p = p + 1;
        low = (low << offset) & 0xFFFFFF;
        shift = count;
        count -= 8;
    }
    b->low = low << shift;
    b->range = range;
    b->count = count;
}

NOINLINE void boolBits(BoolWriter *b, uint32_t v, int n)
{
    while(n-- > 0)
        boolPut(b, v >> n & 1, 128);
}

static size_t boolFinish(BoolWriter *b)
{
    boolBits(b, 0, 32);
    return (size_t)(b->p - b->start);
}

// ---------------------------------------------------------------------------
// Color conversion: BT.601, 16..235 (what WebP uses). Averages 2x2 pixels for the color.

#define YC_R 8420
#define YC_G 16530
#define YC_B 3210
#define Y_BIAS ((16 << 15) + (1 << 14))
#define CB_R (-4860)
#define CB_G (-9540)
#define CB_B 14400
#define CR_R 14400
#define CR_G (-12058)
#define CR_B (-2342)
#define C_BIAS ((128 << 16) + (1 << 15)) // for sums of two

INLINE uint32_t lumaBgr4(uint32_t w0, uint32_t w1, uint32_t w2) // 4 pixels, see jpeg.c
{
    uint32_t e0 = uxtb16(w0), o0 = uxtb16r8(w0); // (B0, R0) (G0, B1)
    uint32_t e1 = uxtb16(w1), o1 = uxtb16r8(w1); // (G1, B2) (R1, G2)
    uint32_t e2 = uxtb16(w2), o2 = uxtb16r8(w2); // (R2, G3) (B3, R3)
    const uint32_t kBR = PACK16(YC_B, YC_R);
    uint32_t y0 = (uint32_t)smlabb(o0, YC_G, smlad(e0, kBR, Y_BIAS)) >> 15;
    uint32_t y1 = (uint32_t)smlatb(o0, YC_B, smlabb(e1, YC_G, smlabb(o1, YC_R, Y_BIAS))) >> 15;
    uint32_t y2 = (uint32_t)smlatb(e1, YC_B, smlatb(o1, YC_G, smlabb(e2, YC_R, Y_BIAS))) >> 15;
    uint32_t y3 = (uint32_t)smlatb(e2, YC_G, smlad(o2, kBR, Y_BIAS)) >> 15;
    return y0 | y1 << 8 | y2 << 16 | y3 << 24;
}

INLINE void chromaBgr4(uint32_t m0, uint32_t m1, uint32_t m2, uint8_t *u, uint8_t *v)
{
    uint32_t e0 = uxtb16(m0), o0 = uxtb16r8(m0);
    uint32_t e1 = uxtb16(m1), o1 = uxtb16r8(m1);
    uint32_t e2 = uxtb16(m2), o2 = uxtb16r8(m2);
    u[0] = (uint8_t)(smlabb(o1, (uint32_t)CB_R, smlabb(e1, (uint32_t)CB_G, smlad(o0, PACK16(CB_G, CB_B), smlad(e0, PACK16(CB_B, CB_R), C_BIAS)))) >> 16);
    u[1] = (uint8_t)(smlatb(o1, (uint32_t)CB_G, smlatb(e1, (uint32_t)CB_B, smlad(e2, PACK16(CB_R, CB_G), smlad(o2, PACK16(CB_B, CB_R), C_BIAS)))) >> 16);
    v[0] = (uint8_t)(smlabb(o1, (uint32_t)CR_R, smlabb(e1, (uint32_t)CR_G, smlad(o0, PACK16(CR_G, CR_B), smlad(e0, PACK16(CR_B, CR_R), C_BIAS)))) >> 16);
    v[1] = (uint8_t)(smlatb(o1, (uint32_t)CR_G, smlatb(e1, (uint32_t)CR_B, smlad(e2, PACK16(CR_R, CR_G), smlad(o2, PACK16(CR_B, CR_R), C_BIAS)))) >> 16);
}

INLINE uint32_t lumaRgba(uint32_t w) // bytes A, B, G, R
{
    return (uint32_t)smlatb(uxtb16(w), YC_G, smlad(uxtb16r8(w), PACK16(YC_B, YC_R), Y_BIAS)) >> 15;
}

INLINE uint32_t expand16(uint32_t v, uint32_t format) // a 16-bit pixel as RGBA8 (A = 0)
{
    uint32_t r, g, b;
    if(format == JPEG_FMT_RGB565)
    {
        r = v >> 11; g = v >> 5 & 0x3F; b = v & 0x1F;
        r = r << 3 | r >> 2; g = g << 2 | g >> 4; b = b << 3 | b >> 2;
    }
    else if(format == JPEG_FMT_RGB5A1)
    {
        r = v >> 11; g = v >> 6 & 0x1F; b = v >> 1 & 0x1F;
        r = r << 3 | r >> 2; g = g << 3 | g >> 2; b = b << 3 | b >> 2;
    }
    else
    {
        r = (v >> 12) * 17; g = (v >> 8 & 0xF) * 17; b = (v >> 4 & 0xF) * 17;
    }
    return r << 24 | g << 16 | b << 8;
}

NOINLINE void convertBgr8(Strip *s, const uint8_t *fb, uint32_t stride)
{
    const uint8_t *next = fb + 48;
    for(int y = 0; y < 16; y++)
    {
        __builtin_prefetch(next + (uint32_t)y * stride);
        __builtin_prefetch(next + (uint32_t)y * stride + 32);
    }
    uint8_t *d = s->srcY, *u = s->srcC[0], *v = s->srcC[1];
    for(int y = 0; y < 8; y++, d += 32, u += 8, v += 8, fb += 2 * stride)
    {
        const u32a *r0 = (const u32a *)fb, *r1 = (const u32a *)(fb + stride);
        for(int j = 0; j < 4; j++)
        {
            uint32_t a0 = r0[3 * j], a1 = r0[3 * j + 1], a2 = r0[3 * j + 2];
            uint32_t b0 = r1[3 * j], b1 = r1[3 * j + 1], b2 = r1[3 * j + 2];
            wr(d + 4 * j, lumaBgr4(a0, a1, a2));
            wr(d + 16 + 4 * j, lumaBgr4(b0, b1, b2));
            chromaBgr4(uhadd8(a0, b0), uhadd8(a1, b1), uhadd8(a2, b2), u + 2 * j, v + 2 * j);
        }
    }
}

INLINE void convert32(Strip *s, const uint8_t *fb, uint32_t stride, uint32_t format)
{
    const bool rgba8 = format == JPEG_FMT_RGBA8;
    const uint8_t *next = fb + (rgba8 ? 64 : 32);
    for(int y = 0; y < 16; y++)
    {
        __builtin_prefetch(next + (uint32_t)y * stride);
        if(rgba8)
            __builtin_prefetch(next + (uint32_t)y * stride + 32);
    }
    uint8_t *d = s->srcY, *u = s->srcC[0], *v = s->srcC[1];
    for(int y = 0; y < 8; y++, d += 32, u += 8, v += 8, fb += 2 * stride)
    {
        const uint8_t *r1 = fb + stride;
        for(int x = 0; x < 8; x++)
        {
            uint32_t a0, a1, b0, b1;
            if(rgba8)
            {
                a0 = rd(fb + 8 * x); a1 = rd(fb + 8 * x + 4);
                b0 = rd(r1 + 8 * x); b1 = rd(r1 + 8 * x + 4);
            }
            else
            {
                uint32_t a = rd(fb + 4 * x), b = rd(r1 + 4 * x);
                a0 = expand16(a & 0xFFFF, format); a1 = expand16(a >> 16, format);
                b0 = expand16(b & 0xFFFF, format); b1 = expand16(b >> 16, format);
            }
            d[2 * x] = (uint8_t)lumaRgba(a0);
            d[2 * x + 1] = (uint8_t)lumaRgba(a1);
            d[16 + 2 * x] = (uint8_t)lumaRgba(b0);
            d[17 + 2 * x] = (uint8_t)lumaRgba(b1);
            uint32_t m0 = uhadd8(a0, b0), m1 = uhadd8(a1, b1);
            uint32_t br = sadd16(uxtb16r8(m0), uxtb16r8(m1)), g = (m0 >> 16 & 0xFF) + (m1 >> 16 & 0xFF);
            u[x] = (uint8_t)(smlabb(g, (uint32_t)CB_G, smlad(br, PACK16(CB_B, CB_R), C_BIAS)) >> 16);
            v[x] = (uint8_t)(smlabb(g, (uint32_t)CR_G, smlad(br, PACK16(CR_B, CR_R), C_BIAS)) >> 16);
        }
    }
}

NOINLINE void convertRgba8(Strip *s, const uint8_t *fb, uint32_t stride) { convert32(s, fb, stride, JPEG_FMT_RGBA8); }
NOINLINE void convert565(Strip *s, const uint8_t *fb, uint32_t stride) { convert32(s, fb, stride, JPEG_FMT_RGB565); }
NOINLINE void convert5551(Strip *s, const uint8_t *fb, uint32_t stride) { convert32(s, fb, stride, JPEG_FMT_RGB5A1); }
NOINLINE void convert4444(Strip *s, const uint8_t *fb, uint32_t stride) { convert32(s, fb, stride, JPEG_FMT_RGBA4); }

// ---------------------------------------------------------------------------
// Transforms of 4x4 blocks

// Coefficients (row by row) of src - pred
NOINLINE void fdct(const uint8_t *src, uint32_t srcStride, const uint8_t *pred, int16_t *out)
{
    uint32_t e[4], o[4]; // columns 0, 2 and 1, 3
    for(int i = 0; i < 4; i++, src += srcStride, pred += S)
    {
        uint32_t a = rd(src), b = rd(pred);
        e[i] = ssub16(uxtb16(a), uxtb16(b));
        o[i] = ssub16(uxtb16r8(a), uxtb16r8(b));
    }
#define COLUMNS(r) do { \
        uint32_t a0 = sadd16(r[0], r[3]), a1 = sadd16(r[1], r[2]); \
        uint32_t a2 = ssub16(r[1], r[2]), a3 = ssub16(r[0], r[3]); \
        r[0] = sadd16(a0, a1); \
        r[2] = ssub16(a0, a1); \
        r[1] = sadd16(pmul(8 * 35472, a2), pmul(8 * 85632, a3)); \
        r[3] = ssub16(pmul(8 * 35472, a3), pmul(8 * 85632, a2)); \
    } while(0)
    COLUMNS(e);
    COLUMNS(o);
#undef COLUMNS
#define ROW(i, shift) do { /* rows 0 and 2 are not scaled by 8 yet */ \
        uint32_t x = ror16(o[i]);                              /* (c3, c1) */ \
        uint32_t sum = sadd16(e[i], x), dif = ssub16(e[i], x); /* (c0 + c3, c1 + c2), (c0 - c3, c2 - c1) */ \
        out[4 * i] = (int16_t)(smlad(sum, PACK16(1, 1), (1 << (shift)) >> 1) >> (shift)); \
        out[4 * i + 2] = (int16_t)((smusd(sum, PACK16(1, 1)) + ((1 << (shift)) >> 1)) >> (shift)); \
        out[4 * i + 1] = (int16_t)(smlad(dif, PACK16(5352, -2217), 1 << (11 + (shift))) >> (12 + (shift))); \
        out[4 * i + 3] = (int16_t)(smlad(dif, PACK16(2217, 5352), 1 << (11 + (shift))) >> (12 + (shift))); \
    } while(0)
    ROW(0, 1);
    ROW(1, 4);
    ROW(2, 1);
    ROW(3, 4);
#undef ROW
}

INLINE uint32_t asr3(uint32_t a) { return shadd16(shadd16(shadd16(a, 0), 0), 0); }

// dst = clip(dst + inverse transform); exactly as decoders do it
NOINLINE void idctAdd(const int16_t *in, uint8_t *dst)
{
    const u32a *c = (const u32a *)in;
    uint32_t t[2][4]; // [columns 0, 1 / 2, 3][row]
    for(int i = 0; i < 2; i++)
    {
        uint32_t r0 = c[i], r1 = c[2 + i], r2 = c[4 + i], r3 = c[6 + i];
        uint32_t a = sadd16(r0, r2), b = ssub16(r0, r2);
        uint32_t m = ssub16(pmul(35468, r1), sadd16(pmul(20091, r3), r3));
        uint32_t d = sadd16(sadd16(pmul(20091, r1), r1), pmul(35468, r3));
        t[i][0] = sadd16(a, d);
        t[i][1] = sadd16(b, m);
        t[i][2] = ssub16(b, m);
        t[i][3] = ssub16(a, d);
    }
    for(int y = 0; y < 4; y += 2, dst += 2 * S)
    {
        uint32_t c0 = pkhbt(t[0][y], t[0][y + 1]), c1 = pkhtb(t[0][y + 1], t[0][y]); // columns, 2 rows each
        uint32_t c2 = pkhbt(t[1][y], t[1][y + 1]), c3 = pkhtb(t[1][y + 1], t[1][y]);
        c0 = sadd16(c0, PACK16(4, 4));
        uint32_t a = sadd16(c0, c2), b = ssub16(c0, c2);
        uint32_t m = ssub16(pmul(35468, c1), sadd16(pmul(20091, c3), c3));
        uint32_t d = sadd16(sadd16(pmul(20091, c1), c1), pmul(35468, c3));
        uint32_t o0 = sadd16(a, d), o1 = sadd16(b, m), o2 = ssub16(b, m), o3 = ssub16(a, d);
        uint32_t p = rd(dst), q = rd(dst + S);
        wr(dst, usat16(sadd16(uxtb16(p), asr3(pkhbt(o0, o2)))) | usat16(sadd16(uxtb16r8(p), asr3(pkhbt(o1, o3)))) << 8);
        wr(dst + S, usat16(sadd16(uxtb16(q), asr3(pkhtb(o2, o0)))) | usat16(sadd16(uxtb16r8(q), asr3(pkhtb(o3, o1)))) << 8);
    }
}

INLINE uint32_t addAll(uint32_t px, int32_t d) // 4 pixels + d, clipped; |d| < 256
{
    return d >= 0 ? uqadd8(px, (uint32_t)d * 0x01010101u) : uqsub8(px, (uint32_t)-d * 0x01010101u);
}

INLINE void dcAdd(int32_t dc, uint8_t *dst)
{
    int32_t d = (dc + 4) >> 3;
    if(d == 0)
        return;
    d = d > 255 ? 255 : (d < -255 ? -255 : d);
    for(int y = 0; y < 4; y++)
        wr(dst + y * S, addAll(rd(dst + y * S), d));
}

// ---------------------------------------------------------------------------
// Quantization

static void quantInit(Quant *q, uint32_t dc, uint32_t ac, uint32_t biasDc, uint32_t biasAc)
{
    q->q[0] = (uint16_t)dc;
    q->q[1] = (uint16_t)ac;
    for(int i = 0; i < 2; i++)
    {
        q->iq[i] = (uint16_t)((1u << 17) / q->q[i]);
        q->bias[i] = (i ? biasAc : biasDc) << 9; // of 256
        q->zero[i] = (uint16_t)(((1u << 17) - 1 - q->bias[i]) / q->iq[i]);
    }
}

static const uint8_t zigzagPos[16] = { 0, 1, 5, 6, 2, 4, 7, 12, 3, 8, 11, 13, 9, 10, 14, 15 }; // index -> position

// Returns the position of the last nonzero level, -1 if none. c becomes the dequantized coefficients.
NOINLINE int quantBlock(int16_t *__restrict c, int16_t *__restrict level, const Quant *__restrict q, int first)
{
    int last = -1;
    u32a *cw = (u32a *)c, *lw = (u32a *)level;
    lw[0] = 0; lw[1] = 0; lw[2] = 0; lw[3] = 0; lw[4] = 0; lw[5] = 0; lw[6] = 0; lw[7] = 0;
#define LEVEL(j, v_, k, zero) ({ /* returns the dequantized value */ \
        int32_t v = (v_), s = v >> 31, r_ = 0; \
        uint32_t a = (uint32_t)((v ^ s) - s); \
        if(a > (zero)) \
        { \
            uint32_t l = (a * q->iq[k] + q->bias[k]) >> 17; \
            if(__builtin_expect(l > 2047, 0)) \
                l = 2047; \
            int pos = zigzagPos[j]; \
            level[pos] = (int16_t)(((int32_t)l ^ s) - s); \
            r_ = ((int32_t)(l * q->q[k]) ^ s) - s; \
            last = pos > last ? pos : last; \
        } \
        r_; })
    const uint32_t z = q->zero[1], add = z * 0x10001u, range = 2 * add;
    uint32_t pair = cw[0];
    int32_t d0 = first ? 0 : LEVEL(0, (int16_t)pair, 0, q->zero[0]);
    cw[0] = pkhbt((uint32_t)d0, (uint32_t)LEVEL(1, (int32_t)pair >> 16, 1, z));
#pragma GCC unroll 1
    for(int i = 1; i < 8; i++)
    {
        pair = cw[i];
        // Pairs with |c| <= zero need no more than this test
        if(uqsub16(sadd16(pair, add), range) != 0)
        {
            int32_t lo = LEVEL(2 * i, (int16_t)pair, 1, z);
            pair = pkhbt((uint32_t)lo, (uint32_t)LEVEL(2 * i + 1, (int32_t)pair >> 16, 1, z));
        }
        else
            pair = 0;
        cw[i] = pair;
    }
#undef LEVEL
    return last;
}

// The 16x16 predictions' DCs: another transform, quantization, and back into dc[]
PART int codeY2(int16_t *dc, int16_t *level, const Quant *q)
{
    int32_t t[16];
    int16_t c[16];
    for(int i = 0; i < 4; i++)
    {
        int32_t a0 = dc[4 * i] + dc[4 * i + 2], a1 = dc[4 * i + 1] + dc[4 * i + 3];
        int32_t a2 = dc[4 * i + 1] - dc[4 * i + 3], a3 = dc[4 * i] - dc[4 * i + 2];
        t[4 * i] = a0 + a1; t[4 * i + 1] = a3 + a2; t[4 * i + 2] = a3 - a2; t[4 * i + 3] = a0 - a1;
    }
    for(int i = 0; i < 4; i++)
    {
        int32_t a0 = t[i] + t[8 + i], a1 = t[4 + i] + t[12 + i], a2 = t[4 + i] - t[12 + i], a3 = t[i] - t[8 + i];
        c[i] = (int16_t)((a0 + a1) >> 1); c[4 + i] = (int16_t)((a3 + a2) >> 1);
        c[8 + i] = (int16_t)((a3 - a2) >> 1); c[12 + i] = (int16_t)((a0 - a1) >> 1);
    }
    int last = quantBlock(c, level, q, 0);
    if(last < 0)
    {
        memset(dc, 0, 32);
        return last;
    }
    for(int i = 0; i < 4; i++)
    {
        int32_t a0 = c[i] + c[12 + i], a1 = c[4 + i] + c[8 + i], a2 = c[4 + i] - c[8 + i], a3 = c[i] - c[12 + i];
        t[i] = a0 + a1; t[8 + i] = a0 - a1; t[4 + i] = a3 + a2; t[12 + i] = a3 - a2;
    }
    for(int i = 0; i < 4; i++)
    {
        int32_t d = t[4 * i] + 3, a0 = d + t[4 * i + 3], a1 = t[4 * i + 1] + t[4 * i + 2];
        int32_t a2 = t[4 * i + 1] - t[4 * i + 2], a3 = d - t[4 * i + 3];
        dc[4 * i] = (int16_t)((a0 + a1) >> 3); dc[4 * i + 1] = (int16_t)((a3 + a2) >> 3);
        dc[4 * i + 2] = (int16_t)((a0 - a1) >> 3); dc[4 * i + 3] = (int16_t)((a3 - a2) >> 3);
    }
    return last;
}

// ---------------------------------------------------------------------------
// Coefficients -> bits

INLINE int putCoeffsT(BoolWriter *bw, Probs probs, uint32_t stats[4][8][3][11], int type, int ctx, int n,
                      const int16_t *level, int last, const bool count)
{
    static const uint8_t bands[17] = { 0, 1, 2, 3, 6, 4, 5, 6, 6, 6, 6, 6, 6, 6, 6, 7, 0 };
    BoolWriter b = *bw; // in registers
    const uint8_t *p = probs[type][n][ctx];
    uint32_t *st = stats[type][n][ctx];
#define TOKEN(node, bit) ({ \
        uint32_t v_ = (bit); \
        if(count) \
        { \
            uint32_t c_ = st[node]; \
            if(__builtin_expect(c_ >= 0xFFFE0000u, 0)) \
                c_ = (c_ >> 1) & 0x7FFF7FFFu; \
            st[node] = c_ + 0x10000u + v_; \
        } \
        boolPut(&b, v_, p[node]); \
        v_; })
#define NEXT(c) (p = probs[type][bands[n]][c], st = stats[type][bands[n]][c])
    if(!TOKEN(0, last >= n))
    {
        *bw = b;
        return 0;
    }
    for(;;)
    {
        int32_t c = level[n++];
        if(!TOKEN(1, c != 0))
        {
            NEXT(0);
            continue;
        }
        uint32_t v = (uint32_t)(c < 0 ? -c : c);
        if(!TOKEN(2, v > 1))
            NEXT(1);
        else
        {
            if(!TOKEN(3, v > 4))
            {
                if(TOKEN(4, v != 2))
                    TOKEN(5, v == 4);
            }
            else if(!TOKEN(6, v > 10))
            {
                if(!TOKEN(7, v > 6))
                    boolPut(&b, v == 6, 159);
                else
                {
                    boolPut(&b, v >= 9, 165);
                    boolPut(&b, !(v & 1), 145);
                }
            }
            else
            {
                static const uint8_t extra[4][12] = {
                    { 173, 148, 140 }, { 176, 155, 140, 135 }, { 180, 157, 141, 134, 130 },
                    { 254, 254, 243, 230, 196, 177, 153, 140, 133, 130, 129 },
                };
                uint32_t cat = v < 19 ? 0 : (v < 35 ? 1 : (v < 67 ? 2 : 3));
                uint32_t bits = cat == 3 ? 11 : 3 + cat;
                TOKEN(8, cat >> 1);
                TOKEN(9 + (cat >> 1), cat & 1);
                v -= 3 + (8u << cat);
                for(uint32_t i = 0; i < bits; i++)
                    boolPut(&b, v >> (bits - 1 - i) & 1, extra[cat][i]);
            }
            NEXT(2);
        }
        boolPut(&b, c < 0, 128);
        if(n == 16 || !TOKEN(0, n <= last))
            break;
    }
#undef TOKEN
#undef NEXT
    *bw = b;
    return 1;
}

typedef int PutCoeffs(BoolWriter *bw, Probs probs, uint32_t stats[4][8][3][11], int type, int ctx, int n,
                      const int16_t *level, int last);

NOINLINE int putCoeffs(BoolWriter *bw, Probs probs, uint32_t stats[4][8][3][11], int type, int ctx, int n,
                       const int16_t *level, int last)
{
    return putCoeffsT(bw, probs, stats, type, ctx, n, level, last, false);
}

NOINLINE int putCoeffsCount(BoolWriter *bw, Probs probs, uint32_t stats[4][8][3][11], int type, int ctx, int n,
                            const int16_t *level, int last)
{
    return putCoeffsT(bw, probs, stats, type, ctx, n, level, last, true);
}

// The last frame's statistics -> this frame's probabilities, where that pays for sending them
static void updateProbs(Strip *s)
{
    const uint8_t *def = &vp8CoeffProbs[0][0][0][0], *upd = &vp8CoeffUpdate[0][0][0][0];
    uint8_t *p = &s->probs[0][0][0][0];
    uint32_t *st = &s->stats[0][0][0][0];
    BoolWriter *b = &s->modes;
    for(uint32_t i = 0; i < sizeof(Probs); i++)
    {
        uint32_t total = st[i] >> 16, ones = st[i] & 0xFFFF, old = def[i], best = old;
        if(total > 8)
        {
            uint32_t zeros = total - ones, n = (255 * zeros + total / 2) / total;
            n = n < 1 ? 1 : n;
            uint32_t costOld = zeros * vp8EntropyCost[old] + ones * vp8EntropyCost[255 - old] + vp8EntropyCost[upd[i]];
            uint32_t costNew = zeros * vp8EntropyCost[n] + ones * vp8EntropyCost[255 - n] + vp8EntropyCost[255 - upd[i]] + 8 * 256;
            if(costNew < costOld)
                best = n;
        }
        p[i] = (uint8_t)best;
        boolPut(b, best != old, upd[i]);
        if(best != old)
            boolBits(b, best, 8);
        st[i] = (st[i] >> 2) & 0x3FFF3FFFu; // old frames fade
    }
}

// ---------------------------------------------------------------------------
// Prediction

// The best of four predictions for a 4x4 block, written to dst. Returns SAD * 256 + mode cost. (The six
// diagonal ones save only 1-2% of the bytes and need as much time as the rest of the encoder's decisions.)
NOINLINE uint32_t predict4(const uint8_t *src, uint8_t *dst, const uint8_t *cost, uint32_t lambda, int *modeOut, uint32_t *sadOut)
{
    const uint8_t *top = dst - S;
    uint32_t s0 = rd(src), s1 = rd(src + 16), s2 = rd(src + 32), s3 = rd(src + 48);
    uint32_t above = rd(top), x = top[-1], l0 = dst[-1], l1 = dst[S - 1], l2 = dst[2 * S - 1], l3 = dst[3 * S - 1];

    uint32_t dc = ((usada8(above, 0, 4) + l0 + l1 + l2 + l3) >> 3) * 0x01010101u;
    uint32_t sad = usada8(s0, dc, usada8(s1, dc, usada8(s2, dc, usada8(s3, dc, 0))));
    uint32_t best = sad * 256 + cost[M_DC] * lambda, bestSad = sad;
    int mode = M_DC;

    // Smoothed rows / columns
    uint32_t ve = rhadd8(uhadd8(above << 8 | x, above >> 8 | (uint32_t)top[4] << 24), above);
    sad = usada8(s0, ve, usada8(s1, ve, usada8(s2, ve, usada8(s3, ve, 0))));
    uint32_t k = sad * 256 + cost[M_VE] * lambda;
    if(k < best) { best = k; bestSad = sad; mode = M_VE; }

    uint32_t h0 = ((x + 2 * l0 + l1 + 2) >> 2) * 0x01010101u, h1 = ((l0 + 2 * l1 + l2 + 2) >> 2) * 0x01010101u;
    uint32_t h2 = ((l1 + 2 * l2 + l3 + 2) >> 2) * 0x01010101u, h3 = ((l2 + 3 * l3 + 2) >> 2) * 0x01010101u;
    sad = usada8(s0, h0, usada8(s1, h1, usada8(s2, h2, usada8(s3, h3, 0))));
    k = sad * 256 + cost[M_HE] * lambda;
    if(k < best) { best = k; bestSad = sad; mode = M_HE; }

    uint32_t t0 = addAll(above, (int32_t)(l0 - x)), t1 = addAll(above, (int32_t)(l1 - x));
    uint32_t t2 = addAll(above, (int32_t)(l2 - x)), t3 = addAll(above, (int32_t)(l3 - x));
    sad = usada8(s0, t0, usada8(s1, t1, usada8(s2, t2, usada8(s3, t3, 0))));
    k = sad * 256 + cost[M_TM] * lambda;
    if(k < best) { best = k; bestSad = sad; mode = M_TM; }
    else if(mode == M_DC) t0 = t1 = t2 = t3 = dc;
    else if(mode == M_VE) t0 = t1 = t2 = t3 = ve;
    else { t0 = h0; t1 = h1; t2 = h2; t3 = h3; }
    wr(dst, t0);
    wr(dst + S, t1);
    wr(dst + 2 * S, t2);
    wr(dst + 3 * S, t3);
    *modeOut = mode;
    *sadOut = bestSad;
    return best;
}

INLINE uint32_t sumBytes(const uint8_t *p, int n)
{
    uint32_t r = 0;
    for(int i = 0; i < n; i += 4)
        r = usada8(rd(p + i), 0, r);
    return r;
}

// The value of a DC prediction (n = 16 or 8)
INLINE uint32_t dcValue(const uint8_t *dst, int n, bool haveTop, bool haveLeft)
{
    uint32_t t = 0, l = 0;
    if(haveTop)
        t = sumBytes(dst - S, n);
    if(haveLeft)
        for(int i = 0; i < n; i++)
            l += dst[i * S - 1];
    if(!haveTop && !haveLeft)
        return 128;
    if(!haveTop)
        t = l;
    if(!haveLeft)
        l = t;
    return (t + l + (uint32_t)n) >> (n == 16 ? 5 : 4);
}

// SADs of the 4 whole-block predictions, added to sad[]. Looks at every other row, counted twice.
INLINE void sadWhole(const uint8_t *src, const uint8_t *dst, int n, uint32_t dc, uint32_t sad[4])
{
    const uint8_t *top = dst - S;
    uint32_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    int32_t tl = top[-1];
    dc *= 0x01010101u;
    for(int y = 1; y < n; y += 2)
    {
        const uint8_t *r = src + y * n;
        uint32_t left = dst[y * S - 1], h = left * 0x01010101u;
        int32_t d = (int32_t)left - tl;
        uint32_t up = d > 0 ? (uint32_t)d * 0x01010101u : 0, down = d < 0 ? (uint32_t)-d * 0x01010101u : 0;
#pragma GCC unroll 4
        for(int x = 0; x < n; x += 4)
        {
            uint32_t w = rd(r + x), a = rd(top + x);
            s0 = usada8(w, dc, s0);
            s2 = usada8(w, a, s2);
            s3 = usada8(w, h, s3);
            s1 = usada8(w, uqsub8(uqadd8(a, up), down), s1);
        }
    }
    sad[0] += 2 * s0; sad[1] += 2 * s1; sad[2] += 2 * s2; sad[3] += 2 * s3;
}

INLINE void predictWhole(uint8_t *dst, int n, int mode, uint32_t dc)
{
    const uint8_t *top = dst - S;
    int32_t tl = top[-1];
    for(int y = 0; y < n; y++)
    {
        uint8_t *d = dst + y * S;
        for(int x = 0; x < n; x += 4)
        {
            uint32_t v = mode == M_DC ? dc * 0x01010101u : mode == M_VE ? rd(top + x)
                       : mode == M_HE ? d[-1] * 0x01010101u : addAll(rd(top + x), d[-1] - tl);
            wr(d + x, v);
        }
    }
}

// Residual of a predicted 4x4 block: sum of differences; its SAD in *sad
INLINE int32_t difference(const uint8_t *src, uint32_t srcStride, const uint8_t *pred, uint32_t *sad)
{
    uint32_t a = 0, b = 0, d = 0;
    for(int i = 0; i < 4; i++, src += srcStride, pred += S)
    {
        uint32_t x = rd(src), y = rd(pred);
        a = usada8(x, 0, a);
        b = usada8(y, 0, b);
        d = usada8(x, y, d);
    }
    *sad = d;
    return (int32_t)(a - b);
}

// No AC coefficient can exceed 0.86 * SAD, no DC SAD / 2
INLINE bool allZero(uint32_t sad, const Quant *q)
{
    return sad * 7 <= q->zero[1] * 8u && sad <= q->zero[0] * 2u;
}

// Predicts and codes the block's luma 4x4 by 4x4. false: would cost more than `limit`.
PART bool codeLuma4(Strip *s, uint32_t mbx, uint32_t limit)
{
    const Webp *w = s->w;
    uint32_t total = 0;
    uint8_t modes[4] __attribute__((aligned(4)));
    wr(modes, rd(s->topMode[mbx]));
    // Blocks at the right edge use the pixels above the next 16x16 block, all four
    uint32_t right = rd(s->y + Y0 - S + 16);
    for(int i = 1; i < 4; i++)
        wr(s->y + Y0 - S + 16 + 4 * i * S, right);
    for(int i = 0; i < 16; i++)
    {
        int x = i & 3, y = i >> 2;
        int left = x ? s->mode4[i - 1] : s->leftMode[y], mode;
        const uint8_t *src = s->srcY + y * 64 + x * 4;
        uint8_t *dst = s->y + Y0 + y * 4 * S + x * 4;
        uint32_t sad;
        total += predict4(src, dst, w->modeCost[modes[x]][left], w->lambda, &mode, &sad);
        if(total > limit)
            return false;
        s->mode4[i] = modes[x] = (uint8_t)mode;
        s->last[i] = -1;
        if(allZero(sad, &w->y1))
            continue;
        int16_t c[16] __attribute__((aligned(4)));
        fdct(src, 16, dst, c);
        int last = quantBlock(c, s->level[i], &w->y1, 0);
        s->last[i] = (int8_t)last;
        if(last > 0)
            idctAdd(c, dst);
        else if(last == 0)
            dcAdd(c[0], dst);
    }
    return true;
}

PART void codeLuma16(Strip *s, int mode, uint32_t dcv)
{
    const Webp *w = s->w;
    int16_t dc[16], c[16][16] __attribute__((aligned(4)));
    predictWhole(s->y + Y0, 16, mode, dcv);
    for(int i = 0; i < 16; i++)
    {
        const uint8_t *src = s->srcY + (i >> 2) * 64 + (i & 3) * 4, *dst = s->y + Y0 + (i >> 2) * 4 * S + (i & 3) * 4;
        uint32_t sad;
        int32_t sum = difference(src, 16, dst, &sad);
        s->last[i] = -1;
        if(sad * 7 <= w->y1.zero[1] * 8u)
        {
            dc[i] = (int16_t)((8 * sum + 7) >> 4);
            continue;
        }
        fdct(src, 16, dst, c[i]);
        dc[i] = c[i][0];
        s->last[i] = (int8_t)quantBlock(c[i], s->level[i], &w->y1, 1);
    }
    s->last[24] = (int8_t)codeY2(dc, s->level[24], &w->y2);
    for(int i = 0; i < 16; i++)
    {
        uint8_t *dst = s->y + Y0 + (i >> 2) * 4 * S + (i & 3) * 4;
        if(s->last[i] > 0)
        {
            c[i][0] = dc[i];
            idctAdd(c[i], dst);
        }
        else
            dcAdd(dc[i], dst);
    }
}

PART int codeChroma(Strip *s, bool haveTop, bool haveLeft)
{
    const Webp *w = s->w;
    uint32_t sad[4] = { 0, 0, 0, 0 }, dcv[2];
    for(int k = 0; k < 2; k++)
    {
        dcv[k] = dcValue(s->c[k] + Y0, 8, haveTop, haveLeft);
        sadWhole(s->srcC[k], s->c[k] + Y0, 8, dcv[k], sad);
    }
    static const uint8_t bits[4] = { 1, 3, 2, 3 };
    int mode = 0;
    uint32_t best = ~0u;
    for(int m = 0; m < 4; m++)
    {
        uint32_t k = sad[m] * 256 + bits[m] * 8 * w->lambda;
        if(k < best)
        {
            best = k;
            mode = m;
        }
    }
    for(int k = 0; k < 2; k++)
    {
        predictWhole(s->c[k] + Y0, 8, mode, dcv[k]);
        for(int i = 0; i < 4; i++)
        {
            int b = 16 + 4 * k + i;
            const uint8_t *src = s->srcC[k] + (i >> 1) * 32 + (i & 1) * 4;
            uint8_t *dst = s->c[k] + Y0 + (i >> 1) * 4 * S + (i & 1) * 4;
            uint32_t d = usada8(rd(src), rd(dst), usada8(rd(src + 8), rd(dst + S),
                         usada8(rd(src + 16), rd(dst + 2 * S), usada8(rd(src + 24), rd(dst + 3 * S), 0))));
            s->last[b] = -1;
            if(allZero(d, &w->uv))
                continue;
            int16_t c[16] __attribute__((aligned(4)));
            fdct(src, 8, dst, c);
            int last = quantBlock(c, s->level[b], &w->uv, 0);
            s->last[b] = (int8_t)last;
            if(last > 0)
                idctAdd(c, dst);
            else if(last == 0)
                dcAdd(c[0], dst);
        }
    }
    return mode;
}

// Color of a block that is not shown: only its average per 4x4, on a DC prediction
static void codeChromaRough(Strip *s, bool haveTop, bool haveLeft)
{
    const Quant *q = &s->w->uv;
    for(int k = 0; k < 2; k++)
    {
        predictWhole(s->c[k] + Y0, 8, M_DC, dcValue(s->c[k] + Y0, 8, haveTop, haveLeft));
        for(int i = 0; i < 4; i++)
        {
            int b = 16 + 4 * k + i;
            uint8_t *dst = s->c[k] + Y0 + (i >> 1) * 4 * S + (i & 1) * 4;
            uint32_t d;
            int32_t v = (8 * difference(s->srcC[k] + (i >> 1) * 32 + (i & 1) * 4, 8, dst, &d) + 7) >> 4, n = v >> 31;
            uint32_t l = ((uint32_t)((v ^ n) - n) * q->iq[0] + q->bias[0]) >> 17;
            s->last[b] = -1;
            if(l == 0)
                continue;
            memset(s->level[b], 0, 32);
            s->level[b][0] = (int16_t)(((int32_t)l ^ n) - n);
            s->last[b] = 0;
            dcAdd(s->level[b][0] * q->q[0], dst);
        }
    }
}

// ---------------------------------------------------------------------------
// Blocks

INLINE void putMode4(BoolWriter *b, int m, const uint8_t *p)
{
    boolPut(b, m != M_DC, p[0]);
    if(m == M_DC)
        return;
    boolPut(b, m != M_TM, p[1]);
    if(m == M_TM)
        return;
    boolPut(b, m != M_VE, p[2]);
    if(m == M_VE)
        return;
    boolPut(b, m >= M_LD, p[3]);
    if(m < M_LD)
    {
        boolPut(b, m != M_HE, p[4]);
        if(m != M_HE)
            boolPut(b, m != M_RD, p[5]);
        return;
    }
    boolPut(b, m != M_LD, p[6]);
    if(m == M_LD)
        return;
    boolPut(b, m != M_VL, p[7]);
    if(m != M_VL)
        boolPut(b, m != M_HD, p[8]);
}

PART void putModes(Strip *s, uint32_t mbx, int mode16, int modeC, bool skip)
{
    BoolWriter b = s->modes;
    boolPut(&b, skip, s->skipProb);
    boolPut(&b, mode16 >= 0, 145);
    if(mode16 >= 0)
    {
        bool tmOrH = mode16 == M_TM || mode16 == M_HE;
        boolPut(&b, tmOrH, 156);
        boolPut(&b, tmOrH ? mode16 == M_TM : mode16 == M_VE, tmOrH ? 128 : 163);
        wr(s->topMode[mbx], (uint32_t)mode16 * 0x01010101u);
        wr(s->leftMode, (uint32_t)mode16 * 0x01010101u);
    }
    else
    {
        uint8_t *top = s->topMode[mbx];
        for(int i = 0; i < 16; i++)
        {
            int x = i & 3, left = x ? s->mode4[i - 1] : s->leftMode[i >> 2];
            putMode4(&b, s->mode4[i], vp8ModeProbs[top[x]][left]);
            top[x] = s->mode4[i];
        }
        for(int y = 0; y < 4; y++)
            s->leftMode[y] = s->mode4[4 * y + 3];
    }
    boolPut(&b, modeC != M_DC, 142);
    if(modeC != M_DC)
    {
        boolPut(&b, modeC != M_VE, 114);
        if(modeC != M_VE)
            boolPut(&b, modeC != M_HE, 183);
    }
    s->modes = b;
}

PART void putLevels(Strip *s, uint32_t mbx, bool whole, PutCoeffs *put)
{
    uint8_t *top = s->topNz[mbx], *left = s->leftNz;
    BoolWriter *b = &s->tokens;
    if(whole)
        top[8] = left[8] = (uint8_t)put(b, s->probs, s->stats, 1, top[8] + left[8], 0, s->level[24], s->last[24]);
    for(int i = 0; i < 16; i++)
    {
        int x = i & 3, y = i >> 2;
        top[x] = left[y] = (uint8_t)put(b, s->probs, s->stats, whole ? 0 : 3, top[x] + left[y], whole, s->level[i], s->last[i]);
    }
    for(int i = 0; i < 8; i++)
    {
        int x = 4 + (i >> 2) * 2 + (i & 1), y = 4 + (i >> 2) * 2 + (i >> 1 & 1);
        top[x] = left[y] = (uint8_t)put(b, s->probs, s->stats, 2, top[x] + left[y], 0, s->level[16 + i], s->last[16 + i]);
    }
}

// The pixels around the block: VP8 has 127 above and 129 to the left of the image
PART void setEdges(Strip *s, uint32_t mbx, uint32_t row, uint32_t mbsX)
{
    uint8_t *y = s->y + Y0;
    for(int i = -1; i < 16; i++)
        y[i * S - 1] = mbx ? y[i * S + 15] : 129;
    for(int k = 0; k < 2; k++)
        for(int i = -1; i < 8; i++)
            s->c[k][Y0 + i * S - 1] = mbx ? s->c[k][Y0 + i * S + 7] : 129;
    if(row == 0)
    {
        memset(y - S - 1, 127, 21);
        for(int k = 0; k < 2; k++)
            memset(s->c[k] + Y0 - S - 1, 127, 9);
        return;
    }
    const uint8_t *t = s->topY + mbx * 16;
    for(int i = 0; i < 16; i += 4)
        wr(y - S + i, rd(t + i));
    wr(y - S + 16, mbx + 1 < mbsX ? rd(t + 16) : t[15] * 0x01010101u);
    for(int k = 0; k < 2; k++)
        for(int i = 0; i < 8; i += 4)
            wr(s->c[k] + Y0 - S + i, rd(s->topU[k] + mbx * 8 + i));
}

PART void keepEdges(Strip *s, uint32_t mbx)
{
    for(int i = 0; i < 16; i += 4)
        wr(s->topY + mbx * 16 + i, rd(s->y + Y0 + 15 * S + i));
    for(int k = 0; k < 2; k++)
        for(int i = 0; i < 8; i += 4)
            wr(s->topU[k] + mbx * 8 + i, rd(s->c[k] + Y0 + 7 * S + i));
}

static void encodeBlock(Strip *s, uint32_t mbx, uint32_t row, uint32_t mbsX, int type)
{
    const Webp *w = s->w;
    const CodecFrame *f = s->f;
    const bool haveTop = row > 0, haveLeft = mbx > 0;
    setEdges(s, mbx, row, mbsX);
    if(type != MB_EMPTY)
    {
        const uint8_t *fb = f->fb + (s->row0 + row) * 16 * f->stride + mbx * 16 * jpegBytesPerPixel(f->format);
        switch(f->format)
        {
            case JPEG_FMT_BGR8:   convertBgr8(s, fb, f->stride); break;
            case JPEG_FMT_RGBA8:  convertRgba8(s, fb, f->stride); break;
            case JPEG_FMT_RGB565: convert565(s, fb, f->stride); break;
            case JPEG_FMT_RGB5A1: convert5551(s, fb, f->stride); break;
            default:              convert4444(s, fb, f->stride); break;
        }
    }

    uint32_t dc = dcValue(s->y + Y0, 16, haveTop, haveLeft);
    int mode16 = M_DC, modeC = M_DC;
    if(type == MB_CODED)
    {
        uint32_t sad[4] = { 0, 0, 0, 0 }, best = ~0u;
        sadWhole(s->srcY, s->y + Y0, 16, dc, sad);
        static const uint8_t bits[4] = { 2, 3, 2, 3 };
        for(int m = 0; m < 4; m++)
        {
            uint32_t k = sad[m] * 256 + bits[m] * 8 * w->lambda;
            if(k < best)
            {
                best = k;
                mode16 = m;
            }
        }
        // All of it below what the quantizer keeps: no point in looking further
        if(sad[mode16] > w->y1.zero[1] * 4u && codeLuma4(s, mbx, best))
            mode16 = -1;
        else
            codeLuma16(s, mode16, dc);
        modeC = codeChroma(s, haveTop, haveLeft);
    }
    else
    {
        predictWhole(s->y + Y0, 16, M_DC, dc);
        for(int i = 0; i < 25; i++)
            s->last[i] = -1;
        if(type == MB_COLOR)
            codeChromaRough(s, haveTop, haveLeft);
        else
            for(int k = 0; k < 2; k++)
                predictWhole(s->c[k] + Y0, 8, M_DC, dcValue(s->c[k] + Y0, 8, haveTop, haveLeft));
    }

    bool skip = mode16 < 0 || s->last[24] < 0;
    for(int i = 0; i < 24 && skip; i++)
        skip = s->last[i] < 0;
    putModes(s, mbx, mode16, modeC, skip);
    s->coded++;
    if(skip)
    {
        s->skipped++;
        uint8_t *t = s->topNz[mbx], *l = s->leftNz;
        wr(t, 0); wr(t + 4, 0);
        wr(l, 0); wr(l + 4, 0);
        if(mode16 >= 0) // the others have no Y2: that context stays
            t[8] = l[8] = 0;
    }
    else
        putLevels(s, mbx, mode16 >= 0, row & 1 ? putCoeffs : putCoeffsCount); // every other row is enough
    keepEdges(s, mbx);
}

static uint8_t *put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
    return p + 4;
}

static void stripJob(void *arg, uint32_t index)
{
    Webp *w = arg;
    Strip *s = &w->strip[index];
    s->size = 0;
    if(!s->used)
        return;
    uint32_t mbsX = w->width / 16;
    boolInit(&s->modes, s->modeBuf);
    BoolWriter *b = &s->modes;
    boolBits(b, 0, 3);                  // color space, clamping, no segments
    boolBits(b, 0, 1);                  // normal loop filter
    boolBits(b, w->full ? w->filter : 0, 6);
    boolBits(b, 0, 3 + 1 + 2);          // sharpness, no deltas, 1 partition
    boolBits(b, w->qIndex, 7);
    boolBits(b, 0, 5 + 1);              // no quantizer deltas, probabilities only for this frame
    updateProbs(s);
    uint32_t n = s->coded;
    s->skipProb = (uint8_t)(n ? 1 + (n - s->skipped) * 253 / n : 200);
    s->coded = s->skipped = 0;
    boolBits(b, 1, 1);
    boolBits(b, s->skipProb, 8);

    memset(s->topNz, 0, sizeof(s->topNz));
    memset(s->topMode, M_DC, sizeof(s->topMode));
    uint8_t *tokens = s->out + FILE_HEADER + MODES_CAP, *end = s->out + s->cap;
    boolInit(&s->tokens, tokens);
    for(uint32_t row = 0; row < s->rows; row++)
    {
        memset(s->leftNz, 0, sizeof(s->leftNz));
        memset(s->leftMode, M_DC, sizeof(s->leftMode));
        for(uint32_t x = 0; x < mbsX; x++)
        {
            if(end - s->tokens.p < MB_MAX_SIZE || s->modeBuf + MODES_CAP - s->modes.p < 128)
                return;
            encodeBlock(s, x, row, mbsX, w->full ? MB_CODED : w->type[(s->row0 + row) * mbsX + x]);
        }
    }
    size_t size0 = boolFinish(&s->modes), size1 = boolFinish(&s->tokens);

    uint32_t vp8 = (uint32_t)(10 + size0 + size1), height = s->rows * 16;
    uint8_t *p = s->out;
    memcpy(p, "RIFF", 4);
    put32(p + 4, 4 + 8 + ((vp8 + 1) & ~1u));
    memcpy(p + 8, "WEBPVP8 ", 8);
    put32(p + 16, vp8);
    put32(p + 20, 1u << 4 | (uint32_t)size0 << 5); // key frame, shown; the 4th byte is overwritten
    p[23] = 0x9D; p[24] = 0x01; p[25] = 0x2A;
    p[26] = (uint8_t)w->width; p[27] = (uint8_t)(w->width >> 8);
    p[28] = (uint8_t)height; p[29] = (uint8_t)(height >> 8);
    memcpy(p + FILE_HEADER, s->modeBuf, size0);
    memmove(p + FILE_HEADER + size0, tokens, size1);
    size_t size = FILE_HEADER + size0 + size1;
    if(size & 1)
        p[size++] = 0;
    s->size = size;
}

// ---------------------------------------------------------------------------

// Quantizer (0 best, 127) with about the luma PSNR of jpeg.c at qualities 0, 5 .. 100
static const uint8_t qualityIndex[21] = {
    127, 127, 110, 94, 82, 73, 66, 61, 57, 53, 48, 43, 38, 33, 29, 24, 18, 13, 8, 4, 0
};

static void setQuality(Webp *w, int quality)
{
    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    w->quality = quality;
    uint32_t i = (uint32_t)quality / 5, r = (uint32_t)quality % 5;
    uint32_t q = r ? (qualityIndex[i] * (5 - r) + qualityIndex[i + 1] * r + 2) / 5 : qualityIndex[i];
    w->qIndex = q;
    uint32_t dc = vp8DcQuant[q], ac = vp8AcQuant[q];
    quantInit(&w->y1, dc, ac, 96, T_BIAS_Y);
    quantInit(&w->y2, dc * 2, vp8Y2AcQuant[q], 96, 108);
    quantInit(&w->uv, vp8DcQuant[q > 117 ? 117 : q], ac, 110, T_BIAS_C);
    w->lambda = ac * T_LAMBDA; // per 1/8 bit
    uint32_t f = (ac >> 2) * T_FILTER / 256;
    w->filter = f < 2 ? 0 : (f > 63 ? 63 : f);
}

static size_t workSize(uint32_t w, uint32_t h, uint32_t cores)
{
    (void)cores;
    return w == 240 && h >= 48 && h <= 400 && h % 16 == 0 ? sizeof(Webp) : 0;
}

static bool init(void *work, size_t size, uint32_t width, uint32_t height, const CodecEnv *env)
{
    Webp *w = work;
    if(size < sizeof(Webp) || workSize(width, height, 1) == 0)
        return false;
    memset(w, 0, sizeof(*w));
    w->env = *env;
    w->width = width;
    w->height = height;
    w->strips = env->cores < 1 ? 1 : (env->cores > MAX_STRIPS ? MAX_STRIPS : env->cores);
    for(uint32_t i = 0; i < w->strips; i++)
    {
        Strip *s = &w->strip[i];
        uint32_t rows = height / 16;
        s->w = w;
        s->row0 = rows * i / w->strips;
        s->rows = rows * (i + 1) / w->strips - s->row0;
    }
    for(int a = 0; a < 10; a++)
        for(int l = 0; l < 10; l++)
        {
            const uint8_t *p = vp8ModeProbs[a][l];
            uint32_t c0[9], c1[9];
            for(int i = 0; i < 9; i++)
            {
                c0[i] = vp8EntropyCost[p[i]];
                c1[i] = vp8EntropyCost[255 - p[i]];
            }
            uint32_t c[10], t = c1[0] + c1[1] + c1[2];
            c[M_DC] = c0[0];
            c[M_TM] = c1[0] + c0[1];
            c[M_VE] = c1[0] + c1[1] + c0[2];
            c[M_HE] = t + c0[3] + c0[4];
            c[M_RD] = t + c0[3] + c1[4] + c0[5];
            c[M_VR] = t + c0[3] + c1[4] + c1[5];
            c[M_LD] = t + c1[3] + c0[6];
            c[M_VL] = t + c1[3] + c1[6] + c0[7];
            c[M_HD] = t + c1[3] + c1[6] + c1[7] + c0[8];
            c[M_HU] = t + c1[3] + c1[6] + c1[7] + c1[8];
            for(int i = 0; i < 10; i++)
                w->modeCost[a][l][i] = (uint8_t)(c[i] / 32 > 255 ? 255 : c[i] / 32);
        }
    return true;
}

static size_t encode(void *work, const CodecFrame *f, int quality, bool key, uint8_t *out, size_t cap)
{
    Webp *w = work;
    uint32_t mbsX = w->width / 16, mbsY = w->height / 16, n = mbsX * mbsY, changed = n;
    if(cap < 1024 || ((uintptr_t)f->fb & 3) || (f->stride & 3) || f->format > JPEG_FMT_RGBA4)
        return 0;
    if(quality != w->quality)
        setQuality(w, quality);

    uint32_t *now = w->hash[w->cur], *before = w->hash[w->cur ^ 1];
    jpegMcuHashes(f->fb, f->format, f->stride, f->width, f->height, now);
    w->cur ^= 1;
    memset(out, 0, 4);
    uint8_t *p = out + 4;
    if(!key)
    {
        changed = 0;
        for(uint32_t i = 0; i < n; i++)
        {
            bool c = now[i] != before[i];
            w->type[i] = c ? MB_CODED : MB_EMPTY;
            changed += c;
        }
        if(changed == 0)
        {
            out[0] = 2;
            return 4;
        }
    }
    w->full = changed == n;
    if(!w->full)
    {
        uint32_t map = ((n + 7) / 8 + 3) & ~3u;
        out[0] = 1;
        memset(p, 0, map);
        for(uint32_t i = 0; i < n; i++)
            if(w->type[i] == MB_CODED)
            {
                p[i / 8] |= (uint8_t)(1u << (i % 8));
                uint32_t x = i % mbsX, y = i / mbsX;
                for(uint32_t yy = y ? y - 1 : 0; yy <= y + 1 && yy < mbsY; yy++)
                    for(uint32_t xx = x ? x - 1 : 0; xx <= x + 1 && xx < mbsX; xx++)
                        if(w->type[yy * mbsX + xx] == MB_EMPTY)
                            w->type[yy * mbsX + xx] = MB_COLOR;
            }
        p += map;
    }
    out[1] = (uint8_t)w->strips;

    size_t each = ((cap - (size_t)(p - out)) / w->strips) & ~(size_t)3;
    if(each < 4 + FILE_HEADER + MODES_CAP + MB_MAX_SIZE)
        return 0;
    for(uint32_t i = 0; i < w->strips; i++)
    {
        Strip *s = &w->strip[i];
        s->f = f;
        s->out = p + i * each + 4;
        s->cap = each - 8;
        s->used = w->full;
        for(uint32_t k = s->row0 * mbsX; k < (s->row0 + s->rows) * mbsX && !s->used; k++)
            s->used = w->type[k] == MB_CODED;
    }
    if(w->strips > 1)
        w->env.run(w->env.user, stripJob, w, w->strips);
    else
        stripJob(w, 0);
    for(uint32_t i = 0; i < w->strips; i++)
    {
        Strip *s = &w->strip[i];
        if(s->used && s->size == 0)
            return 0;
        memmove(p + 4, s->out, s->size); // strip 0 is in place already
        put32(p, (uint32_t)s->size);
        p += 4 + s->size;
        while((p - out) & 3)
            *p++ = 0;
    }
    return (size_t)(p - out);
}

const Codec codecWebp = { "webp", workSize, init, encode };
