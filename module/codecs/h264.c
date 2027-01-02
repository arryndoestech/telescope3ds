// H.264 (constrained baseline) for the comparison: the syntax, tables and mode costs of minih264
// (third_party/minih264), with the macroblock loop rewritten for the New 3DS's ARM11:
//
//  - macroblocks whose pixels did not change are not converted, searched or copied at all
//  - the framebuffer is converted to YUV one macroblock at a time, in the L1 cache
//  - one reference picture, updated in place: reconstructed macroblocks wait in a few rows
//    (`Slice.rows`) until no later macroblock can refer to the old pixels. Vectors reach 29 pixels
//    up and down for that, which is also enough to keep the slices of several cores apart
//  - P16x16 and skip, intra 16x16 (4x4 too in key frames), full-pel diamond search; the quarter-pel
//    position comes from the SADs around the best full-pel one and is checked once
//  - constant quantizer, no deblocking filter
//
// Packets: Annex B, key frames with SPS and PPS. No reordering (POC type 2), one reference picture.

#include <string.h>
#include "codec.h"

// The color conversion and the SIMD helpers of the JPEG encoder (its functions are static)
#define jpegInit            h264UnusedJpegInit
#define jpegInitChroma      h264UnusedJpegInitChroma
#define jpegEncode          h264UnusedJpegEncode
#define jpegMcuHashes       h264UnusedJpegMcuHashes
#define jpegBytesPerPixel   h264UnusedJpegBytesPerPixel
#include "../source/jpeg.c"

#ifndef NDEBUG
#define NDEBUG // assert() would bring in stdio
#endif

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
#define ARM_OP2(name) static inline uint32_t name(uint32_t a, uint32_t b) \
    { uint32_t r; __asm__(#name " %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
ARM_OP2(shadd16)
ARM_OP2(qadd16)
ARM_OP2(uadd8)
static inline uint32_t usada8(uint32_t a, uint32_t b, uint32_t c)
{
    uint32_t r;
    __asm__("usada8 %0, %1, %2, %3" : "=r"(r) : "r"(a), "r"(b), "r"(c));
    return r;
}
static inline int32_t smulbt(int32_t a, uint32_t b) { int32_t r; __asm__("smulbt %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
static inline int32_t smultt(uint32_t a, uint32_t b) { int32_t r; __asm__("smultt %0, %1, %2" : "=r"(r) : "r"(a), "r"(b)); return r; }
#define ARM_UXTAB16(name, rotation) static inline uint32_t name(uint32_t a, uint32_t b) \
    { uint32_t r; __asm__("uxtab16 %0, %1, %2" rotation : "=r"(r) : "r"(a), "r"(b)); return r; }
ARM_UXTAB16(uxtab16, "")
ARM_UXTAB16(uxtab16r8, ", ror #8")
#define USAT16(bits, x) ({ uint32_t r_; __asm__("usat16 %0, %1, %2" : "=r"(r_) : "I"(bits), "r"(x)); r_; })
#else
static inline uint32_t shadd16(uint32_t a, uint32_t b) { return pack16((lo16(a) + lo16(b)) >> 1, (hi16(a) + hi16(b)) >> 1); }
static inline int32_t smulbt(int32_t a, uint32_t b) { return lo16((uint32_t)a) * hi16(b); }
static inline int32_t smultt(uint32_t a, uint32_t b) { return hi16(a) * hi16(b); }
static inline uint32_t uxtab16(uint32_t a, uint32_t b) { return pack16(lo16(a) + (int32_t)(b & 0xFF), hi16(a) + (int32_t)(b >> 16 & 0xFF)); }
static inline uint32_t uxtab16r8(uint32_t a, uint32_t b) { return uxtab16(a, b >> 8); }
static inline int32_t sat16(int32_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : v); }
static inline uint32_t qadd16(uint32_t a, uint32_t b) { return pack16(sat16(lo16(a) + lo16(b)), sat16(hi16(a) + hi16(b))); }
static inline uint32_t usada8(uint32_t a, uint32_t b, uint32_t c)
{
    for(int i = 0; i < 32; i += 8)
    {
        int d = (int)((a >> i) & 0xFF) - (int)((b >> i) & 0xFF);
        c += (uint32_t)(d < 0 ? -d : d);
    }
    return c;
}
static inline int32_t usatc(int32_t v, int32_t max) { return v < 0 ? 0 : (v > max ? max : v); }
#define USAT16(bits, x) pack16(usatc(lo16(x), (1 << (bits)) - 1), usatc(hi16(x), (1 << (bits)) - 1))
#endif

static inline int pix_sad_4(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3,
                            uint32_t x0, uint32_t x1, uint32_t x2, uint32_t x3)
{
    return (int)usada8(r3, x3, usada8(r2, x2, usada8(r1, x1, usada8(r0, x0, 0))));
}

#include "third_party/minih264/minih264_core.h"

typedef uint32_t __attribute__((may_alias, aligned(1))) u32u; 
// Four bytes at any address: the ARM11 can, but some compilers would load them one by one
static inline uint32_t load32(const void *p)
{
#if defined(__arm__) && !defined(__thumb__)
    uint32_t r;
    __asm__("ldr %0, %1" : "=r"(r) : "m"(*(const u32u *)p));
    return r;
#else
    return *(const u32u *)p;
#endif
}

// Keeps a constant in a register: the compiler would build it from two immediates every time
#if defined(__arm__)
#define HIDE(x) __asm__("" : "+r"(x))
#else
#define HIDE(x) (void)(x)
#endif

#define MAX_SLICES  4
#define MAX_MBY     25
#define MBX         15
#define GUARD       16          // around the reference picture, luma
#define REF_STRIDE  (MBX * 16 + 2 * GUARD)
#define REFC_STRIDE (REF_STRIDE / 2)
#define MV_MAX_Y    29          // full pixels: + 3 for the 6-tap filter = two macroblock rows
#define DELAY       2           // rows of macroblocks that wait for the next ones
#define ROW_SIZE    (MBX * 384)
#define ROW_STRIDE  (MBX * 16)
#define ROWS        (DELAY + (DELAY + 1)) // the slice's first rows (needed by the slice above), then a ring
#define SLICE_GAP   1024        // free bytes in front of each slice's data, for the escape bytes
#define MB_MAX_BYTES 1600       // > 384 coefficients of up to 28 bits + headers
#define PIC_INIT_QP 26
#define QP_MIN      10          // minih264's tables begin here
#define QP_MAX      48

typedef union
{
    struct { int16_t x, y; };
    uint32_t u32;
} Mv; // quarter pixels

#define MV_INTRA 0x8000u

typedef struct
{
    _Alignas(4) uint16_t qdat[8]; // as in minih264: 3 pairs of multipliers, rounding inter, intra
    uint16_t thr[2][3];         // a 4x4 / 8x8 block of smaller coefficients (by class) is dropped
} Quant;

// Work memory of one macroblock. The DC arrays must be right in front of the blocks (minih264).
typedef struct
{
    _Alignas(8) pix_t inp[256], inpC[128];  // the source; U and V side by side, 16 bytes per row
    pix_t pred[2][256], predC[128];
    int16_t dcy[16];
    quant_t qy[16];
    int16_t dcu[16];
    quant_t qu[4];
    int16_t dcv[16];
    quant_t qv[4];
    int16_t quantDc[16], quantDcU[4], quantDcV[4];
    // neighbours, loaded for intra prediction only
    uint16_t maskY[16], maskC[2][4]; // quantize4x4's results
    pix_t left[32];             // Y, U, V
    pix_t top[16 + 8 + 8 + 4];  // Y, U, V, the 4 luma pixels to the right
    pix_t topLeft;
} Scratch;

typedef struct Enc Enc;

typedef struct
{
    Scratch s;
    _Alignas(8) pix_t rows[ROWS][ROW_SIZE]; // per row of macroblocks: Y, then rows of U and V side by side
    Enc *e;
    bs_t bs[1];
    uint8_t *out, *outEnd;
    uint32_t outBytes;          // 0: no room
    uint32_t firstRow, endRow;
    uint32_t waiting;           // rows not yet in the reference picture (bit: row)
    uint32_t coded[MAX_MBY];    // macroblocks of the row that changed the picture (bit: column)
    int qpPrev, skipRun;
    Mv mvTop[MBX + 1], mvLeft, mvTopLeft;
    uint8_t nnzTop[MBX][8], nnzLeft[8];
    uint32_t mode4Top[MBX], mode4Left;
    int8_t mode4[16];
} Slice;

struct Enc
{
    CodecEnv env;
    uint32_t width, mby, cores, slices;
    bool needKey, key;
    uint32_t frameNum, idrId;
    int qp, qpTables;           // qpTables: qp * 2 + key of `quant`
    Quant quant[2];
    const CodecFrame *frame;
    pix_t *ref[3];
    uint32_t hash[MBX * MAX_MBY];
    uint8_t mbQp[MBX * MAX_MBY]; // quantizer the block was last coded with
    Mv mvLast[MBX * MAX_MBY];
    uint32_t rowCost[MAX_MBY];  // of the last frame, to give every core as much work
    pix_t *refMem;
    Slice *slice;
};

// ---------------------------------------------------------------------------
// Pixels

// The same function as in jpeg.c, over one macroblock. Reading the pixels twice (the conversion
// follows when they changed) costs little: they are in the L1 cache by then.
static inline uint32_t blockHash(const CodecFrame *f, const uint8_t *src, uint32_t bpp)
{
    uint32_t h = MCU_HASH_SEED, words = 4 * bpp, stride = f->stride;
    for(uint32_t y = 0; y < 8; y++, src += 2 * stride)
    {
        const u32a *a = (const u32a *)src, *b = (const u32a *)(src + stride);
        __builtin_prefetch(src + 2 * stride);
        __builtin_prefetch(src + 3 * stride);
        for(uint32_t k = 0; k < words; k += 4)
        {
            h = hashStep(h, a[k], b[k]);
            h = hashStep(h, a[k + 1], b[k + 1]);
            h = hashStep(h, a[k + 2], b[k + 2]);
            h = hashStep(h, a[k + 3], b[k + 3]);
        }
    }
    return h;
}

// 4 luma pixels as bytes. The weights add up to 32769 / 32768: no result is over 255.
#define Y8_BIAS 16384
static inline __attribute__((always_inline)) uint32_t luma4Bgr8(uint32_t w0, uint32_t w1, uint32_t w2)
{
    uint32_t e0 = uxtb16(w0), o0 = uxtb16r8(w0); // (B0, R0) (G0, B1)
    uint32_t e1 = uxtb16(w1), o1 = uxtb16r8(w1); // (G1, B2) (R1, G2)
    uint32_t e2 = uxtb16(w2), o2 = uxtb16r8(w2); // (R2, G3) (B3, R3)
    const uint32_t kBR = PACK16(YC_B, YC_R);
    uint32_t y0 = (uint32_t)smlabb(o0, YC_G, smlad(e0, kBR, Y8_BIAS)) >> 15;
    uint32_t y1 = (uint32_t)smlatb(o0, YC_B, smlabb(e1, YC_G, smlabb(o1, YC_R, Y8_BIAS))) >> 15;
    uint32_t y2 = (uint32_t)smlatb(e1, YC_B, smlatb(o1, YC_G, smlabb(e2, YC_R, Y8_BIAS))) >> 15;
    uint32_t y3 = (uint32_t)smlatb(e2, YC_G, smlad(o2, kBR, Y8_BIAS)) >> 15;
    return y0 | y1 << 8 | y2 << 16 | y3 << 24;
}

static inline uint32_t luma1Rgba8(uint32_t w)
{
    return (uint32_t)smlatb(uxtb16(w), YC_G, smlad(uxtb16r8(w), PACK16(YC_B, YC_R), Y8_BIAS)) >> 15;
}

// Two pairs of signed 16-bit chroma values to 4 bytes
static inline uint32_t chromaBytes(uint32_t a, uint32_t b)
{
    a = USAT16(8, sadd16(a, 0x00800080u));
    b = USAT16(8, sadd16(b, 0x00800080u));
    return pkhbt(a | a >> 8, b | b >> 8);
}

// As convertMcuBgr8 and convertMcuRgba8 of jpeg.c, but straight to bytes and without the hash
static __attribute__((noinline)) void loadBgr8(const uint8_t *src, uint32_t stride, Scratch *s)
{
    pix4_t *dy = (pix4_t *)s->inp, *dc = (pix4_t *)s->inpC;
    for(uint32_t y = 0; y < 8; y++, src += 2 * stride, dy += 8, dc += 4)
    {
        const u32a *r0 = (const u32a *)src, *r1 = (const u32a *)(src + stride);
        for(uint32_t j = 0; j < 2; j++)
        {
            u32a cb[2], cr[2];
#pragma GCC unroll 2
            for(uint32_t k = 0; k < 2; k++, r0 += 3, r1 += 3)
            {
                uint32_t a0 = r0[0], a1 = r0[1], a2 = r0[2], b0 = r1[0], b1 = r1[1], b2 = r1[2];
                dy[2 * j + k] = luma4Bgr8(a0, a1, a2);
                dy[2 * j + k + 4] = luma4Bgr8(b0, b1, b2);
                chromaBgr4(uhadd8(a0, b0), uhadd8(a1, b1), uhadd8(a2, b2), &cb[k], &cr[k]);
            }
            dc[j] = chromaBytes(cb[0], cb[1]);
            dc[j + 2] = chromaBytes(cr[0], cr[1]);
        }
    }
}

static __attribute__((noinline)) void loadRgba8(const uint8_t *src, uint32_t stride, Scratch *s)
{
    pix4_t *dy = (pix4_t *)s->inp, *dc = (pix4_t *)s->inpC;
    for(uint32_t y = 0; y < 8; y++, src += 2 * stride, dy += 8, dc += 4)
    {
        const u32a *r0 = (const u32a *)src, *r1 = (const u32a *)(src + stride);
        for(uint32_t j = 0; j < 2; j++)
        {
            uint32_t cb[2], cr[2];
            for(uint32_t k = 0; k < 2; k++, r0 += 4, r1 += 4)
            {
                uint32_t a0 = r0[0], a1 = r0[1], a2 = r0[2], a3 = r0[3], b0 = r1[0], b1 = r1[1], b2 = r1[2], b3 = r1[3];
                dy[2 * j + k] = luma1Rgba8(a0) | luma1Rgba8(a1) << 8 | luma1Rgba8(a2) << 16 | luma1Rgba8(a3) << 24;
                dy[2 * j + k + 4] = luma1Rgba8(b0) | luma1Rgba8(b1) << 8 | luma1Rgba8(b2) << 16 | luma1Rgba8(b3) << 24;
                uint32_t m = uhadd8(uhadd8(a0, b0), uhadd8(a1, b1)), n = uhadd8(uhadd8(a2, b2), uhadd8(a3, b3));
                uint32_t br = uxtb16r8(m), ag = uxtb16(m), br2 = uxtb16r8(n), ag2 = uxtb16(n);
                cb[k] = pkhbt((uint32_t)(smlatb(ag, (uint32_t)CB_G, smlad(br, PACK16(CB_B, CB_R), 1 << 14)) >> 15),
                              (uint32_t)(smlatb(ag2, (uint32_t)CB_G, smlad(br2, PACK16(CB_B, CB_R), 1 << 14)) >> 15));
                cr[k] = pkhbt((uint32_t)(smlatb(ag, (uint32_t)CR_G, smlad(br, PACK16(CR_B, CR_R), 1 << 14)) >> 15),
                              (uint32_t)(smlatb(ag2, (uint32_t)CR_G, smlad(br2, PACK16(CR_B, CR_R), 1 << 14)) >> 15));
            }
            dc[j] = chromaBytes(cb[0], cb[1]);
            dc[j + 2] = chromaBytes(cr[0], cr[1]);
        }
    }
}

static inline pix_t clip255(int32_t v)
{
#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
    return (pix_t)__usat(v, 8);
#else
    return (pix_t)(v < 0 ? 0 : v > 255 ? 255 : v);
#endif
}

// As convertMcu16 of jpeg.c, straight to bytes: four pixels of two rows at a time
static inline __attribute__((always_inline)) void loadRgb16(const uint8_t *src, uint32_t stride, Scratch *s, uint32_t format)
{
#define FIX16(v) ((int32_t)((v) * 2048 + 0.5))
    const double rb = format == JPEG_FMT_RGBA4 ? 17.0 : 255.0 / 31, g6 = format == JPEG_FMT_RGB565 ? 255.0 / 63 : rb;
    const uint32_t shiftR = format == JPEG_FMT_RGBA4 ? 12 : 11;
    const uint32_t shiftG = format == JPEG_FMT_RGB565 ? 5 : format == JPEG_FMT_RGB5A1 ? 6 : 8;
    const uint32_t shiftB = format == JPEG_FMT_RGB565 ? 0 : format == JPEG_FMT_RGB5A1 ? 1 : 4;
    const uint32_t maskRb = format == JPEG_FMT_RGBA4 ? 0x000F000F : 0x001F001F;
    const uint32_t maskG = format == JPEG_FMT_RGB565 ? 0x003F003F : maskRb;
    const uint32_t kRG = PACK16(FIX16(0.299 * rb), FIX16(0.587 * g6)), kB = (uint32_t)FIX16(0.114 * rb);
    const uint32_t kCb = PACK16((int32_t)(0.564 / 4 * rb * 8192 + 0.5), -(int32_t)(0.564 / 4 * 8192 + 0.5));
    const uint32_t kCr = PACK16((int32_t)(0.713 / 4 * rb * 8192 + 0.5), -(int32_t)(0.713 / 4 * 8192 + 0.5));
    const int32_t biasY = 1024, biasC = 4096 + (128 << 13);
#undef FIX16
    pix4_t *d = (pix4_t *)s->inp;
    pix_t *c = s->inpC;
    for(int y = 0; y < 8; y++, src += 2 * stride - 32, d += 4, c += 8)
        for(int x = 0; x < 4; x++, src += 8, d++, c++)
        {
            uint32_t sumR[2], sumB[2], sumY = 0;
            for(int row = 0; row < 2; row++)
            {
                const u32a *p = (const u32a *)(src + (row ? stride : 0));
                uint32_t a = p[0], b = p[1];
                uint32_t r = (a >> shiftR) & maskRb, g = (a >> shiftG) & maskG, bl = (a >> shiftB) & maskRb;
                int32_t y0 = smlabb(r, kRG, smlabt(g, kRG, smlabb(bl, kB, biasY)));
                int32_t y1 = smlatb(r, kRG, smlatt(g, kRG, smlatb(bl, kB, biasY)));
                sumR[0] = row ? sumR[0] + r : r;
                sumB[0] = row ? sumB[0] + bl : bl;
                r = (b >> shiftR) & maskRb, g = (b >> shiftG) & maskG, bl = (b >> shiftB) & maskRb;
                int32_t y2 = smlabb(r, kRG, smlabt(g, kRG, smlabb(bl, kB, biasY)));
                int32_t y3 = smlatb(r, kRG, smlatt(g, kRG, smlatb(bl, kB, biasY)));
                sumR[1] = row ? sumR[1] + r : r;
                sumB[1] = row ? sumB[1] + bl : bl;
                uint32_t even = pkhtbAsr11((uint32_t)y2 << 5, y0), odd = pkhtbAsr11((uint32_t)y3 << 5, y1);
                d[row * 4] = even | odd << 8;
                sumY += even + odd; // of each 2x2 group: low and high half
            }
            uint32_t r0 = sumR[0] + (sumR[0] >> 16), r1 = sumR[1] + (sumR[1] >> 16);
            uint32_t b0 = sumB[0] + (sumB[0] >> 16), b1 = sumB[1] + (sumB[1] >> 16);
            // Cb = 0.564 (B - Y) + 128, Cr = 0.713 (R - Y) + 128; 256 for pure blue or red
            uint32_t y1 = sumY & 0xFFFF0000u;
            c[0] = clip255(smlad(pkhbt(b0, sumY), kCb, biasC) >> 13);
            c[8] = clip255(smlad(pkhbt(r0, sumY), kCr, biasC) >> 13);
            *++c = clip255(smlad((b1 & 0xFFFF) | y1, kCb, biasC) >> 13);
            c[8] = clip255(smlad((r1 & 0xFFFF) | y1, kCr, biasC) >> 13);
        }
}

// RGB565, which most games use: two pixels per register all the way. In each half, red * 630 + green * 608 +
// blue * 240 is the brightness * 256 and just fits. (608 green: the green bits where they are, * 19.)
static __attribute__((noinline)) void loadRgb565(const uint8_t *src, uint32_t stride, Scratch *s)
{
    const uint32_t kCb = PACK16((int32_t)(0.564 / 4 * 255 / 31 * 8192 + 0.5), -(int32_t)(0.564 / 4 * 8192 + 0.5));
    const uint32_t kCr = PACK16((int32_t)(0.713 / 4 * 255 / 31 * 8192 + 0.5), -(int32_t)(0.713 / 4 * 8192 + 0.5));
    const int32_t biasC = 4096 + (128 << 13);
    uint32_t maskRb = 0x001F001F, maskG = 0x07E007E0, bias = 0x00800080, kR = 630;
    HIDE(maskRb); HIDE(maskG); HIDE(bias); HIDE(kR);
    // Brightness of pixels 0 and 2 or 1 and 3 in the upper bytes of v
#define LUMA2(px, v)                                                            \
        uint32_t v = (px) & maskG, v##R = maskRb & (px) >> 11, v##B = (px) & maskRb; \
        v += (v << 1) + (v << 4) + bias;                                        \
        v += v##R * kR;                                                         \
        v += (v##B << 8) - (v##B << 4);
    // One pointer for everything, for want of registers: two color bytes per four pixels
    for(pix_t *c = s->inpC; c != s->inpC + 128;)
    {
        pix4_t *d = (pix4_t *)(s->inp + 2 * (c - s->inpC));
        const u32a *p = (const u32a *)src;
        uint32_t a = p[0], b = p[1];
        uint32_t even = pkhbt(a, b), odd = pkhtb(b, a);
        LUMA2(even, e0)
        LUMA2(odd, o0)
        e0 = uxtb16r8(e0), o0 = uxtb16r8(o0);
        d[0] = e0 | o0 << 8;
        uint32_t sumY = e0 + o0, sumR = e0R + o0R, sumB = e0B + o0B; // pixels 0 + 1, 2 + 3
        p = (const u32a *)(src + stride);
        a = p[0], b = p[1];
        even = pkhbt(a, b), odd = pkhtb(b, a);
        LUMA2(even, e1)
        LUMA2(odd, o1)
        e1 = uxtb16r8(e1), o1 = uxtb16r8(o1);
        d[4] = e1 | o1 << 8;
        sumY += e1 + o1, sumR += e1R + o1R, sumB += e1B + o1B;
        // Cb = 0.564 (B - Y) + 128, Cr = 0.713 (R - Y) + 128; 256 for pure blue or red
        c[0] = clip255(smlad(pkhbt(sumB, sumY), kCb, biasC) >> 13);
        c[1] = clip255(smlad(pkhtb(sumY, sumB), kCb, biasC) >> 13);
        c[8] = clip255(smlad(pkhbt(sumR, sumY), kCr, biasC) >> 13);
        c[9] = clip255(smlad(pkhtb(sumY, sumR), kCr, biasC) >> 13);
        src += 8, c += 2;
        if(!((uintptr_t)c & 7)) // Scratch is aligned
            src += 2 * stride - 32, c += 8;
    }
#undef LUMA2
}

static __attribute__((noinline)) void loadBlock(const CodecFrame *f, uint32_t x, uint32_t y, Scratch *s)
{
    const uint8_t *src = f->fb + y * 16 * f->stride + x * 16 * bytesPerPixel(f->format);
    if(f->format == JPEG_FMT_BGR8)
    {
        loadBgr8(src, f->stride, s);
        return;
    }
    if(f->format == JPEG_FMT_RGBA8)
    {
        loadRgba8(src, f->stride, s);
        return;
    }
    if(f->format == JPEG_FMT_RGB565)
        loadRgb565(src, f->stride, s);
    else if(f->format == JPEG_FMT_RGB5A1)
        loadRgb16(src, f->stride, s, JPEG_FMT_RGB5A1);
    else
        loadRgb16(src, f->stride, s, JPEG_FMT_RGBA4);
}

static __attribute__((noinline)) void copy16(pix_t *d, uint32_t ds, const pix_t *s, uint32_t ss, uint32_t rows)
{
    for(uint32_t i = 0; i < rows; i++, d += ds, s += ss)
    {
        uint32_t a = load32(s), b = load32(s + 4), c = load32(s + 8), e = load32(s + 12);
        ((pix4_t *)d)[0] = a;
        ((pix4_t *)d)[1] = b;
        ((pix4_t *)d)[2] = c;
        ((pix4_t *)d)[3] = e;
    }
}

static __attribute__((noinline)) void copy8(pix_t *d, uint32_t ds, const pix_t *s, uint32_t ss, uint32_t rows)
{
    for(uint32_t i = 0; i < rows; i++, d += ds, s += ss)
    {
        uint32_t a = load32(s), b = load32(s + 4);
        ((pix4_t *)d)[0] = a;
        ((pix4_t *)d)[1] = b;
    }
}

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
// 4 rows of 16 pixels: s0 += SAD of the left half, s1 += that of the right half. Every row is loaded
// while the one before is added up, so that nothing waits for memory or for the sums.
#define SAD_LOAD "ldm %[b]!, {r4-r7}\n ldr %[a3], [%[a], #12]\n pld [%[a], %[st], lsl #2]\n add %[a], %[a], %[st]\n"
#define SAD_ROW                                                                                 \
    "usada8 %[s0], %[a0], r4, %[s0]\n ldr %[a0], [%[a]]\n      usada8 %[s0], %[a1], r5, %[s0]\n ldr %[a1], [%[a], #4]\n" \
    "usada8 %[s1], %[a2], r6, %[s1]\n ldr %[a2], [%[a], #8]\n  usada8 %[s1], %[a3], r7, %[s1]\n" SAD_LOAD
#define SAD_ROWS4(a, stride, b, s0_, s1_)                                                       \
    ({                                                                                          \
        uint32_t a0_, a1_, a2_, a3_;                                                            \
        __asm__("ldr %[a0], [%[a]]\n ldr %[a1], [%[a], #4]\n ldr %[a2], [%[a], #8]\n" SAD_LOAD  \
                SAD_ROW SAD_ROW SAD_ROW                                                         \
                "usada8 %[s0], %[a0], r4, %[s0]\n usada8 %[s1], %[a2], r6, %[s1]\n"             \
                "usada8 %[s0], %[a1], r5, %[s0]\n usada8 %[s1], %[a3], r7, %[s1]\n"             \
                : [a] "+r"(a), [b] "+r"(b), [s0] "+r"(s0_), [s1] "+r"(s1_),                     \
                  [a0] "=&r"(a0_), [a1] "=&r"(a1_), [a2] "=&r"(a2_), [a3] "=&r"(a3_)            \
                : [st] "r"(stride) : "r4", "r5", "r6", "r7", "memory");                         \
    })
#else
#define SAD_ROWS4(a, stride, b, s0, s1)                                                         \
    for(uint32_t j_ = 0; j_ < 4; j_++, a += stride, b += 16)                                    \
    {                                                                                           \
        s0 = usada8(load32(a), load32(b), usada8(load32(a + 4), load32(b + 4), s0));            \
        s1 = usada8(load32(a + 8), load32(b + 8), usada8(load32(a + 12), load32(b + 12), s1));  \
    }
#endif

// a: any alignment; b: 16 bytes per row. Gives up (returns something >= limit) every 4 rows.
static __attribute__((noinline)) uint32_t sad16(const pix_t *a, uint32_t stride, const pix_t *b, uint32_t limit)
{
    uint32_t s0 = 0, s1 = 0;
    const pix_t *end = b + 256;
    do
    {
        SAD_ROWS4(a, stride, b, s0, s1);
    } while(s0 + s1 < limit && b != end);
    return s0 + s1;
}

static __attribute__((noinline)) uint32_t sad8(const pix_t *a, uint32_t stride, const pix_t *b)
{
    uint32_t sad = 0;
    for(uint32_t j = 0; j < 8; j++, a += stride, b += 16)
    {
        sad = usada8(load32(a), ((const pix4_t *)b)[0], sad);
        sad = usada8(load32(a + 4), ((const pix4_t *)b)[1], sad);
    }
    return sad;
}

static __attribute__((noinline)) void sad8x4(const pix_t *a, uint32_t stride, const pix_t *b, uint32_t sad[4])
{
    for(uint32_t i = 0; i < 4; i += 2)
    {
        uint32_t s0 = 0, s1 = 0;
        for(int k = 0; k < 2; k++)
        {
            SAD_ROWS4(a, stride, b, s0, s1);
        }
        sad[i] = s0;
        sad[i + 1] = s1;
    }
}

// H.264's half-pel filter (1 -5 20 20 -5 1) of four pixels from a..f. The sums are biased by 80 * 32, so that no
// lane is ever negative and plain arithmetic does two pixels at once. Returns 255 - the result: that costs
// nothing here, and the average that usually follows needs it.
#define TAP6(ext, extAdd)                                                       \
    ({                                                                          \
        uint32_t v = (extAdd(ext(c), d) << 2) - extAdd(ext(b), e);              \
        v += (v << 2) + bias;                                                   \
        v = extAdd(extAdd(v, a), f);                                            \
        USAT16(8, ssub16(top, (v >> 5) & 0x07FF07FFu));                         \
    })
#define TAP6X4 ({ uint32_t even = TAP6(uxtb16, uxtab16), odd = TAP6(uxtb16r8, uxtab16r8); even | odd << 8; })

// Four bytes from p, then p += step. The ARM11 needs a cycle more for rows before or two after an address, and
// the compiler a register for each.
#if defined(__arm__) && !defined(__thumb__)
#define LOAD_STEP(p, step) ({ uint32_t r_; __asm__("ldr %0, [%1], %2" : "=r"(r_), "+r"(p) : "r"(step), "m"(*(const pix_t (*)[])(p))); r_; })
#else
#define LOAD_STEP(p, step) ({ uint32_t r_ = load32(p); (p) += (step); r_; })
#endif

// 16x16 pixels halfway between p[0] and p[1], averaged with those at `other` (NULL: not)
static __attribute__((noinline)) void halfAcross(const pix_t *p, int stride, const pix_t *other, int otherStride, pix_t *dst)
{
    uint32_t bias = 0x0A100A10u, top = 0x014F014Fu; // 2560 + 16; 255 + 80
    HIDE(bias);
    HIDE(top);
    for(pix_t *end = dst + 256; dst != end; p += stride - 16, other += other ? otherStride - 16 : 0)
        for(int x = 0; x < 4; x++, p += 4, dst += 4)
        {
            uint32_t a = load32(p - 2), b = load32(p - 1), c = load32(p), d = load32(p + 1), e = load32(p + 2), f = load32(p + 3);
            uint32_t h = TAP6X4;
            if(other)
            {
                h = uhadd8(h, ~load32(other)); // ~uhadd8(~a, ~b) = (a + b + 1) >> 1
                other += 4;
            }
            *(pix4_t *)dst = ~h;
        }
}

// The same between p[0] and p[stride]
static __attribute__((noinline)) void halfDown(const pix_t *p, int stride, const pix_t *other, int otherStride, pix_t *dst)
{
    uint32_t bias = 0x0A100A10u, top = 0x014F014Fu;
    HIDE(bias);
    HIDE(top);
    int back = 4 - 5 * stride;
    p -= 2 * stride;
    for(pix_t *end = dst + 256; dst != end; p += stride - 16, other += other ? otherStride - 16 : 0)
        for(int x = 0; x < 4; x++, dst += 4)
        {
            uint32_t a = LOAD_STEP(p, stride), b = LOAD_STEP(p, stride), c = LOAD_STEP(p, stride);
            uint32_t d = LOAD_STEP(p, stride), e = LOAD_STEP(p, stride), f = LOAD_STEP(p, back);
            uint32_t h = TAP6X4;
            if(other)
            {
                h = uhadd8(h, ~load32(other));
                other += 4;
            }
            *(pix4_t *)dst = ~h;
        }
}

// The position in the middle of four pixels (and the quarter-pel ones next to it): rare, plain C.
// Only taken from a predicted vector; the search avoids these.
static __attribute__((noinline)) void lumaMiddle(const pix_t *p, int stride, int dx, int dy, pix_t *dst)
{
    int16_t t[21][16];
    for(int y = 0; y < 21; y++)
    {
        const pix_t *q = p + (y - 2) * stride;
        for(int x = 0; x < 16; x++, q++)
            t[y][x] = (int16_t)(q[-2] + q[3] - 5 * (q[-1] + q[2]) + 20 * (q[0] + q[1]));
    }
    for(int y = 0; y < 16; y++, dst += 16)
        for(int x = 0; x < 16; x++)
        {
            int v = t[y][x] + t[y + 5][x] - 5 * (t[y + 1][x] + t[y + 4][x]) + 20 * (t[y + 2][x] + t[y + 3][x]);
            int j = MAX(0, MIN(255, (v + 512) >> 10)), o = j;
            if(dx == 2 && dy != 2) // f, q: with the horizontal half-pel above or below
                o = MAX(0, MIN(255, (t[y + 2 + (dy >> 1)][x] + 16) >> 5));
            else if(dx != 2) // i, k: with the vertical one to the left or right
            {
                const pix_t *q = p + y * stride + x + (dx >> 1);
                int w = q[-2 * stride] + q[3 * stride] - 5 * (q[-stride] + q[2 * stride]) + 20 * (q[0] + q[stride]);
                o = MAX(0, MIN(255, (w + 16) >> 5));
            }
            dst[x] = (pix_t)((j + o + 1) >> 1);
        }
}

// 16x16 luma prediction at a quarter-pel position; p: full-pel part
static __attribute__((noinline)) void predictLuma(const pix_t *p, int stride, int dx, int dy, pix_t *dst)
{
    if((dx | dy) == 0)
        copy16(dst, 16, p, (uint32_t)stride, 16);
    else if((dx == 2 && dy != 0) || (dy == 2 && dx != 0))
        lumaMiddle(p, stride, dx, dy, dst);
    else if(dy == 0)
        halfAcross(p, stride, dx == 2 ? NULL : p + (dx >> 1), stride, dst);
    else if(dx == 0)
        halfDown(p, stride, dy == 2 ? NULL : p + (dy >> 1) * stride, stride, dst);
    else // the four diagonal quarter positions: between a horizontal and a vertical half-pel
    {
        halfAcross(dy == 3 ? p + stride : p, stride, NULL, 0, dst);
        halfDown(dx == 3 ? p + 1 : p, stride, dst, 16, dst);
    }
}

// 8x8 chroma prediction; dst: 16 bytes per row
static inline void predictChroma8(const pix_t *p, uint32_t stride, uint32_t dx, uint32_t dy, pix_t *dst)
{
    if((dx | dy) == 0)
    {
        copy8(dst, 16, p, stride, 8);
        return;
    }
    uint32_t a = (8 - dx) * (8 - dy), b = dx * (8 - dy), c = (8 - dx) * dy, d = dx * dy;
    for(uint32_t y = 0; y < 8; y++, p += stride, dst += 16)
        for(uint32_t x = 0; x < 8; x += 4)
        {
            uint32_t p0 = load32(p + x), p1 = load32(p + x + 1);
            uint32_t q0 = load32(p + x + stride), q1 = load32(p + x + stride + 1);
            uint32_t even = uxtb16(p0) * a + uxtb16(p1) * b + uxtb16(q0) * c + uxtb16(q1) * d + 0x00200020u;
            uint32_t odd = uxtb16r8(p0) * a + uxtb16r8(p1) * b + uxtb16r8(q0) * c + uxtb16r8(q1) * d + 0x00200020u;
            *(pix4_t *)(dst + x) = ((even >> 6) & 0x00FF00FFu) | ((odd << 2) & 0xFF00FF00u);
        }
}

// ---------------------------------------------------------------------------
// Transform and quantization. Blocks are transposed, as in minih264: dq[4 * horizontal + vertical].

static __attribute__((noinline)) void forward4x4(const pix_t *inp, const pix_t *pred, int16_t *dq)
{
    uint32_t e[4], o[4]; // columns 0 and 2, columns 3 and 1
#pragma GCC unroll 4
    for(int i = 0; i < 4; i++)
    {
        uint32_t a = *(const pix4_t *)(inp + i * 16), b = *(const pix4_t *)(pred + i * 16);
        e[i] = ssub16(uxtb16(a), uxtb16(b));
        o[i] = ssub16(uxtb16r8(a), uxtb16r8(b)); // columns 1 and 3
    }
    uint32_t ve[4], vo[4];
#define VERTICAL(r, v)                                                          \
    {                                                                           \
        uint32_t t0 = sadd16(r[0], r[3]), t1 = ssub16(r[0], r[3]);              \
        uint32_t t2 = sadd16(r[1], r[2]), t3 = ssub16(r[1], r[2]);              \
        v[0] = sadd16(t0, t2);                                                  \
        v[1] = sadd16(sadd16(t1, t1), t3);                                      \
        v[2] = ssub16(t0, t2);                                                  \
        v[3] = ssub16(t1, sadd16(t3, t3));                                      \
    }
    VERTICAL(e, ve)
    VERTICAL(o, vo)
#undef VERTICAL
    u32a *w = (u32a *)dq;
#pragma GCC unroll 2
    for(int k = 0; k < 4; k += 2, w++) // two vertical frequencies at once
    {
        uint32_t c0 = pkhbt(ve[k], ve[k + 1]), c2 = pkhtb(ve[k + 1], ve[k]);
        uint32_t c1 = pkhbt(vo[k], vo[k + 1]), c3 = pkhtb(vo[k + 1], vo[k]);
        uint32_t t0 = sadd16(c0, c3), t1 = ssub16(c0, c3), t2 = sadd16(c1, c2), t3 = ssub16(c1, c2);
        w[0] = sadd16(t0, t2);
        w[2] = sadd16(sadd16(t1, t1), t3);
        w[4] = ssub16(t0, t2);
        w[6] = ssub16(t1, sadd16(t3, t3));
    }
}

// No coefficient first..15 (first: 0 or 1) is over its class's threshold
static inline bool allSmall(const int16_t *dq, int first, const uint16_t *thr)
{
    const u32a *w = (const u32a *)dq;
    uint32_t t01 = thr[0] | (uint32_t)thr[1] << 16, t12 = thr[1] | (uint32_t)thr[2] << 16;
    uint32_t w0 = first ? w[0] & 0xFFFF0000u : w[0];
    // t - w and t + w: negative if too large. The thresholds are small, nothing overflows.
    uint32_t over = ssub16(t01, w0) | sadd16(t01, w0) | ssub16(t01, w[1]) | sadd16(t01, w[1]);
    over |= ssub16(t12, w[2]) | sadd16(t12, w[2]) | ssub16(t12, w[3]) | sadd16(t12, w[3]);
    if(over & 0x80008000u)
        return false;
    over = ssub16(t01, w[4]) | sadd16(t01, w[4]) | ssub16(t01, w[5]) | sadd16(t01, w[5]);
    over |= ssub16(t12, w[6]) | sadd16(t12, w[6]) | ssub16(t12, w[7]) | sadd16(t12, w[7]);
    return (over & 0x80008000u) == 0;
}

// Quantizes and dequantizes coefficients first..15; returns which are not 0 (h264e_vlc_encode's mask).
// Two at a time and without branches: whether a coefficient becomes 0 is a toss-up, and a wrong guess of the
// processor costs as much as calculating it.
static __attribute__((noinline)) uint32_t quantize4x4(quant_t *q, int first, const Quant *t)
{
    uint32_t mask = 0, round = t->qdat[6];
    const u32a *m = (const u32a *)t->qdat; // (quantize, dequantize) per class
    uint32_t m0 = m[0], m1 = m[1], m2 = m[2];
    u32a *p = (u32a *)q->qv;
    int16_t dc = q->dq[0];
    if(first)
        q->dq[0] = 0; // a DC coefficient, which is quantized elsewhere
#define QUANT_PAIR(i, ma, mb, bitA, bitB)                                                       \
    {                                                                                           \
        uint32_t w = p[8 + (i)];                                                                \
        uint32_t ra = round ^ (uint32_t)((int32_t)(w << 16) >> 31) >> 16; /* towards 0 */       \
        uint32_t rb = round ^ (uint32_t)((int32_t)w >> 31) >> 16;                               \
        uint32_t qv = pkhtb((uint32_t)smlatb(w, mb, (int32_t)rb), (uint32_t)smlabb(w, ma, (int32_t)ra)); \
        if(qv << 16)                                                                            \
            mask |= 1u << (bitA);                                                               \
        if(qv >> 16)                                                                            \
            mask |= 1u << (bitB);                                                               \
        p[i] = qv;                                                                              \
        p[8 + (i)] = pkhbt((uint32_t)smulbt((int32_t)qv, ma), (uint32_t)smultt(qv, mb));        \
    }
    // Classes and positions in coding order (h264e_g_scan_bit)
    QUANT_PAIR(0, m0, m1, 0, 2)
    QUANT_PAIR(1, m0, m1, 3, 9)
    QUANT_PAIR(2, m1, m2, 1, 4)
    QUANT_PAIR(3, m1, m2, 8, 10)
    QUANT_PAIR(4, m0, m1, 5, 7)
    QUANT_PAIR(5, m0, m1, 11, 14)
    QUANT_PAIR(6, m1, m2, 6, 12)
    QUANT_PAIR(7, m1, m2, 13, 15)
#undef QUANT_PAIR
    if(first)
        q->dq[0] = dc;
    return mask;
}

static inline void inverse1d(const uint32_t d[4], uint32_t h[4])
{
    uint32_t e0 = sadd16(d[0], d[2]), e1 = ssub16(d[0], d[2]);
    uint32_t e2 = ssub16(shadd16(d[1], 0), d[3]), e3 = sadd16(d[1], shadd16(d[3], 0));
    h[0] = sadd16(e0, e3);
    h[1] = sadd16(e1, e2);
    h[2] = ssub16(e1, e2);
    h[3] = ssub16(e0, e3);
}

// out = pred (16 bytes per row) + residual
static __attribute__((noinline)) void reconstruct4x4(const int16_t *dq, const pix_t *pred, pix_t *out, uint32_t stride)
{
    const u32a *w = (const u32a *)dq; // [horizontal][vertical pairs]
    uint32_t lo[4], hi[4], a[4], b[4];
#pragma GCC unroll 4
    for(int i = 0; i < 4; i++)
        lo[i] = w[2 * i], hi[i] = w[2 * i + 1];
    inverse1d(lo, a); // over the horizontal frequencies: a[column] = vertical frequencies 0, 1
    inverse1d(hi, b); //                                  b[column] = 2, 3
    uint32_t e[4] = { pkhbt(a[0], a[2]), pkhtb(a[2], a[0]), pkhbt(b[0], b[2]), pkhtb(b[2], b[0]) }; // columns 0, 2
    uint32_t o[4] = { pkhbt(a[1], a[3]), pkhtb(a[3], a[1]), pkhbt(b[1], b[3]), pkhtb(b[3], b[1]) }; // columns 1, 3
    uint32_t re[4], ro[4];
    inverse1d(e, re);
    inverse1d(o, ro);
    uint32_t half = 0x00200020u;
    HIDE(half);
#pragma GCC unroll 4
    for(int i = 0; i < 4; i++)
    {
        uint32_t p = *(const pix4_t *)(pred + i * 16);
        uint32_t x = USAT16(14, qadd16(re[i], half + (uxtb16(p) << 6)));
        uint32_t y = USAT16(14, qadd16(ro[i], half + (uxtb16r8(p) << 6)));
        *(pix4_t *)(out + i * stride) = ((x >> 6) & 0x00FF00FFu) | ((y << 2) & 0xFF00FF00u);
    }
}

static __attribute__((noinline)) void copy4x4(const pix_t *pred, pix_t *out, uint32_t stride)
{
#pragma GCC unroll 4
    for(int i = 0; i < 4; i++)
        *(pix4_t *)(out + i * stride) = *(const pix4_t *)(pred + i * 16);
}

static void setQuant(Enc *e, int qp, bool key)
{
    static const int16_t coeff[6][6] = {
        { 13107, 10, 8066, 13, 5243, 16 }, { 11916, 11, 7490, 14, 4660, 18 }, { 10082, 13, 6554, 16, 4194, 20 },
        {  9362, 14, 5825, 18, 3647, 23 }, {  8192, 16, 5243, 20, 3355, 25 }, {  7282, 18, 4559, 23, 2893, 29 },
    };
    e->qp = qp;
    if(e->qpTables == qp * 2 + key)
        return;
    e->qpTables = qp * 2 + key;
    for(int c = 0; c < 2; c++, qp = qpy2qpc[qp])
    {
        Quant *q = &e->quant[c];
        for(int i = 0; i < 6; i += 2)
        {
            q->qdat[i] = (uint16_t)((coeff[qp % 6][i] << 1) >> (qp / 6));
            q->qdat[i + 1] = (uint16_t)(coeff[qp % 6][i + 1] << (qp / 6));
        }
        q->qdat[6] = key ? g_deadzonei[qp] : g_rnd_inter[qp];
        q->qdat[7] = g_deadzonei[qp];
        for(int i = 0; i < 3; i++)
        {
            q->thr[0][i] = rc_rnd2thr(g_thr_inter[qp] - 0x7fff, q->qdat[2 * i]);
            q->thr[1][i] = rc_rnd2thr(g_thr_inter2[qp] - 0x7fff, q->qdat[2 * i]);
        }
    }
}

// ---------------------------------------------------------------------------
// The picture: the reference, and the rows that wait to go into it

static inline pix_t *rowMem(Slice *s, uint32_t y)
{
    uint32_t i = y - s->firstRow;
    return s->rows[i < DELAY ? i : DELAY + i % (DELAY + 1)];
}

// Where the finished pixels of a macroblock of this slice are (not older than DELAY rows, or unchanged)
static const pix_t *finished(Slice *s, uint32_t x, uint32_t y, uint32_t plane, uint32_t *stride)
{
    if(s->coded[y] >> x & 1)
    {
        *stride = ROW_STRIDE;
        return rowMem(s, y) + (plane == 0 ? x * 16 : ROW_STRIDE * 16 + (plane - 1) * (ROW_STRIDE / 2) + x * 8);
    }
    *stride = plane ? REFC_STRIDE : REF_STRIDE;
    uint32_t n = plane ? 8 : 16;
    return s->e->ref[plane] + y * n * *stride + x * n;
}

static void extendSides(pix_t *row, uint32_t stride, uint32_t width, uint32_t guard, uint32_t rows, uint32_t which)
{
    for(; rows != 0; rows--, row += stride)
    {
        if(which & 1)
            memset(row - guard, row[0], guard);
        if(which & 2)
            memset(row + width, row[width - 1], guard);
    }
}

// Writes the changed macroblocks of a row into the reference picture, and its guard area
static void commitRow(Slice *s, uint32_t y)
{
    Enc *e = s->e;
    uint32_t m = s->coded[y];
    s->waiting &= ~(1u << y);
    if(m == 0)
        return;
    const pix_t *src = rowMem(s, y);
    pix_t *dy = e->ref[0] + y * 16 * REF_STRIDE, *du = e->ref[1] + y * 8 * REFC_STRIDE, *dv = e->ref[2] + y * 8 * REFC_STRIDE;
    for(uint32_t x = 0; x < MBX; x++)
    {
        if(!(m >> x & 1))
            continue;
        copy16(dy + x * 16, REF_STRIDE, src + x * 16, ROW_STRIDE, 16);
        copy8(du + x * 8, REFC_STRIDE, src + ROW_STRIDE * 16 + x * 8, ROW_STRIDE, 8);
        copy8(dv + x * 8, REFC_STRIDE, src + ROW_STRIDE * 16 + ROW_STRIDE / 2 + x * 8, ROW_STRIDE, 8);
    }
    uint32_t sides = (m & 1) | (m >> (MBX - 1) & 1) << 1;
    extendSides(dy, REF_STRIDE, MBX * 16, GUARD, 16, sides);
    extendSides(du, REFC_STRIDE, MBX * 8, GUARD / 2, 8, sides);
    extendSides(dv, REFC_STRIDE, MBX * 8, GUARD / 2, 8, sides);
    for(uint32_t p = 0; p < 3; p++)
    {
        uint32_t stride = p ? REFC_STRIDE : REF_STRIDE, guard = p ? GUARD / 2 : GUARD, n = p ? 8 : 16;
        pix_t *d = (p == 0 ? dy : p == 1 ? du : dv) - guard;
        for(uint32_t i = 1; y == 0 && i <= guard; i++)
            memcpy(d - i * stride, d, stride);
        d += (n - 1) * stride;
        for(uint32_t i = 1; y == e->mby - 1 && i <= guard; i++)
            memcpy(d + i * stride, d, stride);
    }
}

// ---------------------------------------------------------------------------
// Bitstream

#define PUT(n, v) h264e_bs_put_bits(s->bs, n, v)
#define UE(v) h264e_bs_put_golomb(s->bs, v)
#define SE(v) h264e_bs_put_sgolomb(s->bs, v)

// Writes a start code, `first` and the payload with escape bytes; src may be further back in the
// same buffer. Returns the end, or NULL if the two would meet.
static uint8_t *putNal(uint8_t *d, const uint8_t *end, uint8_t first, const uint8_t *src, uint32_t n)
{
    if(end - d < 5)
        return NULL;
    d[0] = d[1] = d[2] = 0;
    d[3] = 1;
    d[4] = first;
    d += 5;
    const uint8_t *stop = src + n;
    uint32_t zeros = 0;
    while(src < stop)
    {
        bool behind = d + 8 <= src || d > src; // (not the same buffer: always fine)
        if(!behind || end - d < 8)
            return NULL;
        if(zeros == 0 && stop - src >= 4)
        {
            uint32_t w = load32(src);
            if(((w - 0x01010101u) & ~w & 0x80808080u) == 0) // no byte is 0
            {
                *(u32u *)d = w;
                d += 4;
                src += 4;
                continue;
            }
        }
        uint8_t b = *src++;
        if(zeros == 2 && b <= 3)
        {
            *d++ = 3;
            zeros = 0;
        }
        zeros = b == 0 ? zeros + 1 : 0;
        *d++ = b;
    }
    return d;
}

static uint32_t endBits(bs_t *bs)
{
    h264e_bs_put_bits(bs, 1, 1);
    uint32_t n = h264e_bs_byte_align(bs) >> 3;
    h264e_bs_flush(bs);
    return n;
}

static uint8_t *putHeaders(const Enc *e, uint8_t *d, const uint8_t *end)
{
    uint32_t buf[16];
    bs_t bs[1];
    h264e_bs_init_bits(bs, buf);
    h264e_bs_put_bits(bs, 8, 66);   // baseline
    h264e_bs_put_bits(bs, 8, 0xC0); // constrained
    h264e_bs_put_bits(bs, 8, 30);   // level 3: 240 x 400 at up to 108 frames/s
    h264e_bs_put_golomb(bs, 0);     // SPS number
    h264e_bs_put_golomb(bs, 1);     // frame_num: 5 bits
    h264e_bs_put_golomb(bs, 2);     // pictures are shown in the order they are sent
    h264e_bs_put_golomb(bs, 1);     // one reference picture
    h264e_bs_put_bits(bs, 1, 0);
    h264e_bs_put_golomb(bs, MBX - 1);
    h264e_bs_put_golomb(bs, e->mby - 1);
    h264e_bs_put_bits(bs, 4, 0xC);  // frames only, direct_8x8, no cropping, no VUI
    d = putNal(d, end, 0x67, (uint8_t *)buf, endBits(bs));
    if(d == NULL)
        return NULL;
    h264e_bs_init_bits(bs, buf);
    h264e_bs_put_golomb(bs, 0);     // PPS and SPS numbers
    h264e_bs_put_golomb(bs, 0);
    h264e_bs_put_bits(bs, 2, 0);    // CAVLC
    h264e_bs_put_golomb(bs, 0);
    h264e_bs_put_golomb(bs, 0);
    h264e_bs_put_golomb(bs, 0);
    h264e_bs_put_bits(bs, 3, 0);    // no weighted prediction
    h264e_bs_put_sgolomb(bs, PIC_INIT_QP - 26);
    h264e_bs_put_bits(bs, 5, 0x1C); // no QP offsets, deblocking control in the slices
    return putNal(d, end, 0x68, (uint8_t *)buf, endBits(bs));
}

static void putSliceHeader(Slice *s)
{
    const Enc *e = s->e;
    UE(s->firstRow * MBX);
    UE(e->key ? 7 : 5);             // all slices of the picture are I / P
    UE(0);
    PUT(5, e->frameNum & 31);
    if(e->key)
    {
        UE(e->idrId);
        PUT(2, 0);                  // dec_ref_pic_marking
    }
    else
        PUT(3, 0);                  // references as usual, no reordering, no marking
    SE(e->qp - PIC_INIT_QP);
    UE(1);                          // no deblocking filter
}

// ---------------------------------------------------------------------------
// Macroblocks

static inline uint32_t seBits(int v)
{
    v = 2 * v - 1;
    v ^= v >> 31;
    return (uint32_t)(2 * (32 - __builtin_clz((uint32_t)v + 1)) - 1);
}

static inline uint32_t mvCost(const Enc *e, Mv mv, Mv pred)
{
    return MUL_LAMBDA(seBits(mv.x - pred.x) + seBits(mv.y - pred.y), (uint32_t)g_lambda_mv_q4[e->qp]);
}

static inline int median(int a, int b, int c) { return MAX(MIN(MAX(a, b), c), MIN(a, b)); }

static inline int availFlags(const Slice *s, uint32_t x, uint32_t y)
{
    return (x ? AVAIL_L : 0) |
           (y > s->firstRow ? AVAIL_T | (x ? AVAIL_TL : 0) | (x < MBX - 1 ? AVAIL_TR : 0) : 0);
}

static inline Mv predictMv(const Slice *s, uint32_t x, int avail)
{
    Mv a = { .u32 = avail & AVAIL_L ? s->mvLeft.u32 : MV_INTRA }, b = { .u32 = MV_INTRA }, c = b;
    if(avail & AVAIL_T)
        b = s->mvTop[x];
    if(avail & AVAIL_TR)
        c = s->mvTop[x + 1];
    else if(avail & AVAIL_TL)
        c = s->mvTopLeft;
    bool na = a.u32 == MV_INTRA, nb = b.u32 == MV_INTRA, nc = c.u32 == MV_INTRA;
    if(na + nb + nc == 2)
        return na ? (nb ? c : b) : a;
    if(na)
        a.u32 = 0;
    if(nb)
        b.u32 = 0;
    if(nc)
        c.u32 = 0;
    return (Mv){ { (int16_t)median(a.x, b.x, c.x), (int16_t)median(a.y, b.y, c.y) } };
}

static inline void setMv(Slice *s, uint32_t x, uint32_t n, Mv mv)
{
    s->mvTopLeft = s->mvTop[x];
    s->mvTop[x] = s->mvLeft = mv;
    s->e->mvLast[n].u32 = mv.u32 == MV_INTRA ? 0 : mv.u32;
}

static void clearNnz(Slice *s, uint32_t x)
{
    memset(s->nnzTop[x], 0, 8);
    memset(s->nnzLeft, 0, 8);
}

// Full pixels that a macroblock's vector may have: 14 outside of the picture, subpel 10
typedef struct { int x0, x1, y0, y1; } Range;

static inline bool inRange(const Range *r, int x, int y, int margin) // full pixels
{
    return x >= r->x0 + margin && x <= r->x1 - margin && y >= r->y0 && y <= r->y1;
}

static inline Range mvRange(const Enc *e, uint32_t x, uint32_t y)
{
    int px = (int)x * 16, py = (int)y * 16;
    Range r = { -px - 14, (MBX - 1) * 16 - px + 14, -py - 10, ((int)e->mby - 1) * 16 - py + 10 };
    r.y0 = MAX(r.y0, -MV_MAX_Y);
    r.y1 = MIN(r.y1, MV_MAX_Y - 1); // - 1: a subpel vector reaches one further
    return r;
}

static inline bool mvAllowed(const Range *r, Mv mv)
{
    return inRange(r, mv.x >> 2, mv.y >> 2, (mv.x | mv.y) & 3 ? 4 : 0);
}

static void predictChroma(const Enc *e, uint32_t x, uint32_t y, Mv mv, pix_t *dst)
{
    int off = ((int)y * 8 + (mv.y >> 3)) * REFC_STRIDE + (int)x * 8 + (mv.x >> 3);
    predictChroma8(e->ref[1] + off, REFC_STRIDE, mv.x & 7, mv.y & 7, dst);
    predictChroma8(e->ref[2] + off, REFC_STRIDE, mv.x & 7, mv.y & 7, dst + 8);
}

// Loads the finished pixels around a macroblock
static void loadNeighbours(Slice *s, uint32_t x, uint32_t y, int avail)
{
    Scratch *m = &s->s;
    for(uint32_t p = 0; p < 3; p++)
    {
        uint32_t stride, n = p ? 8 : 16, at = p ? 8 + p * 8 : 0;
        if(avail & AVAIL_L)
        {
            const pix_t *l = finished(s, x - 1, y, p, &stride) + n - 1;
            for(uint32_t i = 0; i < n; i++)
                m->left[at + i] = l[i * stride];
        }
        if(avail & AVAIL_T)
        {
            const pix_t *t = finished(s, x, y - 1, p, &stride);
            memcpy(m->top + at, t + (n - 1) * stride, n);
        }
    }
    uint32_t stride;
    if(avail & AVAIL_TR)
        memcpy(m->top + 32, finished(s, x + 1, y - 1, 0, &stride) + 15 * stride, 4);
    if(avail & AVAIL_TL)
    {
        const pix_t *t = finished(s, x - 1, y - 1, 0, &stride);
        m->topLeft = t[15 * stride + 15];
    }
}

// Intra 16x16 mode from the gradients of the source (minih264)
static int chooseMode16(const pix_t *p, int avail, int qp)
{
    int dx = ABS(p[0] - p[15]) + ABS(p[240] - p[255]) + ABS(p[128] - p[143]);
    int dy = ABS(p[0] - p[240]) + ABS(p[15] - p[255]) + ABS(p[8] - p[248]);
    if(dx > 30 + 3 * dy && dy < 150 - qp && (avail & AVAIL_T))
        return 0;
    if(dy > 30 + 3 * dx && dx < 150 - qp && (avail & AVAIL_L))
        return 1;
    return 2;
}

// Intra 4x4, key frames only. Writes the finished pixels to out (rows of ROW_STRIDE), returns the cost.
static uint32_t encodeIntra4(Slice *s, uint32_t x, int avail, pix_t *work, uint32_t *nzOut)
{
    const Enc *e = s->e;
    Scratch *m = &s->s;
    int cost = g_lambda_i4_q4[e->qp];
    uint32_t store[(3 + 16 + 1 + 16 + 4) / 4 + 2], nz = 0;
    pix_t *edge = (pix_t *)store + 20;
    edge[-1] = m->topLeft;
    for(int i = 0; i < 16; i++)
        edge[-2 - i] = m->left[i];
    memcpy(edge, m->top, 16);
    memcpy(edge + 16, m->top + 32, 4);
    uint32_t left = s->mode4Left, top = s->mode4Top[x];
    for(int n = 0; n < 16; n++)
    {
        static const uint8_t block2avail[16] = {
            0x07, 0x23, 0x23, 0x2b, 0x9b, 0x77, 0xff, 0x77, 0x9b, 0xff, 0xff, 0x77, 0x9b, 0x77, 0xff, 0x77,
        };
        int r = n >> 2, c = n & 3, a = (avail & block2avail[n]) | block2avail[n] >> 4;
        edge = (pix_t *)store + 20 + 4 * c - 4 * r;
        if(!(block2avail[n] & AVAIL_TL) && ((n <= 3 && (avail & AVAIL_T)) || (n > 3 && (avail & AVAIL_L))))
            a |= AVAIL_TL;
        if(n < 3 && (avail & AVAIL_T))
            a |= AVAIL_TR;
        const pix_t *in = m->inp + (c + r * 16) * 4;
        pix_t *block = work + (c + r * 16) * 4;
        int l = (int8_t)(left >> (8 * r)), t = (int8_t)(top >> (8 * c)), expected = MIN(l, t);
        if(expected < 0)
            expected = 2;
        int sad = h264e_intra_choose_4x4(in, block, a, edge, expected, MUL_LAMBDA(3, g_lambda_q4[e->qp]));
        int mode = sad & 15;
        sad >>= 4;
        left = (left & ~(0xFFu << (8 * r))) | (uint32_t)mode << (8 * r);
        top = (top & ~(0xFFu << (8 * c))) | (uint32_t)mode << (8 * c);
        m->qy[n].qv[0] = 0;
        s->mode4[n] = (int8_t)(mode == expected ? -1 : mode > expected ? mode - 1 : mode);
        if(sad > g_skip_thr_i4x4[e->qp])
        {
            forward4x4(in, block, m->qy[n].dq);
            if((m->maskY[n] = (uint16_t)quantize4x4(&m->qy[n], 0, &e->quant[0])) != 0)
            {
                nz |= 1u << n;
                reconstruct4x4(m->qy[n].dq, block, block, 16);
            }
        }
        cost += sad;
        edge[2] = block[3];
        edge[1] = block[3 + 16];
        edge[0] = block[3 + 32];
        *(u32u *)&edge[-4] = *(const pix4_t *)&block[48];
    }
    *nzOut = nz;
    s->mode4Left = left;
    s->mode4Top[x] = top;
    return (uint32_t)cost;
}

enum { MB_INTER = 0, MB_INTRA4 = 5, MB_INTRA16 = 6 };

// Residual, syntax and reconstruction. pred: luma prediction (for intra 4x4 the finished pixels);
// sad4: SADs of the 8x8 blocks, 0: known to need no residual. nz4: coded blocks of intra 4x4.
// The mask of blocks that quantize4x4 has not seen
static uint32_t dcMask(const int16_t *v, uint32_t count)
{
    uint32_t mask = 0;
    for(uint32_t i = 0; i < count; i++)
        if(v[i])
            mask |= count == 4 ? 1u << i : h264e_g_scan_bit[i];
    return mask;
}

static __attribute__((noinline)) void putCoeffs(bs_t *bs, int16_t *qv, int count, uint8_t *nnz, uint32_t mask)
{
    if(mask)
    {
        h264e_vlc_encode(bs, qv, count, nnz, mask);
        return;
    }
    // Only the code for "no coefficients"
    int context = nnz[-1] + nnz[1];
    nnz[0] = 0;
    if(context <= 34)
        context = (context + 1) >> 1;
    int table = h264e_g_coeff_token[context & 31], v = h264e_g_coeff_token[table];
    h264e_bs_put_bits(bs, table == 230 ? 6 : (unsigned)(v & 15) + 1, (unsigned)(table == 230 ? v : v >> 4));
}

static void codeBlock(Slice *s, uint32_t x, uint32_t y, int type, int mode, Mv mvd, const pix_t *pred,
                      const uint32_t sad4[4], uint32_t nz4)
{
    const Enc *e = s->e;
    Scratch *m = &s->s;
    const Quant *ql = &e->quant[0], *qc = &e->quant[1];
    pix_t *out = rowMem(s, y) + x * 16;
    uint32_t nz = nz4, cbpl = 0, cbpc = 0;
    s->coded[y] |= 1u << x;

    if(type == MB_INTER)
    {
        for(uint32_t b = 0; b < 4; b++)
        {
            uint32_t first = (b & 1) * 2 + (b >> 1) * 8;
            if(sad4[b] == 0)
                continue;
            bool small[4], drop = true;
            for(uint32_t i = 0; i < 4; i++)
            {
                uint32_t n = first + (i & 1) + (i >> 1) * 4, at = (n & 3) * 4 + (n >> 2) * 64;
                forward4x4(m->inp + at, pred + at, m->qy[n].dq);
                small[i] = allSmall(m->qy[n].dq, 0, ql->thr[0]);
                drop = drop && (small[i] || allSmall(m->qy[n].dq, 0, ql->thr[1]));
            }
            if(drop)
                continue;
            for(uint32_t i = 0; i < 4; i++)
            {
                uint32_t n = first + (i & 1) + (i >> 1) * 4;
                if(!small[i] && (m->maskY[n] = (uint16_t)quantize4x4(&m->qy[n], 0, ql)) != 0)
                    nz |= 1u << n;
            }
        }
        for(uint32_t n = 0; n < 16; n++)
        {
            uint32_t at = (n & 3) * 4, row = (n >> 2) * 4;
            if(nz >> n & 1)
                reconstruct4x4(m->qy[n].dq, pred + row * 16 + at, out + row * ROW_STRIDE + at, ROW_STRIDE);
            else
                copy4x4(pred + row * 16 + at, out + row * ROW_STRIDE + at, ROW_STRIDE);
        }
    }
    else if(type == MB_INTRA16)
    {
        for(uint32_t n = 0; n < 16; n++)
        {
            uint32_t at = (n & 3) * 4 + (n >> 2) * 64;
            forward4x4(m->inp + at, pred + at, m->qy[n].dq);
            m->dcy[n] = m->qy[n].dq[0];
            if((m->maskY[n] = (uint16_t)quantize4x4(&m->qy[n], 1, ql)) != 0)
                nz |= 1u << n;
        }
        h264e_quant_luma_dc(m->qy, m->quantDc, ql->qdat);
        for(uint32_t n = 0; n < 16; n++)
        {
            uint32_t at = (n & 3) * 4, row = (n >> 2) * 4;
            if((nz >> n & 1) || m->qy[n].dq[0] != 0)
                reconstruct4x4(m->qy[n].dq, pred + row * 16 + at, out + row * ROW_STRIDE + at, ROW_STRIDE);
            else
                copy4x4(pred + row * 16 + at, out + row * ROW_STRIDE + at, ROW_STRIDE);
        }
    }
    else
        copy16(out, ROW_STRIDE, pred, 16, 16);
    for(uint32_t b = 0; b < 4; b++)
        if(nz & 0x33u << ((b & 1) * 2 + (b >> 1) * 8))
            cbpl |= 1u << b;

    uint32_t nzc[2];
    for(uint32_t p = 0; p < 2; p++)
    {
        const pix_t *in = m->inpC + p * 8, *pc = m->predC + p * 8;
        pix_t *o = rowMem(s, y) + ROW_STRIDE * 16 + p * (ROW_STRIDE / 2) + x * 8;
        quant_t *q = p ? m->qv : m->qu;
        int16_t *dc = p ? m->dcv : m->dcu, *qdc = p ? m->quantDcV : m->quantDcU;
        nzc[p] = 0;
        for(uint32_t i = 0; i < 4; i++)
            qdc[i] = 0;
        if(type == MB_INTER && sad8(in, 16, pc) < g_skip_thr_inter[e->qp])
        {
            copy8(o, ROW_STRIDE, pc, 16, 8);
            continue;
        }
        for(uint32_t n = 0; n < 4; n++)
        {
            uint32_t at = (n & 1) * 4 + (n >> 1) * 64;
            forward4x4(in + at, pc + at, q[n].dq);
            dc[n] = q[n].dq[0];
            if(!allSmall(q[n].dq, 1, qc->thr[0]) && (m->maskC[p][n] = (uint16_t)quantize4x4(&q[n], 1, qc)) != 0)
                nzc[p] |= 1u << n;
            else
                memset(q[n].dq, 0, sizeof(q[n].dq));
        }
        if(h264e_quant_chroma_dc(q, qdc, qc->qdat))
            cbpc |= 1;
        if(nzc[p])
            cbpc |= 2;
        for(uint32_t n = 0; n < 4; n++)
        {
            uint32_t at = (n & 1) * 4, row = (n >> 1) * 4;
            if((nzc[p] >> n & 1) || q[n].dq[0] != 0)
                reconstruct4x4(q[n].dq, pc + row * 16 + at, o + row * ROW_STRIDE + at, ROW_STRIDE);
            else
                copy4x4(pc + row * 16 + at, o + row * ROW_STRIDE + at, ROW_STRIDE);
        }
    }
    cbpc = MIN(cbpc, 2);

    // Syntax
    if(!e->key)
    {
        UE((uint32_t)s->skipRun);
        s->skipRun = 0;
    }
    uint32_t base = e->key ? 0 : 5;
    if(type == MB_INTER)
    {
        UE(0);
        SE(mvd.x);
        SE(mvd.y);
    }
    else
    {
        if(type == MB_INTRA16)
        {
            cbpl = cbpl ? 15 : 0;
            UE(base + 1 + (uint32_t)mode + cbpc * 4 + (cbpl ? 12 : 0));
        }
        else
        {
            UE(base);
            for(int i = 0; i < 16; i++)
            {
                int v = s->mode4[decode_block_scan[i]];
                if(v < 0)
                    PUT(1, 1);
                else
                    PUT(4, (uint32_t)v);
            }
        }
        UE(mode & 1 ? (uint32_t)mode : (uint32_t)mode ^ 2); // chroma: the same direction, other numbers
    }
    if(type != MB_INTRA16)
    {
        static const uint8_t cbp2code[2][48] = {
            { 3, 29, 30, 17, 31, 18, 37,  8, 32, 38, 19,  9, 20, 10, 11,  2, 16, 33, 34, 21, 35, 22, 39,  4,
             36, 40, 23,  5, 24,  6,  7,  1, 41, 42, 43, 25, 44, 26, 46, 12, 45, 47, 27, 13, 28, 14, 15,  0 },
            { 0,  2,  3,  7,  4,  8, 17, 13,  5, 18,  9, 14, 10, 15, 16, 11,  1, 32, 33, 36, 34, 37, 44, 40,
             35, 45, 38, 41, 39, 42, 43, 19,  6, 24, 25, 20, 26, 21, 46, 28, 27, 47, 22, 29, 23, 30, 31, 12 },
        };
        UE(cbp2code[type == MB_INTER][cbpl + (cbpc << 4)]);
    }
    if(cbpl || cbpc || type == MB_INTRA16)
        SE(0); // the quantizer stays

    uint8_t *top = s->nnzTop[x], *left = s->nnzLeft, c[9];
    for(int i = 0; i < 4; i++)
    {
        c[5 + i] = top[i];
        c[3 - i] = left[i];
    }
    if(type == MB_INTRA16)
        h264e_vlc_encode(s->bs, m->quantDc, 16, c + 4, dcMask(m->quantDc, 16));
    if(cbpl)
    {
        for(int i = 0; i < 16; i++)
        {
            int j = decode_block_scan[i];
            uint8_t *p = c + 4 + (j & 3) - (j >> 2);
            if(cbpl >> (i >> 2) & 1)
                putCoeffs(s->bs, m->qy[j].qv, type == MB_INTRA16 ? 15 : 16, p, nz >> j & 1 ? m->maskY[j] : 0);
            else
                *p = 0;
        }
        for(int i = 0; i < 4; i++)
        {
            top[i] = c[1 + i];
            left[i] = c[7 - i];
        }
    }
    else
        for(int i = 0; i < 4; i++)
            top[i] = left[i] = 0;
    if(cbpc)
    {
        uint8_t d[3] = { 17, 0, 17 }; // context of chroma DC
        h264e_vlc_encode(s->bs, m->quantDcU, 4, d + 1, dcMask(m->quantDcU, 4));
        h264e_vlc_encode(s->bs, m->quantDcV, 4, d + 1, dcMask(m->quantDcV, 4));
    }
    if(cbpc == 2)
    {
        for(uint32_t p = 0; p < 2; p++)
        {
            quant_t *q = p ? m->qv : m->qu;
            uint8_t d[5] = { left[5 + p * 2], left[4 + p * 2], 0, top[4 + p * 2], top[5 + p * 2] };
            for(uint32_t n = 0; n < 4; n++)
                putCoeffs(s->bs, q[n].qv, 15, d + 2 + (n & 1) - (n >> 1), nzc[p] >> n & 1 ? m->maskC[p][n] : 0);
            top[4 + p * 2] = d[1];
            top[5 + p * 2] = d[2];
            left[4 + p * 2] = d[3];
            left[5 + p * 2] = d[2];
        }
    }
    else
        for(int i = 4; i < 8; i++)
            top[i] = left[i] = 0;
}

static void encodeIntra(Slice *s, uint32_t x, uint32_t y, int avail, uint32_t interCost, bool *done)
{
    const Enc *e = s->e;
    Scratch *m = &s->s;
    loadNeighbours(s, x, y, avail);
    const pix_t *l = avail & AVAIL_L ? m->left : NULL, *t = avail & AVAIL_T ? m->top : NULL;
    int mode = chooseMode16(m->inp, avail, e->qp);
    h264e_intra_predict_16x16(m->pred[1], l, t, mode);
    uint32_t cost = sad16(m->inp, 16, m->pred[1], ~0u) +
                    (uint32_t)(MUL_LAMBDA(mode == 0 ? 1 : 3, g_lambda_q4[e->qp]) + g_lambda_i16_q4[e->qp]);
    *done = cost < interCost;
    if(!*done)
        return;
    int type = MB_INTRA16;
    const pix_t *pred = m->pred[1];
    uint32_t nz = 0;
    if(e->key)
    {
        if(encodeIntra4(s, x, avail, m->pred[0], &nz) < cost)
        {
            type = MB_INTRA4;
            pred = m->pred[0];
        }
        else
        {
            nz = 0;
            s->mode4Left = s->mode4Top[x] = 0x02020202;
        }
    }
    h264e_intra_predict_chroma(m->predC, l ? l + 16 : NULL, t ? t + 16 : NULL, mode);
    codeBlock(s, x, y, type, mode, (Mv){ { 0, 0 } }, pred, NULL, nz);
    setMv(s, x, y * MBX + x, (Mv){ .u32 = MV_INTRA });
}

static void encodeInter(Slice *s, uint32_t x, uint32_t y, bool same)
{
    Enc *e = s->e;
    Scratch *m = &s->s;
    uint32_t n = y * MBX + x;
    int avail = availFlags(s, x, y);
    Mv pred = predictMv(s, x, avail), skip = { .u32 = 0 }, zero = { .u32 = 0 };
    if((avail & AVAIL_L) && (avail & AVAIL_T) && s->mvLeft.u32 != 0 && s->mvTop[x].u32 != 0)
        skip = pred;
    if(same)
    {
        // The reference already has these pixels: nothing to do but say so
        if(skip.u32 == 0)
            s->skipRun++;
        else
        {
            UE((uint32_t)s->skipRun);
            s->skipRun = 0;
            UE(0);
            SE(-pred.x);
            SE(-pred.y);
            UE(0);
        }
        setMv(s, x, n, zero);
        clearNnz(s, x);
        return;
    }
    loadBlock(e->frame, x, y, m);

    const pix_t *ref = e->ref[0] + y * 16 * REF_STRIDE + x * 16;
    Range range = mvRange(e, x, y);
    uint32_t thr = g_skip_thr_inter[e->qp], sad4[4], best = ~0u, skipCost = ~0u;
    Mv mv = zero;
#define REF_AT(mv) (ref + ((mv).y >> 2) * REF_STRIDE + ((mv).x >> 2))

    bool skipAllowed = mvAllowed(&range, skip), skipSub = ((skip.x | skip.y) & 3) != 0;
    if(skipAllowed)
    {
        if(skipSub)
        {
            predictLuma(REF_AT(skip), REF_STRIDE, skip.x & 3, skip.y & 3, m->pred[0]);
            sad8x4(m->inp, 16, m->pred[0], sad4);
        }
        else
            sad8x4(REF_AT(skip), REF_STRIDE, m->inp, sad4);
        uint32_t sum = sad4[0] + sad4[1] + sad4[2] + sad4[3];
        if(MAX(MAX(sad4[0], sad4[1]), MAX(sad4[2], sad4[3])) < thr)
        {
            predictChroma(e, x, y, skip, m->predC);
            if(sad8(m->inpC, 16, m->predC) < thr && sad8(m->inpC + 8, 16, m->predC + 8) < thr)
            {
                if(skip.u32 != 0)
                {
                    pix_t *o = rowMem(s, y);
                    if(skipSub)
                        copy16(o + x * 16, ROW_STRIDE, m->pred[0], 16, 16);
                    else
                        copy16(o + x * 16, ROW_STRIDE, REF_AT(skip), REF_STRIDE, 16);
                    copy8(o + ROW_STRIDE * 16 + x * 8, ROW_STRIDE, m->predC, 16, 8);
                    copy8(o + ROW_STRIDE * 16 + ROW_STRIDE / 2 + x * 8, ROW_STRIDE, m->predC + 8, 16, 8);
                    s->coded[y] |= 1u << x;
                }
                s->skipRun++;
                setMv(s, x, n, skip);
                clearNnz(s, x);
                return;
            }
        }
        if(skipSub)
            skipCost = sum + mvCost(e, skip, pred); // compared with the search's result
        else
        {
            best = sum + mvCost(e, skip, pred);
            mv = skip;
        }
    }

    // Full-pel candidates, then a small diamond around the best
    Mv cand[6] = { pred, zero, e->mvLast[n], s->mvLeft, s->mvTop[x], s->mvTop[x + 1] };
    uint32_t tried[6], numTried = 0;
    for(uint32_t i = 0; i < 6; i++)
    {
        if((i == 3 && !(avail & AVAIL_L)) || (i == 4 && !(avail & AVAIL_T)) || (i == 5 && !(avail & AVAIL_TR)) ||
           cand[i].u32 == MV_INTRA)
            continue;
        Mv v = { { (int16_t)((cand[i].x + 2) & ~3), (int16_t)((cand[i].y + 2) & ~3) } };
        v.y = (int16_t)MAX(range.y0 * 4, MIN(range.y1 * 4, v.y));
        v.x = (int16_t)MAX(range.x0 * 4, MIN(range.x1 * 4, v.x));
        bool seen = best != ~0u && v.u32 == mv.u32;
        for(uint32_t j = 0; j < numTried; j++)
            seen = seen || tried[j] == v.u32;
        if(seen)
            continue;
        tried[numTried++] = v.u32;
        uint32_t cost = mvCost(e, v, pred);
        cost += sad16(REF_AT(v), REF_STRIDE, m->inp, best > cost ? best - cost : 0);
        if(cost < best)
        {
            best = cost;
            mv = v;
        }
    }
    static const int8_t dirs[4][2] = { { 4, 0 }, { -4, 0 }, { 0, 4 }, { 0, -4 } };
    uint32_t around[4] = { ~0u, ~0u, ~0u, ~0u };
    for(uint32_t steps = 0; steps < 24; steps++)
    {
        uint32_t back = best; // the center's, a neighbour of the next one
        int move = -1;
        for(int d = 0; d < 4; d++)
        {
            if(around[d] != ~0u)
                continue;
            Mv v = { { (int16_t)(mv.x + dirs[d][0]), (int16_t)(mv.y + dirs[d][1]) } };
            if(!inRange(&range, v.x >> 2, v.y >> 2, 0))
                continue;
            around[d] = sad16(REF_AT(v), REF_STRIDE, m->inp, ~0u) + mvCost(e, v, pred);
            if(around[d] < best)
            {
                best = around[d];
                move = d;
            }
        }
        if(move < 0)
            break;
        mv.x = (int16_t)(mv.x + dirs[move][0]);
        mv.y = (int16_t)(mv.y + dirs[move][1]);
        around[0] = around[1] = around[2] = around[3] = ~0u;
        around[move ^ 1] = back;
    }

    // Quarter-pel: where the SADs say that the minimum is
    pix_t *luma = NULL;
    if(inRange(&range, mv.x >> 2, mv.y >> 2, 5) && best > 2 * thr)
    {
        int q[2];
        for(int a = 0; a < 2; a++)
        {
            uint32_t plus = around[2 * a], minus = around[2 * a + 1];
            q[a] = 0;
            if(plus == ~0u || minus == ~0u)
                continue;
            int p = MAX((int)(plus - best), 0), i = MAX((int)(minus - best), 0), w = MAX(MAX(p, i), 1);
            int f = 4 * (i - p); // in 1/2 quarter pixels * w
            q[a] = (f + (f < 0 ? -w : w)) / (2 * w);
        }
        if(ABS(q[0]) == 2 && q[1] != 0)
            q[0] /= 2, q[1] = q[1] < 0 ? -1 : 1;
        else if(ABS(q[1]) == 2 && q[0] != 0)
            q[1] /= 2;
        Mv v = { { (int16_t)(mv.x + q[0]), (int16_t)(mv.y + q[1]) } };
        if(v.u32 != mv.u32 && mvAllowed(&range, v))
        {
            predictLuma(REF_AT(v), REF_STRIDE, v.x & 3, v.y & 3, m->pred[1]);
            uint32_t cost = sad16(m->pred[1], 16, m->inp, ~0u) + mvCost(e, v, pred);
            if(cost < best)
            {
                best = cost;
                mv = v;
                luma = m->pred[1];
            }
        }
    }
    if(skipCost <= best)
    {
        best = skipCost;
        mv = skip;
        luma = m->pred[0]; // still there
    }
    else if(luma == NULL)
    {
        luma = m->pred[0];
        copy16(luma, 16, REF_AT(mv), REF_STRIDE, 16);
    }

    if(best > 1200 || best > 40 * (uint32_t)e->qp)
    {
        // pred[1] may be in use: the intra prediction goes there
        if(luma == m->pred[1])
        {
            copy16(m->pred[0], 16, luma, 16, 16);
            luma = m->pred[0];
        }
        bool done;
        encodeIntra(s, x, y, avail, best + (uint32_t)MUL_LAMBDA(1, g_lambda_q4[e->qp]), &done);
        if(done)
            return;
    }
    sad8x4(luma, 16, m->inp, sad4);
    for(int i = 0; i < 4; i++)
        if(sad4[i] < thr)
            sad4[i] = 0;
    predictChroma(e, x, y, mv, m->predC);
    codeBlock(s, x, y, MB_INTER, 0, (Mv){ { (int16_t)(mv.x - pred.x), (int16_t)(mv.y - pred.y) } }, luma, sad4, 0);
    setMv(s, x, n, mv);
#undef REF_AT
}

static void encodeSlice(void *arg, uint32_t index)
{
    Enc *e = arg;
    Slice *s = &e->slice[index];
    const CodecFrame *f = e->frame;
    uint32_t bpp = bytesPerPixel(f->format);
    h264e_bs_init_bits(s->bs, s->out);
    putSliceHeader(s);
    s->skipRun = 0;
    s->waiting = 0;
    s->outBytes = 0;
    s->mode4Left = ~0u;
    memset(s->mode4Top, 0xFF, sizeof(s->mode4Top));
    memset(s->nnzTop, 64, sizeof(s->nnzTop));
    s->mvTop[MBX].u32 = MV_INTRA;
    for(uint32_t y = s->firstRow; y < s->endRow; y++)
    {
        // Rows that no macroblock from here on refers to any more
        if(y > s->firstRow + DELAY)
        {
            uint32_t r = y - DELAY - 1;
            if(s->firstRow == 0 || r >= s->firstRow + DELAY)
                commitRow(s, r);
        }
        s->coded[y] = 0;
        s->waiting |= 1u << y;
        memset(s->nnzLeft, 64, sizeof(s->nnzLeft));
        s->mode4Left = ~0u;
        s->mvLeft.u32 = s->mvTopLeft.u32 = MV_INTRA;
        uint32_t cost = 0;
        const uint8_t *src = f->fb + y * 16 * f->stride;
        for(uint32_t x = 0; x < MBX; x++, src += 16 * bpp)
        {
            if(s->outEnd - (uint8_t *)s->bs->buf < MB_MAX_BYTES)
                return; // outBytes 0
            uint32_t n = y * MBX + x, h = blockHash(f, src, bpp);
            bool same = !e->key && h == e->hash[n] && e->mbQp[n] <= e->qp;
            e->hash[n] = h;
            if(!same)
                e->mbQp[n] = (uint8_t)e->qp;
            uint32_t before = h264e_bs_get_pos_bits(s->bs);
            if(e->key)
            {
                bool done;
                loadBlock(f, x, y, &s->s);
                encodeIntra(s, x, y, availFlags(s, x, y), ~0u, &done);
            }
            else
                encodeInter(s, x, y, same);
            cost += same ? 1 : 8 + (h264e_bs_get_pos_bits(s->bs) - before) / 32;
        }
        e->rowCost[y] = cost;
    }
    if(s->skipRun)
        UE((uint32_t)s->skipRun);
    s->outBytes = endBits(s->bs);
}

// ---------------------------------------------------------------------------

static size_t workSize(uint32_t w, uint32_t h, uint32_t cores)
{
    if(w != MBX * 16 || h % 16 != 0 || h > MAX_MBY * 16 || h < 128)
        return 0;
    return ((sizeof(Enc) + 31) & ~(size_t)31) + MIN(MAX(cores, 1u), (uint32_t)MAX_SLICES) * sizeof(Slice) +
           (size_t)REF_STRIDE * (h + 2 * GUARD) * 3 / 2;
}

static bool init(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    Enc *e = work;
    if(workSize(w, h, env->cores) == 0 || size < workSize(w, h, env->cores))
        return false;
    memset(e, 0, sizeof(*e));
    e->env = *env;
    e->width = w;
    e->mby = h / 16;
    e->slices = MIN(MAX(env->cores, 1u), (uint32_t)MAX_SLICES);
    e->needKey = true;
    e->qpTables = -1;
    e->slice = (Slice *)((uint8_t *)work + ((sizeof(Enc) + 31) & ~(size_t)31));
    e->refMem = (pix_t *)(e->slice + e->slices);
    memset(e->refMem, 0, (size_t)REF_STRIDE * (h + 2 * GUARD) * 3 / 2);
    for(uint32_t i = 0; i < e->slices; i++)
        e->slice[i].e = e;
    uint32_t luma = REF_STRIDE * (h + 2 * GUARD);
    e->ref[0] = e->refMem + GUARD * REF_STRIDE + GUARD;
    e->ref[1] = e->refMem + luma + GUARD / 2 * REFC_STRIDE + GUARD / 2;
    e->ref[2] = e->ref[1] + luma / 4;
    for(uint32_t i = 0; i < e->mby; i++)
        e->rowCost[i] = 1;
    return true;
}

static size_t encodeOnce(Enc *e, uint8_t *out, size_t cap)
{
    uint8_t *end = out + cap, *d = out;
    uint32_t total = 0, sum = 0, row = 0;
    for(uint32_t y = 0; y < e->mby; y++)
        total += e->rowCost[y] + 2;
    for(uint32_t i = 0; i < e->slices; i++)
    {
        // At least 4 rows each: the first DELAY rows and the ring do not overlap in time
        Slice *s = &e->slice[i];
        uint32_t rest = (e->slices - 1 - i) * 4;
        s->firstRow = row;
        while(row < e->mby - rest && (row < s->firstRow + 4 || i == e->slices - 1 || sum * e->slices < total * (i + 1)))
            sum += e->rowCost[row++] + 2;
        s->endRow = row;
        uintptr_t a = (uintptr_t)out + cap * s->firstRow / e->mby + SLICE_GAP, b = (uintptr_t)out + cap * row / e->mby;
        s->out = (uint8_t *)((a + 3) & ~(uintptr_t)3);
        s->outEnd = (uint8_t *)b;
    }
    if(e->slices > 1 && e->env.cores > 1)
        e->env.run(e->env.user, encodeSlice, e, e->slices);
    else
        encodeSlice(e, 0);
    for(uint32_t i = 0; i < e->slices; i++)
    {
        if(e->slice[i].outBytes == 0)
            return 0;
        for(uint32_t y = e->slice[i].firstRow; y < e->slice[i].endRow; y++)
            if(e->slice[i].waiting >> y & 1)
                commitRow(&e->slice[i], y);
    }
    if(e->key)
        d = putHeaders(e, d, end);
    for(uint32_t i = 0; i < e->slices && d != NULL; i++)
        d = putNal(d, end, e->key ? 0x65 : 0x61, e->slice[i].out, e->slice[i].outBytes);
    return d == NULL ? 0 : (size_t)(d - out);
}

// About the PSNR of Telescope's JPEG at the same quality
static int qualityToQp(int quality)
{
    static const uint8_t at[11] = { 48, 45, 41, 38, 36, 34, 32, 29, 26, 20, 10 }; // quality 0, 10 .. 100
    quality = quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    int i = quality / 10, f = quality % 10;
    return f == 0 ? at[i] : (at[i] * (10 - f) + at[i + 1] * f + 5) / 10;
}

static size_t encode(void *work, const CodecFrame *frame, int quality, bool key, uint8_t *out, size_t cap)
{
    Enc *e = work;
    if(frame->width != e->width || frame->height != e->mby * 16 || ((uintptr_t)frame->fb & 3) || (frame->stride & 3) ||
       frame->format > JPEG_FMT_RGBA4 || cap < 0x8000)
        return 0;
    e->frame = frame;
    int qp = qualityToQp(quality);
    size_t size = 0;
    // No room: again as a key frame with less quality (the reference picture may be half done)
    for(int attempt = 0; attempt < 4 && size == 0; attempt++)
    {
        e->key = key || e->needKey;
        if(e->key)
        {
            e->frameNum = 0;
            e->idrId ^= 1;
        }
        setQuant(e, MAX(QP_MIN, MIN(QP_MAX, qp)), e->key);
        size = encodeOnce(e, out, cap);
        e->needKey = size == 0;
        qp += 8;
    }
    e->frameNum++;
    return size;
}

const Codec codecH264 = { "h264", workSize, init, encode };
