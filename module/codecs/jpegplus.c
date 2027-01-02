// JPEG with everything that still decodes as JPEG (codecJpegPlus), and the same plus blocks copied
// from the previous image and lossless blocks of few colors (codecMotionCopy), and that plus a
// memory of earlier blocks (codecBlockMemory).
//
// What saves bytes compared to jpegbase.c:
//  - Huffman tables made for the picture (from the frames before: still one pass), sent only when
//    they pay; no JPEG headers, the client puts them together from what it has
//  - a dead zone in the quantizer and no lone +-1 after a long run of zeros
//  - changed blocks are normally coded in place in a 4:2:0 image (unchanged blocks cost about a
//    byte there); the packed 4:4:4 image is for a few blocks, with color steps to match 4:2:0
//  - motion copy: blocks that are exactly a block of the previous image at an offset of up to
//    32 pixels (scrolling), and blocks of up to 16 colors without any loss
//
//  - block memory: blocks that come back (menu pages, digits, animated tiles) as an index
//
// Packet (numbers little-endian, blocks are 16x16 pixels, 15 per row, n = 375 or 300 blocks):
//   u8 kind      0: the image is the same (only block memory: flags follow), 1: a JPEG of the whole
//                image, 2: blocks, each with a mode
//   u8 flags     bit0: table set, and for kind 2 the layout of the JPEG: 0 in place, 1 packed
//                bit1: there is a JPEG, bit2: DQT follows, bit3: DHT follows,
//                bit4: the map of modes is run-length coded, bit5: the memory is on (see below),
//                bit6: the map has modes up to 4
//   u8 row, rows the JPEG's rows of blocks (in place: at block row `row` of the image)
//   u16 restart  the JPEG's restart interval in its MCUs, 0: none
//   u8 reset     1: key frame, clear the block memory and its counters before anything else
//   u8 bits      key frame: MEM_BITS, the memory has 2^bits slots (0: this codec has none); else 0
//   [DQT]        134 bytes, a complete DQT segment (both tables), replaces the one of the table set
//   [DHT]        a complete DHT segment (FF C4, u16 BE length, all four tables), the same
//   kind 2:
//   [map]        mode of each block: 0 as it was, 1 copy, 2 JPEG, 3 colors. Plain: 2 bits per
//                block, the first in bits 0-1. Run-length: u8 mode << 6 | (run - 1) until n blocks.
//                With flag bit6, mode 4 is a block of the memory; 3 bits per block (block i at bit
//                3 * i, low bits first), run-length: u8 mode << 5 | (run - 1)
//   [copies]     if any block has mode 1: u8 v, then v * (s8 dy, s8 dx); if v > 1, a 4-bit index
//                per such block, the first in the low half of each byte. The block at (y, x) is the
//                PREVIOUS image's 16x16 pixels at (y + dy, x + dx): read before anything is changed
//   [colors]     if any block has mode 3: u8 c, then (c + 1) * (u8 r, g, b); then per such block
//                u8 k - 1 (1..16 colors), k * u8 color; if k > 1: u16 mask (bit y: row y is like the
//                row above) and for the other rows 16 indices of b bits (b = 1 for k = 2, 2 for
//                k <= 4, 3 for k <= 8, else 4), all in one bit string, high bits first, then padded
//   [memory]     if any block has mode 4, a bit string (high bits first, padded): per such block 1:
//                the slot after the last one (the first time: after slot MEM_SLOTS - 1), or 0 and
//                the slot (MEM_BITS bits)
//   [scan]       the rest: entropy-coded data, without EOI. The JPEG to decode is
//                SOI, DQT, DHT, SOF0 (240 x 16 * rows; Y 2x2, packed: 1x1), DRI if restart, SOS, scan, EOI
// In place: paste the blocks of mode 2 from the same place of the JPEG; its other blocks mean
// nothing. Packed: the JPEG holds only the blocks of mode 2, in order, 15 per row.
// Block memory: MEM_SLOTS = 2^MEM_BITS (16384) slots of 16x16 pixels as the client shows them, with a `used` bit each, a
// position `next`, and per block of the screen the counters coded and still. All 0 at a reset. After
// (not while) the modes 1-3 of a packet are applied, for every block in order:
//   mode 0:       still += 1 (at most 255); if still == 3 and coded > MEM_CODED: store the block
//   mode 1:       still = coded = 0
//   mode 4:       show the slot's pixels, used[slot] = 1, still = coded = 0
//   modes 2, 3:   if still >= 3: coded = 0; still = 0; coded += 1 (at most 255);
//                 if coded <= MEM_CODED and it is not mode 3 with one color: store the block
// "Store" does nothing unless flag bit5 is set: while used[next]: used[next] = 0, next += 1
// (mod MEM_SLOTS); then the pixels go to slot next, next += 1. Kind 0 counts as mode 0 for every
// block, kind 1 as mode 2. So what changes all the time (3D) does not push the rest out.
// The tables are kept per table set; after a key frame (kind 1 with both tables) no older one is used.

#include <string.h>

#define jpegInit            jppJpegInit
#define jpegInitChroma      jppJpegInitChroma
#define jpegEncode          jppJpegEncode
#define jpegMcuHashes       jppJpegMcuHashes
#define jpegBytesPerPixel   jppJpegBytesPerPixel
#include "../source/jpeg.c"
#include "codec.h"

#define MCUX        15
#define MAX_MCUS    (MCUX * 25)
#define MAX_JOBS    13
#define MAX_LEN     14      // longest Huffman code: with the value's bits at most 24
#define PKT_HEADER  8
#define MCU_ROOM    1600    // worst case of a 4:2:0 block (6 * 64 * 24 bits), more than any real one
#define RANGE       32      // longest offset of a copied block
#define RING_EXTRA  48      // >= RANGE + 16
#define MAX_VECS    16
#define NVALS       (12 + 162)

enum { M_SAME, M_COPY, M_JPEG, M_COLOR, M_MEM }; // modes, as in the packet
enum { C_FLAT, C_NEAR, C_CODE };            // what the JPEG needs of a block

#ifndef JPP_ROUND       // rounding of AC coefficients, of 65536 (32768: to the nearest)
#define JPP_ROUND 26000
#endif
#ifndef JPP_LONE        // a last +-1 after this many zeros is dropped
#define JPP_LONE 10
#endif

#ifndef JPP_TABLE_USES  // new Huffman tables pay within this many frames
#define JPP_TABLE_USES 2
#endif

#ifndef MEM_BITS        // block memory: 2^MEM_BITS blocks (the client: 768 bytes each)
#define MEM_BITS 14
#endif
#define MEM_SLOTS       (1u << MEM_BITS)
#define MEM_BUCKETS     (MEM_SLOTS / 4)
#define MEM_WAYS        8       // a bucket is one cache line, half full on average
#define MEM_CODED       8       // blocks that changed more often than this in a row are not stored
#define MEM_WORSE       6       // a stored block may be this much below the current quality
#define MEM_WINDOW      60      // images per decision whether the memory helps
#define MEM_PAUSE       240     // images without it, then it is tried again
#define MEM_LOSSLESS    255     // "quality" of blocks of few colors

// The console's side of the block memory: no pixels. A lookup reads one cache line (a bucket) and,
// only if a tag fits, the slot's hashes. Buckets may point to slots that hold something else by now
// (replaced, or from before a reset): the slot's hashes and `filled` tell, so nothing has to be
// taken out of them and a reset clears 2 KB. A bucket keeps its latest entries; one that is
// pushed out (rare) only costs a hit, the client does not know about buckets.
typedef struct Memory {
    struct { uint16_t tag, slot; } bucket[MEM_BUCKETS][MEM_WAYS]; // 32-byte aligned, the newest first
    uint32_t hash[MEM_SLOTS][2];        // of the 16-bit values, of the source pixels
    uint8_t quality[MEM_SLOTS], used[MEM_SLOTS / 8];
    uint8_t coded[MAX_MCUS], still[MAX_MCUS], lastQuality[MAX_MCUS];
    uint16_t slotOf[MAX_MCUS];
    uint32_t pos, filled;       // slots from `filled` on are empty
    bool on;
    uint32_t images, lookups, hits;     // of this window; images counts down while off
} Memory;

typedef struct Huff {
    uint32_t dc[2][16], ac[2][256]; // code << 8 | length
    uint8_t vals[2][NVALS];         // symbols by falling frequency: 12 DC, 162 AC (the next sort starts there)
    uint32_t count[2][16 + 256];    // decaying statistics: DC, AC
    bool sentDht, sentDqt;
} Huff;

#if defined(__ARM_FEATURE_SIMD32) && defined(__ARM_FEATURE_DSP)
static inline uint32_t uadd16(uint32_t a, uint32_t b) { return (uint32_t)__uadd16((uint16x2_t)a, (uint16x2_t)b); }
static inline uint32_t uqsub16(uint32_t a, uint32_t b) { return (uint32_t)__uqsub16((uint16x2_t)a, (uint16x2_t)b); }
#else
static inline uint32_t uadd16(uint32_t a, uint32_t b) { return ((a + b) & 0xFFFF) | ((a & 0xFFFF0000u) + (b & 0xFFFF0000u)); }
static inline uint32_t uqsub16(uint32_t a, uint32_t b)
{
    uint32_t lo = (a & 0xFFFF) > (b & 0xFFFF) ? (a & 0xFFFF) - (b & 0xFFFF) : 0;
    return lo | ((a >> 16) > (b >> 16) ? (a >> 16) - (b >> 16) : 0) << 16;
}
#endif

// The quantizer's tables in the order of the transform's results (zigzagT)
typedef struct Quant {
    const uint32_t *qmul;
    int16_t limit[64] __attribute__((aligned(4))); // the largest coefficient that becomes 0
    uint8_t zigzag[64];
} Quant;

typedef struct Job {
    uint32_t count[2][16 + 256];
    uint8_t *out, *end, *p;
    bool ok;
} Job;

typedef struct Plus {
    JpegEncoder enc[2];
    Quant quant[2][2];      // [table set][brightness, color]
    Huff huff[2];
    Job job[MAX_JOBS];
    const CodecEnv *env;
    int quality;
    uint32_t width, height, n, rows;
    bool motion;
    Memory *mem;                // NULL: no block memory
    // The frame being encoded
    const CodecFrame *f;
    uint32_t set, jpegRow, sliceRows, numCoded;
    uint8_t mode[MAX_MCUS], cls[MAX_MCUS];
    uint16_t list[MAX_MCUS];
    uint32_t hash[2][MAX_MCUS], cur;
    uint32_t cost[2];           // bytes per coded block, 1/16
    // Motion copy
    int8_t vec[MAX_VECS][2];    // recent offsets, the latest first
    uint32_t numVecs, searches, frameNo; // searches: blocks to search per image, fewer while none is found
    uint8_t vecOf[MAX_MCUS];    // index into frameVec
    int8_t frameVec[MAX_VECS][2];
    uint32_t numFrameVecs;
    uint32_t firstPixel[MAX_MCUS]; // of each block
    uint32_t origin;            // ring row of the previous image's row 0
    uint8_t noColors[MAX_MCUS]; // tryColors refused the block last time
    uint32_t colors[256], numColors;
    uint16_t colorSlot[512];    // hash table: index + 1
    uint32_t colorLen;
    uint8_t colorData[0x3000];
    uint16_t ring[];            // previous image, one 16-bit value per pixel, (height + RING_EXTRA) rows
} Plus;

// ---------------------------------------------------------------------------
// Bit writer: whole words. `free` bits of buf are unused, its used ones are the low ones.

typedef struct Bits {
    uint8_t *p;
    uint32_t buf;
    int free;
} Bits;

static inline __attribute__((always_inline)) void put(Bits *w, uint32_t bits, int size)
{
    int room = w->free - size;
    if(__builtin_expect(room >= 0, 1))
    {
        w->buf = w->buf << size | bits;
        w->free = room;
        return;
    }
    uint32_t v = w->buf << w->free | bits >> -room;
    w->buf = bits;
    w->free = room + 32;
    uint8_t *p = w->p;
    if(__builtin_expect(((~v - 0x01010101u) & v & 0x80808080u) == 0, 1)) // no FF byte
    {
        v = __builtin_bswap32(v);
        memcpy(p, &v, 4);
        w->p = p + 4;
        return;
    }
    for(int i = 24; i >= 0; i -= 8)
    {
        uint8_t b = (uint8_t)(v >> i);
        *p++ = b;
        if(b == 0xFF)
            *p++ = 0;
    }
    w->p = p;
}

static void finishBits(Bits *w)
{
    int used = 32 - w->free, pad = -used & 7;
    uint32_t v = w->buf << pad | ((1u << pad) - 1);
    for(int i = used + pad - 8; i >= 0; i -= 8)
    {
        uint8_t b = (uint8_t)(v >> i);
        *w->p++ = b;
        if(b == 0xFF)
            *w->p++ = 0;
    }
    w->buf = 0;
    w->free = 32;
}

// ---------------------------------------------------------------------------
// Huffman tables

// Lengths for weights sorted in falling order (Moffat and Katajainen, in place), at most MAX_LEN
static void codeLengths(uint32_t *a, int n, uint8_t *len)
{
    // in rising order for the algorithm
    for(int i = 0; i < n / 2; i++)
    {
        uint32_t t = a[i];
        a[i] = a[n - 1 - i];
        a[n - 1 - i] = t;
    }
    a[0] += a[1];
    int root = 0, leaf = 2, next;
    for(next = 1; next < n - 1; next++)
    {
        if(leaf >= n || a[root] < a[leaf])
        {
            a[next] = a[root];
            a[root++] = (uint32_t)next;
        }
        else
            a[next] = a[leaf++];
        if(leaf >= n || (root < next && a[root] < a[leaf]))
        {
            a[next] += a[root];
            a[root++] = (uint32_t)next;
        }
        else
            a[next] += a[leaf++];
    }
    a[n - 2] = 0;
    for(next = n - 3; next >= 0; next--)
        a[next] = a[a[next]] + 1;
    int avail = 1, used = 0, depth = 0;
    root = n - 2;
    next = n - 1;
    while(avail > 0)
    {
        while(root >= 0 && (int)a[root] == depth)
        {
            used++;
            root--;
        }
        while(avail > used)
        {
            a[next--] = (uint32_t)depth;
            avail--;
        }
        avail = 2 * used;
        depth++;
        used = 0;
    }
    // a[i]: lengths, falling. Limit them and repair the Kraft sum
    uint32_t kraft = 0;
    for(int i = 0; i < n; i++)
    {
        uint32_t l = a[n - 1 - i];
        len[i] = (uint8_t)(l > MAX_LEN ? MAX_LEN : l); // falling weights, rising lengths
        kraft += 1u << (MAX_LEN - len[i]);
    }
    while(kraft > 1u << MAX_LEN)
    {
        int i = n - 1;
        while(len[i] == MAX_LEN)
            i--;
        len[i]++; // the rarest symbol that can get longer
        kraft -= 1u << (MAX_LEN - len[i]);
    }
    // give back what the last step took too much
    for(int i = 0; i < n; i++)
        while(len[i] > 1 && kraft + (1u << (MAX_LEN - len[i])) <= 1u << MAX_LEN && (i == 0 || len[i - 1] < len[i]))
        {
            kraft += 1u << (MAX_LEN - len[i]);
            len[i]--;
        }
}

// Sorts vals by count, returns lengths (len[n]: the code that JPEG forbids, all ones)
static void makeLengths(const uint32_t *count, uint8_t *vals, int n, uint8_t *len)
{
    uint32_t a[163];
    for(int i = 0; i < n; i++)
    {
        uint8_t v = vals[i];
        uint32_t c = count[v] * 8 + 2; // every symbol gets a code
        int j = i;
        for(; j > 0 && a[j - 1] < c; j--)
        {
            a[j] = a[j - 1];
            vals[j] = vals[j - 1];
        }
        a[j] = c;
        vals[j] = v;
    }
    a[n] = 1;
    codeLengths(a, n + 1, len);
}

static void setCodes(uint32_t *table, const uint8_t *vals, const uint8_t *len, int n)
{
    uint32_t code = 0;
    for(int i = 0; i < n; i++)
    {
        table[vals[i]] = code << 8 | len[i];
        code = (code + 1) << (len[i + 1] - len[i]);
    }
}

static uint32_t tableBits(const uint32_t *count, const uint32_t *table, int n)
{
    uint32_t bits = 0;
    for(int i = 0; i < n; i++)
        bits += count[i] * (table[i] & 0xFF);
    return bits;
}

// New tables from the statistics, if they save enough (or always); true: they have to be sent
static bool updateHuff(Huff *h, bool always)
{
    uint8_t len[2][2][163];
    uint32_t before = 0, after = 0;
    for(int c = 0; c < 2; c++)
    {
        makeLengths(h->count[c], h->vals[c], 12, len[c][0]);
        makeLengths(h->count[c] + 16, h->vals[c] + 12, 162, len[c][1]);
        if(!always)
        {
            before += tableBits(h->count[c], h->dc[c], 12) + tableBits(h->count[c] + 16, h->ac[c], 256);
            for(int i = 0; i < 12; i++)
                after += h->count[c][h->vals[c][i]] * len[c][0][i];
            for(int i = 0; i < 162; i++)
                after += h->count[c][16 + h->vals[c][12 + i]] * len[c][1][i];
        }
    }
    // The statistics hold about two frames; a table of ~420 bytes is used for several
    if(!always && before < after + 420 * 8 * 2 / JPP_TABLE_USES)
        return false;
    for(int c = 0; c < 2; c++)
    {
        setCodes(h->dc[c], h->vals[c], len[c][0], 12);
        setCodes(h->ac[c], h->vals[c] + 12, len[c][1], 162);
    }
    return true;
}

static uint8_t *putDhtAll(uint8_t *p, const Huff *h)
{
    uint8_t *start = p;
    *p++ = 0xFF; *p++ = 0xC4;
    p += 2;
    for(int c = 0; c < 2; c++)
        for(int ac = 0; ac < 2; ac++)
        {
            int n = ac ? 162 : 12;
            const uint8_t *vals = h->vals[c] + (ac ? 12 : 0);
            const uint32_t *t = ac ? h->ac[c] : h->dc[c];
            *p++ = (uint8_t)(ac << 4 | c);
            memset(p, 0, 16);
            for(int i = 0; i < n; i++)
            {
                p[(t[vals[i]] & 0xFF) - 1]++;
                p[16 + i] = vals[i];
            }
            p += 16 + n;
        }
    put16(start + 2, (uint32_t)(p - start - 2));
    return p;
}

// Start: statistics as if the standard tables were right
static void resetHuff(Huff *h)
{
    memset(h, 0, sizeof(*h));
    for(int c = 0; c < 2; c++)
    {
        memcpy(h->vals[c], dcVals, 12);
        memcpy(h->vals[c] + 12, c ? acCVals : acYVals, 162);
        const uint8_t *size[2] = { c ? huffDcC.size : huffDcY.size, c ? huffAcC.size : huffAcY.size };
        for(int i = 0; i < 12; i++)
            h->count[c][i] = 65536u >> size[0][i];
        for(int i = 0; i < 162; i++)
            h->count[c][16 + acYVals[i]] = 65536u >> size[1][acYVals[i]];
    }
}

// ---------------------------------------------------------------------------
// Blocks

typedef struct Scan {
    Bits w;
    int dc[3];
} Scan;

static inline int category(int32_t v, uint32_t *bits)
{
    int32_t s = v >> 31;
    uint32_t a = (uint32_t)((v ^ s) - s);
    int n = 32 - __builtin_clz(a);
    *bits = (uint32_t)(v + s) & ((1u << n) - 1);
    return n;
}

static inline void putDc(Bits *w, int diff, const uint32_t *dc, uint32_t *count)
{
    if(diff == 0)
    {
        count[0]++;
        put(w, dc[0] >> 8, (int)(dc[0] & 0xFF));
        return;
    }
    uint32_t bits;
    int n = category(diff, &bits);
    uint32_t e = dc[n];
    count[n]++;
    put(w, e >> 8 << n | bits, (int)(e & 0xFF) + n);
}

// Quantizer with a dead zone (AC only). Most results are 0: two coefficients at a time are compared with
// the largest values that give 0 (limit), and only the others are calculated. q is only written there.
static __attribute__((noinline)) void quantDead(const int16_t *__restrict blk, const Quant *__restrict t,
                                                int16_t *__restrict q, uint32_t *__restrict mask)
{
    const u32a *v = (const u32a *)blk, *limit = (const u32a *)t->limit;
    uint32_t hi = 0, lo = 0;
    for(uint32_t i = 0; i < 32; i += 2)
    {
        uint32_t v0 = v[i], v1 = v[i + 1], l0 = limit[i], l1 = limit[i + 1];
        // v + limit is in 0 .. 2 * limit if |v| <= limit
        uint32_t r0 = uqsub16(uadd16(v0, l0), l0 << 1), r1 = uqsub16(uadd16(v1, l1), l1 << 1);
        if(__builtin_expect((r0 | r1) == 0, 1))
            continue;
#define LEVEL(r, at, value) \
        if(r) \
        { \
            int32_t x = (value), k = t->zigzag[at]; \
            int32_t m = (x * (int32_t)t->qmul[k] + (int32_t)((uint32_t)JPP_ROUND ^ ((uint32_t)(x >> 31) >> 16))) >> QMUL_BITS; \
            q[k] = (int16_t)m; \
            uint32_t bit = (uint32_t)(m != 0) << (~k & 31); \
            if(k < 32) \
                hi |= bit; \
            else \
                lo |= bit; \
        }
        LEVEL(r0 & 0xFFFF, 2 * i, (int16_t)v0)
        LEVEL(r0 >> 16, 2 * i + 1, (int32_t)v0 >> 16)
        LEVEL(r1 & 0xFFFF, 2 * i + 2, (int16_t)v1)
        LEVEL(r1 >> 16, 2 * i + 3, (int32_t)v1 >> 16)
#undef LEVEL
    }
    mask[0] = hi;
    mask[1] = lo;
}

static void setQuant(Quant *t, const uint32_t *qmul)
{
    t->qmul = qmul;
    for(int k = 0; k < 64; k++)
    {
        uint32_t least = qmul[k] == 0 ? 16384 : (65536 - JPP_ROUND + qmul[k] - 1) / qmul[k]; // that gives not 0
        t->limit[zigzagT[k]] = (int16_t)(least > 16384 ? 16383 : least - 1);
        t->zigzag[zigzagT[k]] = (uint8_t)k;
    }
    t->limit[0] = 16383; // DC: not here
}

static inline bool flatBlock(const int16_t *blk)
{
    const u32a *p = (const u32a *)blk;
    uint32_t v = p[0];
    if(v != rotr(v, 16))
        return false;
    for(int i = 1; i < 32; i++)
        if(p[i] != v)
            return false;
    return true;
}

static __attribute__((noinline)) void codeBlock(Scan *s, int16_t *blk, const Quant *quant, int comp,
                                                const Huff *h, Job *job)
{
    int c = comp != 0;
    const uint32_t *ac = h->ac[c], *qmul = quant->qmul;
    uint32_t *count = job->count[c];
    Bits w = s->w;
    if(flatBlock(blk))
    {
        int dc = (blk[0] * 64 * (int32_t)qmul[0] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
        putDc(&w, dc - s->dc[comp], h->dc[c], count);
        s->dc[comp] = dc;
        count[16]++;
        put(&w, ac[0] >> 8, (int)(ac[0] & 0xFF));
        s->w = w;
        return;
    }
    int16_t q[64];
    uint32_t mask[2];
    fdctFast(blk);
    quantDead(blk, quant, q, mask);
    int dc = (blk[0] * (int32_t)qmul[0] + (1 << (QMUL_BITS - 1))) >> QMUL_BITS;
    putDc(&w, dc - s->dc[comp], h->dc[c], count);
    s->dc[comp] = dc;

    mask[0] &= 0x7FFFFFFFu;
    // a lone last +-1 costs many bits and is barely visible
    int half = mask[1] != 0;
    uint32_t m = mask[half];
    if(m != 0)
    {
        int z = __builtin_ctz(m), k = half * 32 + 31 - z;
        if((uint16_t)(q[k] + 1) <= 2)
        {
            uint32_t rest = m & (m - 1);
            int prev = rest ? half * 32 + 31 - __builtin_ctz(rest)
                            : (half && mask[0] ? 31 - __builtin_ctz(mask[0]) : 0);
            if(k - prev > JPP_LONE)
                mask[half] = rest;
        }
    }

    count += 16;
    int last = 0;
    for(int i = 0; i < 2; i++)
    {
        m = mask[i];
        while(m != 0)
        {
            int z = __builtin_clz(m), k = i * 32 + z;
            m &= ~(0x80000000u >> z);
            int run = k - last - 1;
            last = k;
            while(__builtin_expect(run > 15, 0))
            {
                count[0xF0]++;
                put(&w, ac[0xF0] >> 8, (int)(ac[0xF0] & 0xFF));
                run -= 16;
            }
            uint32_t bits;
            int n = category(q[k], &bits);
            uint32_t sym = (uint32_t)(run << 4 | n), e = ac[sym];
            count[sym]++;
            put(&w, e >> 8 << n | bits, (int)(e & 0xFF) + n);
        }
    }
    if(last != 63)
    {
        count[0]++;
        put(&w, ac[0] >> 8, (int)(ac[0] & 0xFF));
    }
    s->w = w;
}

static inline void codeEmpty(Scan *s, int c, const Huff *h, Job *job) // as the block before it
{
    job->count[c][0]++;
    job->count[c][16]++;
    put(&s->w, h->dc[c][0] >> 8, (int)(h->dc[c][0] & 0xFF));
    put(&s->w, h->ac[c][0] >> 8, (int)(h->ac[c][0] & 0xFF));
}

// Rows [row0, row1) of blocks of the image, in place, 4:2:0
static inline __attribute__((always_inline)) bool scanPlace(Plus *s, Job *job, Scan *st, uint32_t row0, uint32_t row1,
                                                            uint32_t format)
{
    const CodecFrame *f = s->f;
    const Quant *quant = s->quant[0];
    const Huff *h = &s->huff[0];
    for(uint32_t i = row0 * MCUX; i < row1 * MCUX; i++)
    {
        if(job->end - st->w.p < MCU_ROOM)
            return false;
        uint32_t cls = s->cls[i];
        if(cls == C_FLAT)
        {
            for(int b = 0; b < 6; b++)
                codeEmpty(st, b > 3, h, job);
            continue;
        }
        int16_t y[4][64] __attribute__((aligned(8))), cb[64] __attribute__((aligned(8))), cr[64] __attribute__((aligned(8)));
        uint32_t v = 0; // the hash is not used: the compiler leaves it out
        convertMcuFast(y, cb, cr, f->fb, format, f->stride, i % MCUX * 16, i / MCUX * 16, &v);
        for(int b = 0; b < 4; b++)
            if(cls == C_CODE)
                codeBlock(st, y[b], &quant[0], 0, h, job);
            else
                codeEmpty(st, 0, h, job);
        codeBlock(st, cb, &quant[1], 1, h, job);
        codeBlock(st, cr, &quant[1], 2, h, job);
    }
    return true;
}

// Rows of the packed image (15 blocks each), 4:4:4
static inline __attribute__((always_inline)) bool scanPacked(Plus *s, Job *job, Scan *st, uint32_t row0, uint32_t row1,
                                                             uint32_t format)
{
    const CodecFrame *f = s->f;
    const Quant *quant = s->quant[1];
    const Huff *h = &s->huff[1];
    for(uint32_t half = row0 * 2; half < row1 * 2; half++)
        for(uint32_t i = half / 2 * MCUX; i < (half / 2 + 1) * MCUX; i++)
        {
            if(job->end - st->w.p < MCU_ROOM)
                return false;
            if(i >= s->numCoded)
            {
                for(int b = 0; b < 6; b++)
                    codeEmpty(st, b % 3 != 0, h, job);
                continue;
            }
            uint32_t at = s->list[i];
            int16_t y[2][64] __attribute__((aligned(8))), cb[2][64] __attribute__((aligned(8))),
                    cr[2][64] __attribute__((aligned(8)));
            convertHalf444(y, cb, cr, f->fb, format, f->stride, at % MCUX * 16, at / MCUX * 16 + (half & 1) * 8);
            for(int b = 0; b < 2; b++)
            {
                codeBlock(st, y[b], &quant[0], 0, h, job);
                codeBlock(st, cb[b], &quant[1], 1, h, job);
                codeBlock(st, cr[b], &quant[1], 2, h, job);
            }
        }
    return true;
}

static void sliceJob(void *arg, uint32_t index)
{
    Plus *s = arg;
    Job *job = &s->job[index];
    uint32_t total = s->set ? (s->numCoded + MCUX - 1) / MCUX : s->rows;
    uint32_t row0 = index * s->sliceRows, row1 = row0 + s->sliceRows < total ? row0 + s->sliceRows : total;
    row0 += s->jpegRow;
    row1 += s->jpegRow;
    Scan st = { .w = { job->out, 0, 32 }, .dc = { 0, 0, 0 } };
    memset(job->count, 0, sizeof(job->count));
#define SCAN(fmt) (s->set ? scanPacked(s, job, &st, row0, row1, fmt) : scanPlace(s, job, &st, row0, row1, fmt))
    switch(s->f->format)
    {
        case JPEG_FMT_RGBA8:  job->ok = SCAN(JPEG_FMT_RGBA8); break;
        case JPEG_FMT_BGR8:   job->ok = SCAN(JPEG_FMT_BGR8); break;
        case JPEG_FMT_RGB565: job->ok = SCAN(JPEG_FMT_RGB565); break;
        case JPEG_FMT_RGB5A1: job->ok = SCAN(JPEG_FMT_RGB5A1); break;
        default:              job->ok = SCAN(JPEG_FMT_RGBA4); break;
    }
    if(job->ok)
        finishBits(&st.w);
    job->p = st.w.p;
}

// The scan of s->rows rows of blocks; returns its end, NULL: no room
static uint8_t *encodeScanData(Plus *s, uint32_t slices, uint8_t *p, uint8_t *end)
{
    uint32_t part = (uint32_t)(end - p) / slices & ~3u;
    bool ok = true;
    for(uint32_t i = 0; i < slices; i++)
    {
        s->job[i].out = p + i * part;
        s->job[i].end = p + (i + 1) * part - 8;
    }
    if(slices == 1)
        sliceJob(s, 0);
    else
        s->env->run(s->env->user, sliceJob, s, slices);
    for(uint32_t i = 0; i < slices; i++)
        ok &= s->job[i].ok;
    uint8_t *w = p;
    for(uint32_t i = 0; i < slices; i++)
    {
        Job *job = &s->job[i];
        if(!ok) // a part was too long for its share: again, one after the other
        {
            job->out = w;
            job->end = end - 8;
            if(job->end <= w)
                return NULL;
            sliceJob(s, i);
            if(!job->ok)
                return NULL;
        }
        else if(job->out != w)
            memmove(w, job->out, (size_t)(job->p - job->out));
        w += job->p - job->out;
        if(i + 1 < slices)
        {
            *w++ = 0xFF;
            *w++ = (uint8_t)(0xD0 + i % 8);
        }
    }
    Huff *h = &s->huff[s->set];
    for(int c = 0; c < 2; c++)
        for(int k = 0; k < 16 + 256; k++)
        {
            uint32_t sum = h->count[c][k] / 2;
            for(uint32_t i = 0; i < slices; i++)
                sum += s->job[i].count[c][k];
            h->count[c][k] = sum;
        }
    return w;
}

// ---------------------------------------------------------------------------
// Motion: the image as one 16-bit value per pixel

// BGR8 and RGBA8: a hash of the pixel. Colors that differ little never have the same one. Blocks
// with any texture can't be mixed up in practice; for plain ones (one pair of colors in 65536)
// "as it was" also compares the real color of a pixel.
#define FOLD_A 0x9E3779B1u

static inline uint32_t *ringRow(Plus *s, uint32_t origin, uint32_t y)
{
    uint32_t total = s->height + RING_EXTRA, r = origin + y;
    return (uint32_t *)(void *)(s->ring + (r >= total ? r - total : r) * 240);
}

static __attribute__((noinline)) void foldRow(const CodecFrame *f, uint32_t y, uint32_t *restrict dst)
{
    const u32a *src = (const u32a *)(f->fb + y * f->stride);
    if(f->format == JPEG_FMT_BGR8)
        for(int i = 0; i < 60; i++, src += 3, dst += 2)
        {
            if((i & 3) == 0)
                __builtin_prefetch((const uint8_t *)src + 128);
            uint32_t a = src[0], b = src[1], c = src[2];
            dst[0] = pkhtb((a >> 24 | (b & 0xFFFF) << 8) * FOLD_A, (a & 0xFFFFFF) * FOLD_A);
            dst[1] = pkhtb((c >> 8) * FOLD_A, (b >> 16 | (c & 0xFF) << 16) * FOLD_A);
        }
    else if(f->format == JPEG_FMT_RGBA8)
        for(int i = 0; i < 120; i++, src += 2)
        {
            if((i & 3) == 0)
                __builtin_prefetch((const uint8_t *)src + 128);
            *dst++ = pkhtb((src[1] >> 8) * FOLD_A, (src[0] >> 8) * FOLD_A);
        }
    else
        memcpy(dst, src, 480);
}

static inline uint32_t load32(const uint16_t *p) // any alignment of 2 bytes: fine on ARMv6
{
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}

// Is the block (rows at cur, 240 values apart, contiguous) the previous image's at (y, x)?
static inline bool sameBlock(Plus *s, const uint16_t *cur, uint32_t origin, int y, int x)
{
    for(uint32_t r = 0; r < 16; r++, cur += 240)
    {
        const uint16_t *ref = (const uint16_t *)ringRow(s, origin, (uint32_t)y + r) + x;
        uint32_t d = 0;
        for(int i = 0; i < 16; i += 4)
            d |= (load32(cur + i) ^ load32(ref + i)) | (load32(cur + i + 2) ^ load32(ref + i + 2));
        if(d != 0)
            return false;
    }
    return true;
}

static inline bool inside(const Plus *s, int y, int x)
{
    return y >= 0 && x >= 0 && y + 16 <= (int)s->height && x + 16 <= 240;
}

// Every offset for one block: the anchor is a pair of pixels that differ
static bool searchBlock(Plus *s, const uint16_t *cur, uint32_t origin, int y, int x, int8_t *vec)
{
    int ay = -1, ax = 0, changes = 0;
    for(int r = 0; r < 16; r += 3)
        for(int i = 0; i < 15; i++)
            if(cur[r * 240 + i] != cur[r * 240 + i + 1])
            {
                changes++;
                if(ay < 0 || (r >= 6 && ay < 6))
                {
                    ay = r;
                    ax = i;
                }
            }
    if(changes < 4)
        return false; // too plain: would match anywhere
    uint32_t anchor = load32(cur + ay * 240 + ax);
    int x0 = x - RANGE < 0 ? 0 : x - RANGE, x1 = x + RANGE > 224 ? 224 : x + RANGE;
    int best = 1 << 30;
    for(int dy = -RANGE; dy <= RANGE; dy++)
    {
        if(y + dy < 0 || y + dy + 16 > (int)s->height)
            continue;
        const uint16_t *ref = (const uint16_t *)ringRow(s, origin, (uint32_t)(y + dy + ay)) + ax;
        for(int rx = x0; rx <= x1; rx++)
        {
            if(__builtin_expect(load32(ref + rx) != anchor, 1))
                continue;
            int dx = rx - x, d = dy * dy + dx * dx;
            if(d < best && d != 0 && sameBlock(s, cur, origin, y + dy, rx))
            {
                best = d;
                vec[0] = (int8_t)dy;
                vec[1] = (int8_t)dx;
            }
        }
    }
    return best != 1 << 30;
}

static void useVec(Plus *s, int8_t dy, int8_t dx, uint32_t i) // block i; keeps s->vec sorted by last use
{
    uint32_t k = 0;
    while(k < s->numVecs && (s->vec[k][0] != dy || s->vec[k][1] != dx))
        k++;
    if(k == s->numVecs)
    {
        if(s->numVecs < MAX_VECS)
            s->numVecs++;
        k = s->numVecs - 1;
    }
    memmove(s->vec[1], s->vec[0], k * 2);
    s->vec[0][0] = dy;
    s->vec[0][1] = dx;
    for(k = 0; k < s->numFrameVecs; k++)
        if(s->frameVec[k][0] == dy && s->frameVec[k][1] == dx)
            break;
    if(k == s->numFrameVecs)
    {
        s->frameVec[k][0] = dy;
        s->frameVec[k][1] = dx;
        s->numFrameVecs++;
    }
    s->vecOf[i] = (uint8_t)k;
}

// ---------------------------------------------------------------------------
// Blocks of few colors

static inline uint32_t pixelKey(const uint8_t *p, uint32_t bpp, uint32_t format)
{
    if(bpp == 2)
        return *(const uint16_t *)(const void *)p;
    return format == JPEG_FMT_BGR8 ? (uint32_t)(p[0] | p[1] << 8 | p[2] << 16) : *(const u32a *)(const void *)p >> 8;
}

static int colorIndex(Plus *s, uint32_t rgb)
{
    uint32_t slot = rgb * FOLD_A >> 23;
    for(; s->colorSlot[slot] != 0; slot = (slot + 1) & 511)
        if(s->colors[s->colorSlot[slot] - 1] == rgb)
            return s->colorSlot[slot] - 1;
    if(s->numColors == 256)
        return -1;
    s->colors[s->numColors++] = rgb;
    s->colorSlot[slot] = (uint16_t)s->numColors;
    return (int)s->numColors - 1;
}

// Writes the block to colorData if that is not (much) longer than its JPEG would be
static __attribute__((noinline)) bool tryColors(Plus *s, uint32_t i)
{
    const CodecFrame *f = s->f;
    uint32_t bpp = bytesPerPixel(f->format), key[16], k = 0, last = 0, same = 0;
    const uint8_t *fb = f->fb + i / MCUX * 16 * f->stride + i % MCUX * 16 * bpp;
    uint8_t idx[16][16];
    int lastIdx = -1;
    for(uint32_t y = 0; y < 16; y++, fb += f->stride)
    {
        if(y > 0 && memcmp(fb, fb - f->stride, 16 * bpp) == 0)
        {
            memcpy(idx[y], idx[y - 1], 16);
            same |= 1u << y;
            continue;
        }
        for(uint32_t x = 0; x < 16; x++)
        {
            uint32_t v = pixelKey(fb + x * bpp, bpp, f->format);
            if(lastIdx < 0 || v != last)
            {
                uint32_t j = 0;
                while(j < k && key[j] != v)
                    j++;
                if(j == k)
                {
                    if(k == 16)
                        return false;
                    key[k++] = v;
                }
                last = v;
                lastIdx = (int)j;
            }
            idx[y][x] = (uint8_t)lastIdx;
        }
    }
    uint32_t rgb[16];
    int lum[16];
    for(uint32_t j = 0; j < k; j++)
    {
        uint8_t px[4] = { 0 };
        int r, g, b;
        if(f->format == JPEG_FMT_RGBA8)
        {
            px[1] = (uint8_t)key[j]; px[2] = (uint8_t)(key[j] >> 8); px[3] = (uint8_t)(key[j] >> 16);
        }
        else
        {
            px[0] = (uint8_t)key[j]; px[1] = (uint8_t)(key[j] >> 8); px[2] = (uint8_t)(key[j] >> 16);
        }
        loadPixel(px, f->format, &r, &g, &b);
        rgb[j] = (uint32_t)(r | g << 8 | b << 16);
        lum[j] = r + 2 * g + b;
    }
    uint32_t bits = k <= 1 ? 0 : (k == 2 ? 1 : (k <= 4 ? 2 : (k <= 8 ? 3 : 4)));
    uint32_t rows = 16 - (uint32_t)__builtin_popcount(same);
    uint32_t size = 1 + k + (k > 1 ? 2 + rows * bits * 2 : 0);
    if(s->colorLen + size + 1 > sizeof(s->colorData) || s->numColors + k > 256)
        return false;
    // Estimate of the JPEG's bytes: 4 + a quarter of the sum, over all neighboring pixels, of
    // about 2 * log2(contrast / quantizer step). Fitted to the sizes of blocks of games.
    if(k > 1)
    {
        uint8_t edge[16][16];
        uint32_t scale = 65536u * 6 / (4u * s->enc[0].dqtY[5]), sum = 0, most = 0;
        for(uint32_t a = 0; a < k; a++)
            for(uint32_t b = a; b < k; b++)
            {
                uint32_t d = (uint32_t)(lum[a] > lum[b] ? lum[a] - lum[b] : lum[b] - lum[a]) * scale >> 16;
                uint32_t e = 31 - (uint32_t)__builtin_clz(1 + d * d / 16);
                edge[a][b] = edge[b][a] = (uint8_t)e;
                most = e > most ? e : most;
            }
        if(size > 4 + most * 480 / 4)
            return false;
        for(uint32_t y = 0; y < 16; y++)
        {
            uint32_t row = 0;
            for(uint32_t x = 1; x < 16; x++)
                row += edge[idx[y][x]][idx[y][x - 1]];
            if(y > 0 && !(same >> y & 1))
                for(uint32_t x = 0; x < 16; x++)
                    row += edge[idx[y][x]][idx[y - 1][x]];
            sum += row;
        }
        if(size > 4 + sum / 4)
            return false;
    }
    else if(size > 5)
        return false;
    uint8_t *p = s->colorData + s->colorLen;
    *p++ = (uint8_t)(k - 1);
    for(uint32_t j = 0; j < k; j++)
        *p++ = (uint8_t)colorIndex(s, rgb[j]);
    if(k > 1)
    {
        *p++ = (uint8_t)same;
        *p++ = (uint8_t)(same >> 8);
        uint32_t buf = 0, cnt = 0;
        for(uint32_t y = 0; y < 16; y++)
        {
            if(same >> y & 1)
                continue;
            for(uint32_t x = 0; x < 16; x++)
            {
                buf = buf << bits | idx[y][x];
                cnt += bits;
                if(cnt >= 8)
                {
                    cnt -= 8;
                    *p++ = (uint8_t)(buf >> cnt);
                }
            }
        }
    }
    s->colorLen = (uint32_t)(p - s->colorData);
    return true;
}

// ---------------------------------------------------------------------------
// Block memory

static uint32_t valueHash(const uint16_t *cur) // of the block's 16-bit values
{
    uint32_t h = MCU_HASH_SEED;
    for(uint32_t r = 0; r < 16; r += 2, cur += 480)
    {
        const u32a *a = (const u32a *)(const void *)cur, *b = (const u32a *)(const void *)(cur + 240);
        for(uint32_t i = 0; i < 8; i++)
            h = hashStep(h, a[i], b[i]);
    }
    return h;
}

static uint32_t sourceHash(const CodecFrame *f, uint32_t i) // of its pixels
{
    uint32_t bpp = bytesPerPixel(f->format), words = 4 * bpp, h = 0x2545F491u;
    uint32_t ignore = f->format == JPEG_FMT_RGBA8 ? 0xFF : 0; // alpha
    const uint8_t *p = f->fb + i / MCUX * 16 * f->stride + i % MCUX * 16 * bpp;
    for(uint32_t r = 0; r < 16; r += 2, p += 2 * f->stride)
    {
        const u32a *a = (const u32a *)(const void *)p, *b = (const u32a *)(const void *)(p + f->stride);
        for(uint32_t k = 0; k < words; k++)
            h = hashStep(h, a[k] | ignore, b[k] | ignore);
    }
    return h;
}

static inline uint32_t memBucket(uint32_t h0)
{
    return h0 >> (32 - (MEM_BITS - 2));
}

static inline uint16_t memTag(uint32_t h0)
{
    return (uint16_t)(h0 >> 2);
}

static void memStore(Memory *m, uint32_t h0, uint32_t h1, uint8_t quality)
{
    uint32_t slot = m->pos;
    while(m->used[slot / 8] >> slot % 8 & 1)
    {
        m->used[slot / 8] &= (uint8_t)~(1u << slot % 8);
        slot = (slot + 1) % MEM_SLOTS;
    }
    m->pos = (slot + 1) % MEM_SLOTS;
    if(slot >= m->filled)
        m->filled = slot + 1;
    m->hash[slot][0] = h0;
    m->hash[slot][1] = h1;
    m->quality[slot] = quality;
    uint32_t b = memBucket(h0), k = 0;
    uint16_t tag = memTag(h0);
    while(k < MEM_WAYS - 1 && m->bucket[b][k].tag != tag) // the same block (at another quality), or the oldest
        k++;
    memmove(&m->bucket[b][1], &m->bucket[b][0], k * sizeof(m->bucket[b][0]));
    m->bucket[b][0].tag = tag;
    m->bucket[b][0].slot = (uint16_t)slot;
}

// The slot of the block if it is there and good enough, or -1
static int memFind(const Memory *m, const CodecFrame *f, uint32_t i, uint32_t h0, int quality, uint32_t *h1, bool *haveH1)
{
    uint32_t b = memBucket(h0);
    uint16_t tag = memTag(h0);
    for(uint32_t k = 0; k < MEM_WAYS; k++)
    {
        if(__builtin_expect(m->bucket[b][k].tag != tag, 1))
            continue;
        uint32_t slot = m->bucket[b][k].slot;
        if(slot >= m->filled || m->hash[slot][0] != h0 || m->quality[slot] + MEM_WORSE < quality)
            continue;
        if(!*haveH1)
        {
            *h1 = sourceHash(f, i);
            *haveH1 = true;
        }
        if(m->hash[slot][1] == *h1)
            return (int)slot;
    }
    return -1;
}

static void memReset(Memory *m)
{
    memset(m->used, 0, sizeof(m->used));
    memset(m->coded, 0, sizeof(m->coded));
    memset(m->still, 0, sizeof(m->still));
    m->pos = m->filled = 0;
}

// Before an image: does it help?
static void memDecide(Memory *m)
{
    if(!m->on)
    {
        if(--m->images == 0)
            m->on = true;
        return;
    }
    if(++m->images < MEM_WINDOW)
        return;
    // Blocks that change all the time are hardly looked up: pure 3D costs nearly nothing and the
    // memory can stay on for its menus. Off: many lookups for nothing.
    bool helps = m->lookups < MEM_WINDOW * 40 || m->hits * 50 >= m->lookups;
    m->images = helps ? 0 : MEM_PAUSE;
    m->on = helps;
    m->lookups = m->hits = 0;
}

// The counters and the store of block i, whose mode is known: as the client does it
static void memUpdate(Plus *s, uint32_t i, const uint16_t *cur, uint32_t h0, uint32_t h1, bool have0, bool have1, bool plain)
{
    Memory *m = s->mem;
    uint32_t mode = s->mode[i];
    bool store = false;
    if(mode == M_SAME)
    {
        if(m->still[i] < 255)
            m->still[i]++;
        store = m->still[i] == 3 && m->coded[i] > MEM_CODED;
    }
    else if(mode == M_JPEG || mode == M_COLOR)
    {
        if(m->still[i] >= 3)
            m->coded[i] = 0;
        m->still[i] = 0;
        if(m->coded[i] < 255)
            m->coded[i]++;
        store = m->coded[i] <= MEM_CODED && !plain;
        m->lastQuality[i] = mode == M_COLOR ? MEM_LOSSLESS : (uint8_t)s->quality;
    }
    else
    {
        m->still[i] = m->coded[i] = 0;
        if(mode == M_MEM)
        {
            uint32_t slot = m->slotOf[i];
            m->used[slot / 8] |= (uint8_t)(1u << slot % 8);
            m->lastQuality[i] = m->quality[slot];
        }
    }
    if(store && m->on)
        memStore(m, have0 ? h0 : valueHash(cur), have1 ? h1 : sourceHash(s->f, i), m->lastQuality[i]);
}

// ---------------------------------------------------------------------------

typedef struct Look { // state of classifyMotion
    uint32_t old;     // ring row of the previous image
    bool key, search, found, hit; // hit: a block of this image came from the memory
} Look;

static inline bool tryCopy(Plus *s, Look *l, uint32_t i, const uint16_t *cur, int y, int x)
{
    for(uint32_t k = 0; k < s->numVecs; k++)
    {
        int8_t dy = s->vec[k][0], dx = s->vec[k][1];
        if(inside(s, y + dy, x + dx) && sameBlock(s, cur, l->old, y + dy, x + dx))
        {
            useVec(s, dy, dx, i);
            return true;
        }
    }
    if(l->search && (i % MCUX ^ i / MCUX * 5) % 4 == 0)
    {
        int8_t v[2];
        l->search = searchBlock(s, cur, l->old, y, x, v); // the next one may have another offset
        if(l->search)
        {
            useVec(s, v[0], v[1], i);
            l->found = true;
            return true;
        }
    }
    return false;
}

static void classifyBlock(Plus *s, Look *l, uint32_t i, const uint16_t *cur)
{
    const CodecFrame *f = s->f;
    Memory *m = s->mem;
    int y = (int)(i / MCUX) * 16, x = (int)(i % MCUX) * 16;
    uint32_t bpp = bytesPerPixel(f->format), h0 = 0, h1 = 0, mode = M_JPEG;
    uint32_t first = pixelKey(f->fb + (uint32_t)y * f->stride + (uint32_t)x * bpp, bpp, f->format);
    bool sameFirst = first == s->firstPixel[i], have0 = false, have1 = false, plain = false;
    s->firstPixel[i] = first;
    if(l->key)
        ;
    else if(sameFirst && sameBlock(s, cur, l->old, y, x))
        mode = M_SAME;
    else if(tryCopy(s, l, i, cur, y, x))
        mode = M_COPY;
    else
    {
        // Blocks that change all the time: a sample of them, and the others once one is found
        // (a menu opens over a 3D scene)
        bool likely = m && (m->coded[i] < MEM_CODED || m->still[i] >= 3);
        if(m && m->on && (likely || l->hit || ((i * 3 + s->frameNo) & 7) == 0))
        {
            h0 = valueHash(cur);
            have0 = true;
            m->lookups += likely && m->images >= 10; // not the first images: everything is new
            int slot = memFind(m, f, i, h0, s->quality, &h1, &have1);
            if(slot >= 0)
            {
                m->hits++;
                l->hit = true;
                m->slotOf[i] = (uint16_t)slot;
                mode = M_MEM;
            }
        }
        // in 3D games nearly all are refused: ask again only every 4th image
        if(mode != M_MEM && !(s->noColors[i] && ((i + s->frameNo) & 3) != 0))
        {
            uint32_t at = s->colorLen;
            s->noColors[i] = !tryColors(s, i);
            if(!s->noColors[i])
            {
                mode = M_COLOR;
                plain = s->colorData[at] == 0;
            }
        }
    }
    s->mode[i] = (uint8_t)mode;
    if(m)
        memUpdate(s, i, cur, h0, h1, have0, have1, plain);
}

// Modes of all blocks; the ring then holds this image
static void classifyMotion(Plus *s, bool key)
{
    uint32_t total = s->height + RING_EXTRA;
    Look l = { .old = s->origin, .key = key };
    uint32_t origin = l.old >= RING_EXTRA ? l.old - RING_EXTRA : l.old + total - RING_EXTRA;
    s->numFrameVecs = s->numColors = s->colorLen = 0;
    memset(s->colorSlot, 0, sizeof(s->colorSlot));
    s->frameNo++;
    if(s->mem)
    {
        memDecide(s->mem);
        if(key)
            memReset(s->mem);
    }
    for(uint32_t row = 0; row < s->height / 16; row++)
    {
        for(uint32_t y = 0; y < 16; y++)
            foldRow(s->f, row * 16 + y, ringRow(s, origin, row * 16 + y));
        const uint16_t *base = (const uint16_t *)ringRow(s, origin, row * 16);
        // While things scroll, every row until the offset is known: blocks before that are lost
        l.search = !key && ((row * 7 + s->frameNo) % 25 < s->searches || (s->searches > 8 && s->numFrameVecs == 0));
        for(uint32_t col = 0; col < MCUX; col++)
            classifyBlock(s, &l, row * MCUX + col, base + col * 16);
    }
    s->origin = origin;
    s->searches = l.found || s->numFrameVecs > 0 ? 10 : (s->searches > 3 ? s->searches - 1 : 3);
    if(s->numFrameVecs == 0 && s->numVecs > 0)
        s->numVecs--; // forget offsets that are not used any more
}

// ---------------------------------------------------------------------------

#define HASH_ROWS 4
static void hashJob(void *arg, uint32_t index)
{
    Plus *s = arg;
    uint32_t total = s->height / 16, step = HASH_ROWS;
    uint32_t row = index * step, end = row + step < total ? row + step : total;
    if(row < end)
        jpegMcuHashes(s->f->fb + row * 16 * s->f->stride, s->f->format, s->f->stride, 240, (end - row) * 16,
                      s->hash[s->cur] + row * MCUX);
}

static void classifyChanges(Plus *s)
{
    for(uint32_t i = 0; i < s->n; i++)
        s->mode[i] = s->hash[s->cur][i] == s->hash[s->cur ^ 1][i] ? M_SAME : M_JPEG;
    s->cur ^= 1;
}

static void setQuality(Plus *s, int quality)
{
    if(quality == s->quality)
        return;
    s->quality = quality;
    jpegInit(&s->enc[0], quality);
    // Packed, 4:4:4: an 8x8 color block covers a quarter of the area it covers in 4:2:0, so the
    // frequency u here is 2u there; the ones 4:2:0 does not have are dropped
    JpegEncoder *e = &s->enc[1];
    *e = s->enc[0];
    uint8_t natural[64];
    for(int k = 0; k < 64; k++)
        natural[zigzag[k]] = e->dqtC[k];
    for(int k = 0; k < 64; k++)
    {
        int v = zigzag[k] >> 3, u = zigzag[k] & 7, q = 255;
        if(u < 4 && v < 4)
            q = natural[v * 16 + u * 2];
        e->dqtC[k] = (uint8_t)q;
        e->qmulC[k] = q == 255 && (u > 3 || v > 3) ? 0
                                                   : (uint32_t)((double)(1u << QMUL_BITS) / (q * aanScale[v] * aanScale[u] * 8.0) + 0.5);
    }
    for(int i = 0; i < 2; i++)
    {
        setQuant(&s->quant[i][0], s->enc[i].qmulY);
        setQuant(&s->quant[i][1], s->enc[i].qmulC);
    }
    s->huff[0].sentDqt = s->huff[1].sentDqt = false;
}

static uint8_t *putMap(Plus *s, uint8_t *p, uint8_t *flags, bool wide)
{
    uint8_t *q = p;
    uint32_t bits = wide ? 3 : 2, plain = (s->n * bits + 7) / 8, most = 1u << (8 - bits);
    for(uint32_t i = 0; i < s->n && (uint32_t)(q - p) < plain;)
    {
        uint32_t run = 1;
        while(i + run < s->n && run < most && s->mode[i + run] == s->mode[i])
            run++;
        *q++ = (uint8_t)(s->mode[i] << (8 - bits) | (run - 1));
        i += run;
    }
    if(wide)
        *flags |= 64;
    if((uint32_t)(q - p) < plain)
    {
        *flags |= 16;
        return q;
    }
    memset(p, 0, plain);
    for(uint32_t i = 0; i < s->n; i++)
    {
        uint32_t at = i * bits, v = (uint32_t)s->mode[i] << at % 8;
        p[at / 8] |= (uint8_t)v;
        if(v > 255)
            p[at / 8 + 1] |= (uint8_t)(v >> 8);
    }
    return p + plain;
}

static uint8_t *putSlots(const Plus *s, uint8_t *p)
{
    uint32_t last = MEM_SLOTS - 1, buf = 0;
    int cnt = 0;
    for(uint32_t i = 0; i < s->n; i++)
    {
        if(s->mode[i] != M_MEM)
            continue;
        uint32_t slot = s->mem->slotOf[i];
        bool next = slot == (last + 1) % MEM_SLOTS;
        buf = next ? buf << 1 | 1 : buf << (1 + MEM_BITS) | slot;
        for(cnt += next ? 1 : 1 + MEM_BITS; cnt >= 8;)
            *p++ = (uint8_t)(buf >> (cnt -= 8));
        last = slot;
    }
    if(cnt > 0)
        *p++ = (uint8_t)(buf << (8 - cnt));
    return p;
}

static size_t encode(void *work, const CodecFrame *f, int quality, bool key, uint8_t *out, size_t cap)
{
    Plus *s = work;
    if(cap < 0x6000 || f->width != s->width || f->height != s->height || ((uintptr_t)f->fb & 3) || (f->stride & 3) ||
       f->format > JPEG_FMT_RGBA4)
        return 0;
    s->f = f;
    setQuality(s, quality < 1 ? 1 : (quality > 100 ? 100 : quality));
    uint32_t count[5] = { 0 };
    bool whole = key;
    if(key)
        for(int i = 0; i < 2; i++)
            s->huff[i].sentDqt = s->huff[i].sentDht = false;
    if(s->motion)
        classifyMotion(s, key);
    else
    {
        if(s->env->cores > 1)
            s->env->run(s->env->user, hashJob, s, (f->height / 16 + HASH_ROWS - 1) / HASH_ROWS);
        else
            jpegMcuHashes(f->fb, f->format, f->stride, 240, f->height, s->hash[s->cur]);
        classifyChanges(s);
    }
    if(!whole)
    {
        for(uint32_t i = 0; i < s->n; i++)
            count[s->mode[i]]++;
        if(count[M_SAME] == s->n)
        {
            out[0] = 0;
            out[1] = s->mem && s->mem->on ? 32 : 0;
            return s->mem ? 2 : 1;
        }
        whole = count[M_JPEG] == s->n;
    }

    // Layout of the JPEG
    s->set = 0;
    s->jpegRow = 0;
    s->rows = s->height / 16;
    s->numCoded = whole ? s->n : count[M_JPEG];
    if(whole)
        memset(s->cls, C_CODE, s->n);
    else if(s->numCoded > 0)
    {
        uint32_t rows = s->height / 16, first = rows, last = 0, near = 0, n = 0;
        memset(s->cls, C_FLAT, s->n);
        for(uint32_t i = 0; i < s->n; i++)
        {
            if(s->mode[i] != M_JPEG)
                continue;
            s->list[n++] = (uint16_t)i;
            uint32_t y = i / MCUX, x = i % MCUX;
            first = y < first ? y : first;
            last = y;
            // decoders blend the color of neighbors into the edges of a block
            for(uint32_t yy = y ? y - 1 : 0; yy <= y + 1 && yy < rows; yy++)
                for(uint32_t xx = x ? x - 1 : 0; xx <= x + 1 && xx < MCUX; xx++)
                {
                    uint8_t *c = &s->cls[yy * MCUX + xx];
                    if(s->mode[yy * MCUX + xx] == M_JPEG)
                        *c = C_CODE;
                    else if(*c == C_FLAT)
                    {
                        *c = C_NEAR;
                        near++;
                    }
                }
        }
        first = first ? first - 1 : 0;
        last = last + 2 < rows ? last + 2 : rows;
        uint32_t place = n * s->cost[0] + near * (s->cost[0] / 5 + 8) + ((last - first) * MCUX - n - near) * 20;
        if(n * s->cost[1] < place)
        {
            s->set = 1;
            s->rows = (n + MCUX - 1) / MCUX;
        }
        else
        {
            s->jpegRow = first;
            s->rows = last - first;
        }
    }

    uint8_t *p = out + PKT_HEADER, *end = out + cap, flags = (uint8_t)(s->set | (s->mem && s->mem->on ? 32 : 0));
    uint32_t restart = 0, slices = 1;
    if(s->numCoded > 0)
    {
        Huff *h = &s->huff[s->set];
        flags |= 2;
        if(!h->sentDqt)
        {
            const JpegEncoder *e = &s->enc[s->set];
            *p++ = 0xFF; *p++ = 0xDB;
            p = put16(p, 2 + 2 * 65);
            *p++ = 0; memcpy(p, e->dqtY, 64); p += 64;
            *p++ = 1; memcpy(p, e->dqtC, 64); p += 64;
            flags |= 4;
            h->sentDqt = true;
        }
        if(updateHuff(h, !h->sentDht))
        {
            p = putDhtAll(p, h);
            flags |= 8;
            h->sentDht = true;
        }
        s->sliceRows = s->rows;
        if(s->env->cores > 1 && s->rows > 2)
        {
            // Small parts (each costs about 10 bytes): a helper that loses its core to the game holds
            // up less, and the cores finish at the same time
            uint32_t want = s->env->cores * 4 > MAX_JOBS ? MAX_JOBS : s->env->cores * 4;
            s->sliceRows = (s->rows + want - 1) / want;
            slices = (s->rows + s->sliceRows - 1) / s->sliceRows;
            restart = slices > 1 ? s->sliceRows * MCUX * (s->set ? 4 : 1) : 0;
        }
    }
    if(!whole)
    {
        p = putMap(s, p, &flags, count[M_MEM] > 0);
        if(count[M_COPY] > 0)
        {
            *p++ = (uint8_t)s->numFrameVecs;
            memcpy(p, s->frameVec, s->numFrameVecs * 2);
            p += s->numFrameVecs * 2;
            if(s->numFrameVecs > 1)
            {
                uint32_t k = 0;
                for(uint32_t i = 0; i < s->n; i++)
                    if(s->mode[i] == M_COPY)
                    {
                        if(k++ & 1)
                            p[-1] |= (uint8_t)(s->vecOf[i] << 4);
                        else
                            *p++ = s->vecOf[i];
                    }
            }
        }
        if(count[M_COLOR] > 0)
        {
            *p++ = (uint8_t)(s->numColors - 1);
            for(uint32_t i = 0; i < s->numColors; i++)
            {
                *p++ = (uint8_t)s->colors[i];
                *p++ = (uint8_t)(s->colors[i] >> 8);
                *p++ = (uint8_t)(s->colors[i] >> 16);
            }
            memcpy(p, s->colorData, s->colorLen);
            p += s->colorLen;
        }
        if(count[M_MEM] > 0)
            p = putSlots(s, p);
    }
    if(s->numCoded > 0)
    {
        uint8_t *scan = p;
        p = encodeScanData(s, slices, p, end);
        if(p == NULL)
            return 0;
        uint32_t c = (uint32_t)(p - scan) * 16 / s->numCoded;
        s->cost[s->set] = (s->cost[s->set] * 3 + c) / 4;
        // the other layout is not measured now: it follows, slowly
        s->cost[s->set ^ 1] = (s->cost[s->set ^ 1] * 15 + (s->set ? c * 7 / 8 : c * 9 / 8)) / 16;
    }
    out[0] = whole ? 1 : 2;
    out[1] = flags;
    out[2] = (uint8_t)s->jpegRow;
    out[3] = (uint8_t)s->rows;
    out[4] = (uint8_t)restart;
    out[5] = (uint8_t)(restart >> 8);
    out[6] = key;
    out[7] = key && s->mem ? MEM_BITS : 0;
    return (size_t)(p - out);
}

static bool initPlus(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env, bool motion, bool memory)
{
    Plus *s = work;
    size_t ring = motion ? (h + RING_EXTRA) * 480 : 0;
    if(w != 240 || h > 400 || h % 16 || size < sizeof(Plus) + ring + (memory ? sizeof(Memory) + 32 : 0))
        return false;
    memset(s, 0, sizeof(*s));
    if(memory)
    {
        s->mem = (Memory *)(((uintptr_t)work + sizeof(Plus) + ring + 31) & ~(uintptr_t)31);
        memset(s->mem, 0, sizeof(Memory));
        s->mem->on = true;
    }
    s->env = env;
    s->width = w;
    s->height = h;
    s->n = MCUX * (h / 16);
    s->motion = motion;
    s->searches = 10;
    s->cost[0] = 50 * 16;
    s->cost[1] = 56 * 16;
    setQuality(s, 70); // also makes the standard Huffman tables
    resetHuff(&s->huff[0]);
    resetHuff(&s->huff[1]);
    return true;
}

static size_t workPlus(uint32_t w, uint32_t h, uint32_t cores)
{
    (void)cores;
    return w == 240 && h <= 400 && h % 16 == 0 ? sizeof(Plus) : 0;
}

static size_t workMotion(uint32_t w, uint32_t h, uint32_t cores)
{
    size_t n = workPlus(w, h, cores);
    return n ? n + (h + RING_EXTRA) * 480 : 0;
}

static bool initJpegPlus(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    return initPlus(work, size, w, h, env, false, false);
}

static bool initMotion(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    return initPlus(work, size, w, h, env, true, false);
}

static size_t workMemory(uint32_t w, uint32_t h, uint32_t cores)
{
    size_t n = workMotion(w, h, cores);
    return n ? n + sizeof(Memory) + 32 : 0;
}

static bool initMemory(void *work, size_t size, uint32_t w, uint32_t h, const CodecEnv *env)
{
    return initPlus(work, size, w, h, env, true, true);
}

const Codec codecJpegPlus = { "jpegplus", workPlus, initJpegPlus, encode };
const Codec codecMotionCopy = { "motioncopy", workMotion, initMotion, encode };
const Codec codecBlockMemory = { "blockmemory", workMemory, initMemory, encode };
