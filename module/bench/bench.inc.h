// Codec comparison on the console (CODEC_BENCH=1 build), included by streamer.c.
//
// Command 0x70 codec8 screen8 quality8 cores8 frames16 key8 source8: stops the stream and encodes
// up to `frames` live images of a screen (1 top, 0 bottom), at most 20 s.
//   cores: bit n = use core n; threads of the lowest priority, so on cores 0 and 2 they only get
//   the time that the game leaves. key: a key frame every `key` images (0: only the first).
//   source: also send every n-th captured image itself (for the PSNR; 0: none).
// Replies, all starting with 0x13 0x70 and a kind byte:
//   0 u8 ok, u16 len, text  : start (sizes, clock, what the game displayed per second before)
//   1 u8 flags (1 key), BenchFrame, packet, source image (if sourceSize != 0)
//   2 u8 0, u16 len, text   : end, with the processor's event counters of thread 0 (pmu=), per image
// The sizes of codecs with motion depend on how many images were skipped in between (BenchFrame.gap).

#include "codec.h"

static const Codec *const benchCodecs[] = {
    &codecJpeg, &codecJpegPlus, &codecMotionCopy, &codecMpeg1, &codecMpeg4, &codecH264, &codecVp8, &codecWebp,
    &codecBlockMemory,
};
#define NUM_BENCH_CODECS (sizeof(benchCodecs) / sizeof(benchCodecs[0]))
#define BENCH_STACK 0x8000
#define BENCH_ADDR  BUFFERS_ADDR // the encoders' buffers, not allocated while this runs

typedef struct BenchFrame {
    u32 image, gap;      // the app's image number; images since the last frame (1: none skipped)
    u32 captureUs, encodeUs;
    u32 format, stride, height;
    u32 size, sourceSize;
} BenchFrame;

static struct {
    Handle threads[4], start[4], done[4];
    u32 n;
    volatile bool quit;
    void (*volatile job)(void *, uint32_t);
    void *volatile arg;
    volatile u32 count;
    vu32 next;
    // The frame (thread 0)
    const Codec *codec;
    void *work;
    CodecFrame frame;
    int quality;
    bool key;
    u8 *out;
    size_t size;
    u32 encodeUs;
} cb;

// The ARM11's performance counters (ARM DDI 0360F, 3.4.27), on thread 0 while it encodes: cycles and two events at
// a time, another pair for every image. Interrupts and other threads on that core count, too.
static const u8 pmuEvents[][2] = {
    { 0x00, 0x01 }, // instruction cache misses, cycles without an instruction
    { 0x02, 0x08 }, // cycles waiting for a result, instructions
    { 0x03, 0x04 }, // small TLB misses: instructions, data
    { 0x06, 0x07 }, // branches not predicted, mispredicted
    { 0x0A, 0x0B }, // data cache reads (cache lines), read misses
    { 0x0C, 0x0D }, // writes, write misses
    { 0x10, 0x11 }, // main TLB misses, memory requests
    { 0x12, 0x14 }, // cycles with a full load/store queue, merged writes
    { 0x05, 0x09 }, // branches, folded ones
};
#define NUM_PMU (sizeof(pmuEvents) / sizeof(pmuEvents[0]))
static struct { u64 cycles, count[2]; u32 images; } pmuSum[NUM_PMU];
static u32 pmuNext;

static void pmuStart(u32 events) // in the kernel
{
    __asm__ volatile("mcr p15, 0, %0, c15, c12, 0" :: "r"(events | 0x707));
}

static void pmuStop(u32 *v)
{
    __asm__ volatile("mrc p15, 0, %0, c15, c12, 1" : "=r"(v[0]));
    __asm__ volatile("mrc p15, 0, %0, c15, c12, 2" : "=r"(v[1]));
    __asm__ volatile("mrc p15, 0, %0, c15, c12, 3" : "=r"(v[2]));
    __asm__ volatile("mcr p15, 0, %0, c15, c12, 0" :: "r"(0x700));
}

static void benchShare(void)
{
    for(;;)
    {
        u32 i = __atomic_fetch_add(&cb.next, 1, __ATOMIC_ACQ_REL);
        if(i >= cb.count)
            return;
        cb.job(cb.arg, i);
    }
}

// CodecEnv.run, on thread 0
static void benchRun(void *user, void (*job)(void *, uint32_t), void *arg, uint32_t n)
{
    (void)user;
    cb.job = job;
    cb.arg = arg;
    cb.count = n;
    __atomic_store_n(&cb.next, 0, __ATOMIC_RELEASE);
    u32 helpers = n > cb.n ? cb.n - 1 : (n > 0 ? n - 1 : 0);
    for(u32 i = 1; i <= helpers; i++)
        svcSignalEvent(cb.start[i]);
    benchShare();
    for(u32 i = 1; i <= helpers; i++)
        svcWaitSynchronization(cb.done[i], -1LL);
}

static void benchThread(void *arg)
{
    u32 i = (u32)arg;
    setupThreadVars();
    for(;;)
    {
        svcWaitSynchronization(cb.start[i], -1LL);
        if(cb.quit)
            break;
        if(i == 0)
        {
            u32 set = pmuNext++ % NUM_PMU, v[3] = { 0, 0, 0 };
            svcCustomBackdoor(pmuStart, (u32)pmuEvents[set][0] << 20 | (u32)pmuEvents[set][1] << 12);
            u64 t0 = svcGetSystemTick();
            cb.size = cb.codec->encode(cb.work, &cb.frame, cb.quality, cb.key, cb.out, SLOT_BUF_SIZE);
            cb.encodeUs = ticksToUs(svcGetSystemTick() - t0);
            svcCustomBackdoor(pmuStop, v);
            if(!cb.key)
            {
                pmuSum[set].cycles += v[0];
                pmuSum[set].count[0] += v[1];
                pmuSum[set].count[1] += v[2];
                pmuSum[set].images++;
            }
        }
        else
            benchShare();
        svcSignalEvent(cb.done[i]);
    }
    svcExitThread();
}

static bool benchText(Session *s, u8 kind, u8 ok, const char *text)
{
    u16 len = (u16)strlen(text);
    u8 h[6] = { 0x13, 0x70, kind, ok, (u8)len, (u8)(len >> 8) };
    return sendAll(s->ctrl, h, sizeof(h)) && sendAll(s->ctrl, text, len);
}

static Result benchAlloc(u32 size, u32 *addr)
{
    Result res = -1;
    for(u32 region = 0; region < 2; region++)
    {
        if(region == 0 && regionFree(3) < (s64)size + BASE_RESERVE)
            continue;
        res = svcControlMemoryEx(addr, BENCH_ADDR, 0, size,
                                 MEMOP_ALLOC | (region == 0 ? MEMOP_REGION_BASE : MEMOP_REGION_SYSTEM),
                                 MEMPERM_READ | MEMPERM_WRITE, true);
        if(R_SUCCEEDED(res))
            break;
    }
    return res;
}

static u32 benchFlipsPerSecond10(bool top, u32 ms) // x 10
{
    u32 flips = flipCount[top];
    u64 t0 = svcGetSystemTick();
    svcSleepThread((s64)ms * 1000 * 1000);
    return (u32)((u64)(flipCount[top] - flips) * 10 * SYSCLOCK_ARM11 / (svcGetSystemTick() - t0));
}

// false: the connection is gone
static bool runCodecBench(Session *s, const u8 *a)
{
    stopStreaming(s);
    if(a[0] >= NUM_BENCH_CODECS)
        return benchText(s, 0, 0, "no such codec");
    const Codec *codec = benchCodecs[a[0]];
    bool top = a[1] != 0;
    u32 height = top ? TOP_WIDTH : BOTTOM_WIDTH, frames = (u32)(a[4] | a[5] << 8);
    char text[1000];

    memset(&cb, 0, sizeof(cb));
    memset(pmuSum, 0, sizeof(pmuSum));
    pmuNext = 0;
    s32 cores[4];
    u32 wanted = 0;
    // Core 3 first: thread 0 also does what the codec cannot split
    for(s32 c = 3; c >= 0; c--)
        if((a[3] >> c & 1) && (isNew3DS || c < 2))
            cores[wanted++] = c;
    u32 workSize = wanted ? (u32)codec->workSize(SCREEN_HEIGHT, height, wanted) : 0;
    if(workSize == 0)
        return benchText(s, 0, 0, "no core given, or size not supported");

    u32 workAt = CAPTURE_BUF_SIZE + SLOT_BUF_SIZE + wanted * BENCH_STACK;
    u32 total = (workAt + workSize + 0xFFF) & ~0xFFFu, addr = 0;
    Result res = total <= NUM_ENCODERS * BUFFERS_STRIDE ? benchAlloc(total, &addr) : -2;
    if(R_FAILED(res))
    {
        snprintf(text, sizeof(text), "%s: no memory for %lu KB (codec %lu KB): %08lX; free: system %ld KB, base %ld KB",
                 codec->name, (unsigned long)total >> 10, (unsigned long)workSize >> 10, (unsigned long)res,
                 (long)(regionFree(2) >> 10), (long)(regionFree(3) >> 10));
        return benchText(s, 0, 0, text);
    }
    u8 *mem = (u8 *)addr;
    captureDirty[0][0] = true;
    cb.codec = codec;
    cb.out = mem + CAPTURE_BUF_SIZE;
    cb.work = mem + workAt;
    cb.quality = a[2] < 1 ? 1 : (a[2] > 100 ? 100 : a[2]);

    bool ok = true, connected = true;
    for(u32 i = 0; i < wanted && ok; i++)
    {
        ok = R_SUCCEEDED(svcCreateEvent(&cb.start[i], RESET_ONESHOT)) && R_SUCCEEDED(svcCreateEvent(&cb.done[i], RESET_ONESHOT)) &&
             R_SUCCEEDED(res = svcCreateThread(&cb.threads[i], benchThread, i,
                                               (u32 *)(mem + CAPTURE_BUF_SIZE + SLOT_BUF_SIZE + (i + 1) * BENCH_STACK),
                                               63, cores[i]));
        if(ok)
            cb.n = i + 1;
    }
    const CodecEnv env = { wanted, benchRun, NULL };
    if(!ok)
        connected = benchText(s, 0, 0, "thread creation failed");
    else if(!codec->init(cb.work, workSize, SCREEN_HEIGHT, height, &env))
        connected = benchText(s, 0, ok = false, "codec init failed");

    if(ok)
    {
        cpuBoost(true);
        s32 prio = 60;
        svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
        startFlipMonitor(prio > 2 ? prio - 2 : 0);
        svcSleepThread(300 * 1000 * 1000LL); // the game settles at the new clock
        u32 before = benchFlipsPerSecond10(top, 1000);
        s64 mhz = 0;
        svcGetSystemInfo(&mhz, 0x10001, 0);
        int n = snprintf(text, sizeof(text), "%s cores=", codec->name);
        for(u32 i = 0; i < wanted; i++)
            n += snprintf(text + n, sizeof(text) - (size_t)n, "%s%ld", i ? "," : "", (long)cores[i]);
        snprintf(text + n, sizeof(text) - (size_t)n, " workKB=%lu totalKB=%lu cpuMHz=%ld gameFps=%lu.%lu",
                 (unsigned long)workSize >> 10, (unsigned long)total >> 10, (long)mhz, (unsigned long)before / 10,
                 (unsigned long)before % 10);
        connected = benchText(s, 0, 1, text);

        u32 done = 0, failed = 0, last = 0, flips = flipCount[top];
        u64 begin = svcGetSystemTick(), busy = 0;
        bool key = true;
        while(connected && done < frames && svcGetSystemTick() - begin < 20ull * SYSCLOCK_ARM11)
        {
            BenchFrame f;
            memset(&f, 0, sizeof(f));
            u64 wait = svcGetSystemTick();
            Capture c;
            memset(&c, 0, sizeof(c));
            bool captured = false;
            while(!captured && svcGetSystemTick() - wait < 2ull * SYSCLOCK_ARM11)
            {
                if(hwEnter())
                {
                    // A new image, or the same one again after 100 ms (drawn in place, or a still screen)
                    if(done == 0 || displayedImage(top, displayedFbPa(top)) != last ||
                       svcGetSystemTick() - wait > SYSCLOCK_ARM11 / 10)
                    {
                        u64 t0 = svcGetSystemTick();
                        if(captureStart(top, 0, height, mem, &c))
                        {
                            captureFinish(&c);
                            f.captureUs = ticksToUs(svcGetSystemTick() - t0);
                            captured = true;
                        }
                    }
                    hwLeave();
                }
                if(!captured)
                    svcSleepThread(1000 * 1000);
            }
            if(!captured)
                break;
            f.image = c.image;
            f.gap = done ? c.image - last : 0;
            last = c.image;
            f.format = c.ci.format;
            f.stride = c.ci.stride;
            f.height = height;

            cb.frame = (CodecFrame){ mem, c.ci.format, c.ci.stride, SCREEN_HEIGHT, height };
            cb.key = key = key || (a[6] != 0 && done % a[6] == 0);
            svcSignalEvent(cb.start[0]);
            svcWaitSynchronization(cb.done[0], -1LL);
            f.encodeUs = cb.encodeUs;
            busy += cb.encodeUs;
            f.size = (u32)cb.size;
            f.sourceSize = a[7] != 0 && done % a[7] == (u32)a[7] - 1 ? c.size : 0;
            if(f.size == 0)
                failed++;

            u8 h[4] = { 0x13, 0x70, 1, key ? 1 : 0 };
            connected = sendAll(s->ctrl, h, sizeof(h)) && sendAll(s->ctrl, &f, sizeof(f)) &&
                        (f.size == 0 || sendAll(s->ctrl, cb.out, f.size)) &&
                        (f.sourceSize == 0 || sendAll(s->ctrl, mem, f.sourceSize));
            key = f.size == 0; // start over after an error
            done++;
        }
        u64 elapsed = svcGetSystemTick() - begin;
        u32 during = (u32)((u64)(flipCount[top] - flips) * 10 * SYSCLOCK_ARM11 / (elapsed ? elapsed : 1));
        n = snprintf(text, sizeof(text), "frames=%lu failed=%lu ms=%lu encodeBusyPct=%lu gameFps=%lu.%lu",
                 (unsigned long)done, (unsigned long)failed, (unsigned long)(ticksToUs(elapsed) / 1000),
                 (unsigned long)(elapsed ? busy * 100 / elapsed : 0), (unsigned long)during / 10, (unsigned long)during % 10);
        for(u32 i = 0; i < NUM_PMU; i++) // event:per image; the first one: cycles
        {
            u32 images = pmuSum[i].images ? pmuSum[i].images : 1;
            n += snprintf(text + n, sizeof(text) - (size_t)n, "%sFF:%lu,%02X:%lu,%02X:%lu", i ? "," : " pmu=",
                          (unsigned long)(pmuSum[i].cycles / images), pmuEvents[i][0], (unsigned long)(pmuSum[i].count[0] / images),
                          pmuEvents[i][1], (unsigned long)(pmuSum[i].count[1] / images));
        }
        connected = connected && benchText(s, 2, 0, text);
        stopFlipMonitor();
        cpuBoost(false);
    }

    cb.quit = true;
    for(u32 i = 0; i < wanted; i++)
    {
        if(cb.threads[i] != 0)
        {
            svcSignalEvent(cb.start[i]);
            svcWaitSynchronization(cb.threads[i], -1LL);
            svcCloseHandle(cb.threads[i]);
        }
        if(cb.start[i] != 0)
            svcCloseHandle(cb.start[i]);
        if(cb.done[i] != 0)
            svcCloseHandle(cb.done[i]);
    }
    gameHandleHousekeeping(true);
    captureDirty[0][0] = true;
    u32 tmp;
    svcControlMemory(&tmp, addr, 0, total, MEMOP_FREE, 0);
    return connected;
}
