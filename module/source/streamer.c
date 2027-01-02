/*
*   This file is part of Luma3DS.
*   Copyright (C) 2016-2026 Aurora Wright, TuxSH
*   Copyright (c) 2026 arryndoestech
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

/*
*   Telescope3DS sysmodule (the "streamer"): streams the 3DS screens over Wi-Fi as JPEG frames.
*
*   Loaded by Luma3DS from /luma/sysmodules/ when the app launches it. It listens on
*   TCP 4957; everything is driven by the client (streaming.py), no Rosalina
*   menu interaction is needed. Nothing is ever written to the SD card.
*
*   Pipeline: an encoder thread (New 3DS system core 3 when available, else
*   core 1); with both screens on a New 3DS, a second one encodes the bottom
*   screen in parallel, on core 2 while no game uses it (then also half of
*   the top screen, split mode), else on core 1. Each
*   captures a screen via DMA and JPEG-encodes it into one of its two slots,
*   while the session thread sends the other slot. Frames identical to the
*   previous one are skipped (a refresh is still sent every 500 ms).
*
*   Transport: frames go either over the TCP control connection or as UDP
*   datagrams (lost datagram = lost frame, nothing is retransmitted). In UDP
*   mode the client acks every frame and at most UDP_WINDOW frames are in
*   flight, so the console's transmit queue never overflows.
*
*   A browser gets the web viewer (web/index.html) from port 80, and the same
*   protocol through a WebSocket (web.c).
*
*   Wire protocol: control messages client -> server on TCP, little-endian:
*     0x06                      : goodbye
*     0x20 screens q transport port16 flags : start streaming
*            screens: bit0 top, bit1 bottom (both = alternate)
*            q: JPEG quality 1..100; transport: 0 TCP, 1 UDP (to port16)
*            flags: bit0 = switch the New 3DS CPU to 804 MHz + L2 cache,
*                   bit1 = per-stage encoder profiling (reported by 0x26),
*                   bit2 = legacy pipeline (reference C encoder, sampled hash),
*                   bit3 = with bit7: the client understands complete images
*                          (screen byte bit2 and empty 0x40 parts, see 0x38)
*                          and image times: the high 16 bits of captureUs are
*                          the time the image was displayed (flip), in ms,
*                          never 0, so that it can show images evenly
*                   bit4 = changed-blocks frames (TCP only, see 0x40)
*                   bit5 = keep-alive messages (0x41, TCP): with bit4, a still screen is not
*                          sent again and again, see below
*                   bit6 = one encoder (core 3) for both screens: no encoder on
*                          core 1, where the network stack runs
*                   bit7 = split mode allowed (TCP): while a second encoder
*                          can run on core 2 (both screens, or the top screen
*                          alone), the top screen is sent as two parts (see
*                          0x38), encoded in parallel
*     0x21                      : stop streaming
*     0x22 q                    : set JPEG quality (both screens)
*     0x29 screen q             : set the JPEG quality of one screen (1 top, 0 bottom)
*     0x2A                      : request full frames (e.g. the client lost its images)
*     0x2B enabled minQ         : automatic quality: when the network is the
*                                 bottleneck, lower the quality of the screen
*                                 using the most bandwidth (not below minQ);
*                                 raise it again (up to the quality set with
*                                 0x22/0x29) when there is room. Off by default.
*                                 enabled 2 (TCP): instead, the quality of
*                                 every frame is chosen so that its size fits
*                                 the measured speed of the link at the frame
*                                 rate limit (0x34, else 60 fps); small
*                                 changes keep the full quality
*     0x2C fps                  : both screens: give the bottom screen priority
*                                 while it gets fewer than fps frames/s (0 = off)
*     0x23 screens              : set screens
*     0x24 kb16                 : set SO_SNDBUF (KiB) of the TCP and UDP sockets
*     0x25 mib                  : TCP throughput test (server sends mib MiB)
*     0x26                      : info (text)
*     0x27 mib port16           : UDP throughput test (datagrams to port16)
*     0x28 core8                : CPU/memory microbenchmark on a core (info-style reply)
*     0x2D mib port16 kbps16    : like 0x27, paced to kbps16 KB/s
*     (0x24 kib16 sets the TCP send buffer from the next connection on)
*     0x2F mode                 : both screens: run the bottom screen's encoder
*                                 on core 2 while no other thread uses that
*                                 core (1, default) or always on core 1 (0)
*     0x2E chunk32 merge        : TCP frame sending: at most chunk32 bytes per
*                                 send() call (0 = whole frame); merge != 0
*                                 sends the 24-byte header and the frame in
*                                 one call
*     0x30 frame32              : UDP mode: ack (frame received or given up)
*     0x31 enabled              : capture by DMA from the game's process (1, default) or CPU copy
*     0x33 q                    : color (chroma) quality at most q, both screens
*                                 (0 = as the image, default; the lower of
*                                 the two is used, also under auto quality)
*     0x34 screen fps           : at most about fps frames/s of one screen (1 top,
*                                 0 bottom; 0 = no limit, the default at every start)
*     0x35 pad32 touch32 circle32 ir32 special32 : remote control, the data of
*                                 InputRedirection (UDP 4950); neutral values
*                                 leave the console's own controls alone.
*                                 Applied until the client disconnects (see
*                                 remote_input.c); without a new message for
*                                 1 s everything is released, so the client
*                                 repeats it
*     0x37                      : report the state of the remote control with 0x43
*                                 while streaming, when it changes
*     0x36 mode                 : sound of the DSP: 0 off (at every start), 1 IMA ADPCM,
*                                 2 PCM; sent as 0x42 while streaming
*     0x38 top8 bottom8 flags8  : codec of each screen, kept until the connection ends (at first 0):
*                                 0 JPEG (as described here), 1 JPEG+, 2 H.264, 3 (top screen
*                                 only) JPEG+ or, if the link is too slow for it, H.264: may
*                                 change with every key frame, needs automatic quality (0x2B
*                                 mode 2). Only with start flag bit4 over TCP, else JPEG.
*                                 Frames of 1 and 2 come as 0x44.
*                                 flags bit0: encode on core 0, too, in the time the game leaves
*     0x32 core8 ms16           : idle meter on a core for ms16 ms, in the background
*                                 (info: meterIdlePermille, -1 while running)
*
*   Server -> client, every message starts with 0x13 and a type byte:
*     0x38 frame over TCP / 0x39 frame chunk over UDP, 24-byte header:
*       u8 0x13, u8 type, u8 screen (bit0: 1 top, 0 bottom; bit1: part),
*       u8 quality, u32 frameNo, u16 chunkIdx, u16 chunkCount,
*       u32 totalSize, u32 captureUs, u32 encodeUs; then the JPEG data (or
*       chunk). The JPEG is 240 x (400|320): each image row is a screen
*       column, the client rotates it by 90 degrees.
*       Part (split mode, TCP only): the frame covers only image rows
*       16 * first .. 16 * (first + rows) of the screen, chunkIdx = first |
*       rows << 8 (in MCU rows); a 0x40 part's bitmap covers only those rows
*       (15 * rows blocks). The client pastes it onto its image of the
*       screen; parts and whole frames of a screen may alternate.
*       chunkCount = image number: parts captured from the same displayed
*       framebuffer have the same one. Both parts come from one capture and
*       are always sent, one image after the other. With start flag bit3, a
*       part that did not change is either sent as a 0x40 with an empty
*       bitmap and no JPEG, or, when it was known first, not at all: then
*       the changed part has bit2 of the screen byte set (complete with this
*       part). Without bit3 the other part may never come.
*     0x3A u16 len text         : info reply
*     0x3B u32 total            : TCP throughput test data follows,
*       then 0x13 0x3C u32 elapsedUs
*     0x3D u32 sent u32 retries u32 elapsedUs : UDP throughput test done
*     0x3E                      : end of stream (reply to 0x21, after the last frame)
*     0x40 changed-blocks frame over TCP, same header as 0x38; the data is a
*       bitmap of the screen's 16x16 blocks (MCUs: 15 per JPEG row, bit i =
*       byte i/8, bit i%8; 47 bytes top, 38 bottom), then a JPEG 240 pixels
*       wide holding only the set blocks, in order, 15 per row. The client
*       pastes them onto its previous image of the screen. Full frames (0x38)
*       are still sent: first, then at least every 2 s, when more than 40% of
*       the blocks changed and as the 500 ms refresh of a still screen. The
*       packed JPEG has full-resolution chroma (4:4:4, 8x8 MCUs, so each
*       16x16 block spans two MCU rows), the full frames 4:2:0.
*     0x44 frame of another codec (0x38) over TCP, same header as 0x38, always the whole screen:
*       chunkIdx = codec, chunkCount bit0 = key frame (needs no earlier frame); the packet follows.
*       1: see codecs/jpegplus.c. 2: H.264, constrained baseline, Annex B, no reordering, full range
*       BT.601. Every packet needs the ones before it: a client that lost one asks for a key frame (0x2A)
*     0x42 u8 mode u8 0 u16 count u16 frame u16 0 : sound, count stereo samples at 32728 Hz
*       (the DSP's final mix: not the sounds of the CSND hardware). frame = number of the
*       first DSP frame (160 samples; a gap = lost). Mode 2: count * (s16 left, s16
*       right). Mode 1: per channel s16 predictor, u8 step index, u8 0; then a byte per
*       sample, IMA ADPCM, low 4 bits left.
*     0x43 u8 state             : remote control (after 0x37): 0 off, 1 active, 2 blocked:
*       hid/ir could not be patched, most likely because Rosalina's
*       InputRedirection is on
*     0x41                      : keep-alive (start flag bit5), no data: sent when
*       nothing else was sent for 500 ms. With it a still screen is sent
*       once more as a full frame at the quality set by the client, then not
*       until it changes, and full frames otherwise come every 5 s.
*/

#include <3ds.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "minisoc.h"
#include "csvc.h"
#include "jpeg.h"
#include "codec.h"
#include "version.h" // made by the Makefile
#include "remote_input.h"
#include "web.h"

#define STREAMER_PORT   4957
#define SCREEN_HEIGHT   240
#define TOP_WIDTH       400
#define BOTTOM_WIDTH    320

#define UDP_PAYLOAD     1400
#define UDP_WINDOW      2       // frames in flight in UDP mode
#define UDP_ACK_TIMEOUT_MS 150  // give up waiting for acks after this
#define REFRESH_TICKS   (SYSCLOCK_ARM11 / 2) // resend an unchanged screen every 500 ms

// GSP display registers, through Luma's global bit31 physical mapping
#define REG32(addr)             (*(vu32 *)((u32)(addr) | 1u << 31))
#define PA_PTR(addr)            ((void *)((u32)(addr) | 1u << 31))

// Capture: 1 = DMA from the game's process (default), 0 = CPU copy through our
// physical mapping only (never opens the game's process; slower).
static volatile u8 dmaMode = 1;
static volatile u8 chromaQualityMax; // 0x33: color channels at most this quality (0 = as the image)
static volatile s8 meterCore = -1; // idle meter (0x32)
static volatile u32 meterMs, meterIdlePermille, meterBatchUs10;

#define GPU_FB_TOP_LEFT_ADDR_1      REG32(0x10400468)
#define GPU_FB_TOP_LEFT_ADDR_2      REG32(0x1040046C)
#define GPU_FB_TOP_FMT              REG32(0x10400470)
#define GPU_FB_TOP_SEL              REG32(0x10400478)
#define GPU_FB_TOP_STRIDE           REG32(0x10400490)
#define GPU_FB_BOTTOM_ADDR_1        REG32(0x10400568)
#define GPU_FB_BOTTOM_ADDR_2        REG32(0x1040056C)
#define GPU_FB_BOTTOM_FMT           REG32(0x10400570)
#define GPU_FB_BOTTOM_SEL           REG32(0x10400578)
#define GPU_FB_BOTTOM_STRIDE        REG32(0x10400590)

// Sleep: every access to the GPU's registers, VRAM, DSP memory and the Wi-Fi
// controller is between hwEnter and hwLeave. When the system is about to sleep
// these parts are switched off, and an access then hangs the console (it never
// woke up again): pauseHardware waits until nobody is inside.
static volatile bool hwPaused;
static vu32 hwUsers;

static bool hwEnter(void)
{
    __atomic_add_fetch(&hwUsers, 1, __ATOMIC_SEQ_CST);
    if(!__atomic_load_n(&hwPaused, __ATOMIC_SEQ_CST))
        return true;
    __atomic_sub_fetch(&hwUsers, 1, __ATOMIC_SEQ_CST);
    return false;
}

static void hwLeave(void)
{
    __atomic_sub_fetch(&hwUsers, 1, __ATOMIC_SEQ_CST);
}

static inline u32 ticksToUs(u64 ticks)
{
    return (u32)(ticks * 1000000ULL / SYSCLOCK_ARM11);
}

// ----------------------------------------------------------------------
// Diagnostics (RAM only: the streamer never writes to the SD card)
//
// Breadcrumbs go to an in-memory ring buffer, and key results/counters to
// streamerDiag, to be read with a tool that reads other processes' memory (addresses from `arm-none-eabi-nm -S telescope3ds.elf`).

#define LOG_BUFFER_SIZE 8192

static char logBuffer[LOG_BUFFER_SIZE];
static u32 logBufferLen;
static LightLock logLock;

typedef struct StreamerDiag {
    u32 magic;            // 'STRM' once initSystem ran
    vu32 stage;           // last stage reached (see main)
    vu32 heartbeat;       // incremented in every wait loop
    vu32 srvAttempts;
    Result srvInitRes;
    Result miniSocRes;
    vu32 miniSocStep;
    vu32 miniSocAttempts;
    Result fbAllocRes;
    s32 encoderCore;      // core the encoder thread runs on (-1: none yet)
    vu32 framesEncoded;
    vu32 framesSent;
    vu32 framesSkipped;   // unchanged screen
    vu32 lastEncodeUs;
    vu32 lastCaptureUs;
} StreamerDiag;

StreamerDiag streamerDiag __attribute__((used));

static void logPrintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

static void logPrintf(const char *fmt, ...)
{
    char line[192];
    va_list args;

    va_start(args, fmt);
    int len = vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    if(len < 0)
        return;
    if((u32)len >= sizeof(line) - 1)
        len = (int)sizeof(line) - 2;

    line[len++] = '\n';

    LightLock_Lock(&logLock);
    // Ring buffer: drop the oldest lines so the newest breadcrumbs are kept
    if(logBufferLen + (u32)len > sizeof(logBuffer))
    {
        u32 drop = logBufferLen + (u32)len - (u32)sizeof(logBuffer);
        memmove(logBuffer, logBuffer + drop, logBufferLen - drop);
        logBufferLen -= drop;
    }
    memcpy(logBuffer + logBufferLen, line, (size_t)len);
    logBufferLen += (u32)len;
    LightLock_Unlock(&logLock);
}

// Logs every miniSocInit step before it is performed (see minisoc.h)
static void miniSocStepLogger(u32 step)
{
    static const char *const stepNames[] = {
        "idle/ok",
        "srvIsServiceRegistered(soc:U)",
        "soc:U registered check",
        "srvGetServiceHandle(soc:U)",
        "svcControlMemoryEx(system region)",
        "svcCreateMemoryBlock",
        "SOCU_Initialize",
        "(no-op, was miniSocLockState)",
        "svcKernelSetState(0x10000, 0x10)",
    };

    logPrintf("miniSocInit: entering step %u (%s)", (unsigned)step,
              step < sizeof(stepNames) / sizeof(stepNames[0]) ? stepNames[step] : "?");
}

// ----------------------------------------------------------------------
// Buffers: each encoder has one or two capture buffers (two: the next screen
// is copied while the current one is encoded) and two encoded-frame slots.
// They are allocated only while streaming (or during a throughput test), in the
// BASE region (system modules, about 10 MB free on a New 3DS), and only if that is
// nearly full in the SYSTEM region: the Internet Browser takes nearly all of
// SYSTEM and stops with an error if there is not enough.

#define CAPTURE_BUF_SIZE    0x60000 // >= 400 columns * 960 bytes (RGBA8)
#define SLOT_BUF_SIZE       0x30000
#define SLOT_HEADROOM       64 // room for the frame header (and the one of WebSocket) in front of the data
#define SLOT_DATA_CAP       (SLOT_BUF_SIZE - SLOT_HEADROOM)
#define NUM_SLOTS           3 // with 2, every short stall of the Wi-Fi stopped the encoder
#define NUM_ENCODERS        2
#define BUFFERS_ADDR        0x0A000000 // free: miniSoc uses 0x08000000 (+0x100000)
#define BUFFERS_STRIDE      0x200000   // address space reserved per encoder
#define BASE_RESERVE        0x200000   // left free in BASE for modules that start later

typedef struct FrameSlot {
    u8 *data;
    u32 size;
    u32 frameNo;  // assigned by the sender
    u8 screen;    // 1 top, 0 bottom
    u8 unit;      // screenState index (see unitGeometry)
    bool part;    // a part of the top screen (split mode)
    bool complete; // the other part of the same image did not change and is not sent
    u32 order;    // frames are sent in the order they were finished
    u8 partRow, partRows; // its first MCU row and MCU rows (image rows / 16)
    u16 shownMs;  // Capture.shownMs
    u16 seq;      // image number (parts of the same image have the same one)
    u8 quality;
    u32 captureUs;
    u32 encodeUs;
    bool delta;      // changed-blocks frame (0x40)
    u8 codec;        // 0 JPEG, else a frame of another codec (0x44)
    bool key;        // and whether it is a key frame
} FrameSlot;

#define MCUS_X      (SCREEN_HEIGHT / 16)
#define MAX_MCUS    (MCUS_X * TOP_WIDTH / 16)
#define KEYFRAME_TICKS (SYSCLOCK_ARM11 * (keepAlive ? 5 : 2)) // a full frame at least this often

typedef struct Encoder {
    u8 *buf;                // allocation (NULL: none)
    u32 bufSize;
    bool bufInBase;         // BASE region, else SYSTEM
    u8 *capture[2];
    u32 numCapture;         // 1 or 2
    FrameSlot slots[NUM_SLOTS];
    Handle semFree, semFull; // slot accounting between this encoder and the sender
    Handle thread;
    volatile bool run;
    volatile u8 screenMask; // screens this encoder handles (bit0 top, bit1 bottom)
    s32 core;
    u32 sendIdx;            // next slot the sender takes
    vu32 framesEncoded;
    vu32 loops;             // the thread runs (a still screen gives no frames)
    u64 slotWaitTicks;      // time spent waiting for a free slot (the sender is behind)
    u32 mcuHash[MAX_MCUS];  // of the frame being encoded
    u16 mcuList[MAX_MCUS];  // its changed MCUs
    // Profiling (see the start flags): accumulated ticks, published per frame
    JpegProfile prof;
    u64 captureTicks, hashTicks, encodeTicks;
    u32 profFrames;
} Encoder;

static Encoder encoders[NUM_ENCODERS];
static u8 CTR_ALIGN(8) encoderStacks[NUM_ENCODERS][0x4000];

static bool captureDirty[NUM_ENCODERS][2]; // see captureDirtyFlag

static s64 regionFree(u32 region) // 1 APPLICATION, 2 SYSTEM, 3 BASE
{
    s64 used = 0;
    if(R_FAILED(svcGetSystemInfo(&used, 0, (s32)region)))
        return 0;
    return (s64)OS_KernelConfig->memregion_sz[region - 1] - used;
}

// In each region: two capture buffers (if wanted), then one
static Result allocEncoderBuffers(u32 i, bool wantTwoCaptures)
{
    Encoder *e = &encoders[i];
    if(e->buf != NULL)
        return 0;

    Result res = -1;
    for(u32 attempt = 0; attempt < 4; attempt++)
    {
        bool base = attempt < 2;
        u32 n = attempt & 1 ? 1 : 2;
        u32 size = n * CAPTURE_BUF_SIZE + NUM_SLOTS * SLOT_BUF_SIZE;
        if((n == 2 && !wantTwoCaptures) || (base && regionFree(3) < (s64)size + BASE_RESERVE))
            continue;
        u32 addr = 0;
        res = svcControlMemoryEx(&addr, BUFFERS_ADDR + i * BUFFERS_STRIDE, 0, size,
                                 MEMOP_ALLOC | (base ? MEMOP_REGION_BASE : MEMOP_REGION_SYSTEM),
                                 MEMPERM_READ | MEMPERM_WRITE, true);
        if(R_SUCCEEDED(res))
        {
            e->buf = (u8 *)addr;
            captureDirty[i][0] = captureDirty[i][1] = true; // cleared by the kernel
            e->bufSize = size;
            e->bufInBase = base;
            e->numCapture = n;
            for(u32 j = 0; j < n; j++)
                e->capture[j] = e->buf + j * CAPTURE_BUF_SIZE;
            for(u32 j = 0; j < NUM_SLOTS; j++)
                e->slots[j].data = e->buf + n * CAPTURE_BUF_SIZE + j * SLOT_BUF_SIZE + SLOT_HEADROOM;
            break;
        }
    }
    streamerDiag.fbAllocRes = res;
    return res;
}

static void freeEncoderBuffers(u32 i)
{
    Encoder *e = &encoders[i];
    if(e->buf == NULL)
        return;
    u32 tmp;
    svcControlMemory(&tmp, (u32)e->buf, 0, e->bufSize, MEMOP_FREE, 0);
    e->buf = NULL;
    e->numCapture = 0;
}

// ----------------------------------------------------------------------
// Framebuffer capture

static bool isNew3DS;
static LightLock captureLock;  // DMA + game handle state, shared by the encoders
static Handle hSelf;          // real handle to this process (DMA endpoint)
static Handle gameHandle;     // process owning FCRAM framebuffers, if any
static u32 gameFcramBase;
static u64 gameHandleTick;
static u64 gameHandleLastUse;

static void closeGameHandle(void)
{
    if(gameHandle != 0)
        svcCloseHandle(gameHandle);
    gameHandle = 0;
    gameFcramBase = 0;
}

// Capture statistics (info command)
static vu32 dmaCaptures, cpuCaptures, dmaTimeouts, ownerLookups;

// An FCRAM framebuffer belongs to a process (normally the application)
// that has it mapped in its linear heap: at 0x30000000 + offset, or at
// 0x14000000 + offset for the old mapping. DMA needs that process. Found by
// asking each process (newest first) whether the framebuffer's address is
// mapped there; kept until a DMA fails, the process exits, or every 5 s.
// (Guessing "the newest process" fails as soon as anything starts after the
// game, and the CPU fallback reads uncached memory at ~20 MB/s.)
static Handle getFbOwner(u32 pa, u32 size)
{
    u64 now = svcGetSystemTick();
    if(gameHandle != 0 && svcWaitSynchronization(gameHandle, 0) == 0)
        closeGameHandle(); // process exited
    if(gameHandle != 0 && now - gameHandleTick < 5 * (u64)SYSCLOCK_ARM11)
    {
        gameHandleLastUse = now;
        return gameHandle;
    }

    closeGameHandle();
    gameHandleTick = now;
    ownerLookups++;

    s32 count = 0;
    u32 pids[64];
    if(R_FAILED(svcGetProcessList(&count, pids, 64)) || count <= 0)
        return 0;

    u32 selfPid = 0;
    svcGetProcessId(&selfPid, CUR_PROCESS_HANDLE);
    for(s32 n = 0; n < count; n++)
    {
        // Next highest PID
        s32 best = -1;
        for(s32 i = 0; i < count; i++)
            if(pids[i] != 0xFFFFFFFF && (best < 0 || pids[i] > pids[best]))
                best = i;
        u32 pid = pids[best];
        pids[best] = 0xFFFFFFFF;
        if(pid == selfPid)
            continue;

        Handle h;
        if(R_FAILED(svcOpenProcess(&h, pid)))
            continue;
        if(svcWaitSynchronization(h, 0) == 0)
        {
            // Exited but still referenced (a zombie): its memory is still
            // mapped, so it would pass the test below, and our handle would
            // keep it alive (and its memory from being returned) forever
            svcCloseHandle(h);
            continue;
        }
        static const u32 bases[] = { 0x30000000, 0x14000000 };
        for(u32 b = 0; b < 2; b++)
        {
            if(R_SUCCEEDED(svcFlushProcessDataCache(h, bases[b] + (pa - 0x20000000), size)))
            {
                gameHandle = h;
                gameFcramBase = bases[b];
                gameHandleLastUse = now;
                return h;
            }
        }
        svcCloseHandle(h);
    }
    return 0;
}

// The cached owner handle keeps that process object alive: a game that has
// exited stays a zombie (and its memory is not returned, so the next game
// may fail to start) for as long as we hold it. getFbOwner only runs while
// capturing FCRAM framebuffers, so the session thread calls this all the
// time: drop the handle once the process exited or it was not used for 1 s.
static u32 gameHandleDrops;
static void gameHandleHousekeeping(bool force)
{
    if(gameHandle == 0)
        return;
    LightLock_Lock(&captureLock);
    if(gameHandle != 0 && (force || svcWaitSynchronization(gameHandle, 0) == 0 ||
                           svcGetSystemTick() - gameHandleLastUse > (u64)SYSCLOCK_ARM11))
    {
        closeGameHandle();
        gameHandleDrops++;
    }
    LightLock_Unlock(&captureLock);
}

typedef struct CaptureInfo {
    u32 format;
    u32 stride;
    u32 columns;
} CaptureInfo;

// One screen copy, possibly still running (DMA)
typedef struct Capture {
    bool active;       // started and not finished yet
    bool top;
    bool needCpuCopy;  // DMA unavailable or failed: copy with the CPU
    Handle dma;
    u8 *dst;
    u32 pa, size;
    u64 startTick;
    u32 image;         // image number of the screen (displayedImage)
    u16 seq;           // the same, as sent
    u16 shownMs;       // when it appeared on the console's screen (ms, wraps, not 0)
    CaptureInfo ci;
} Capture;

static vu32 invalidateCount;
static u64 invalidateTicks;

// The capture buffers are only read by the CPU, except by the CPU fallback:
// cached lines of them are clean, and invalidating them before the DMA
// is only needed after the CPU wrote to them. Doing it every time cost
// 0.7 ms per capture.

static inline bool *captureDirtyFlag(const u8 *dst)
{
    u32 off = (u32)dst - BUFFERS_ADDR;
    return &captureDirty[off / BUFFERS_STRIDE][off % BUFFERS_STRIDE / CAPTURE_BUF_SIZE];
}

static void invalidateCapture(u8 *dst, u32 size)
{
    u64 t0 = svcGetSystemTick();
    svcInvalidateProcessDataCache(CUR_PROCESS_HANDLE, (u32)dst, size);
    __atomic_add_fetch(&invalidateTicks, svcGetSystemTick() - t0, __ATOMIC_RELAXED);
    __atomic_add_fetch(&invalidateCount, 1, __ATOMIC_RELAXED);
}

// For a core that only reads the capture after another one invalidated it in the L2 cache, too: its own L1 cache has
// 512 lines, the capture 6000, which took 0.6 ms one by one
static void kernelFlushL1(void)
{
    __asm__ volatile("mcr p15, 0, %0, c7, c14, 0\n" // clean and invalidate the entire data cache (11 MPCore, 3.4.14)
                     "mcr p15, 0, %0, c7, c10, 4" :: "r"(0) : "memory");
}

static void flushOwnCache(void)
{
    svcCustomBackdoor(kernelFlushL1);
}

#define L2C_REG(off) (*(vu32 *)PA_PTR(0x17E10000 + (off))) // ARM L2C-310, New 3DS only. Read only: the
// system already has 2 MB, data + instruction prefetch and double linefill on; other prefetch
// distances (0, 2, 3, 4, 7) encode no faster, no data prefetch ~3% slower

// Physical address of the framebuffer being displayed (it changes on every
// buffer flip of a double-buffered app: a cheap "new frame" signal)
static inline u32 displayedFbPa(bool top)
{
    if(top)
        return (GPU_FB_TOP_SEL & 1) ? GPU_FB_TOP_LEFT_ADDR_2 : GPU_FB_TOP_LEFT_ADDR_1;
    return (GPU_FB_BOTTOM_SEL & 1) ? GPU_FB_BOTTOM_ADDR_2 : GPU_FB_BOTTOM_ADDR_1;
}

// Flips seen by the flip monitor (1 ms polling), as address << 32 | count in
// one atomic word per screen (index 1 top, 0 bottom). The address alone can't
// tell a new image: when a double-buffered app flipped twice since the last
// capture (slow encoding, frame rate limit), the same buffer is displayed
// again, with another image.
static u64 flipState[2];
static u64 flipTick[2]; // time of the last flip

// Number of the image being displayed. A flip the monitor has not seen yet
// (up to 1 ms) already counts, so the number never changes afterwards.
static inline u32 displayedImage(bool top, u32 pa)
{
    u64 f = __atomic_load_n(&flipState[top], __ATOMIC_ACQUIRE);
    return (u32)f + ((u32)(f >> 32) != pa ? 1 : 0);
}

static inline u32 displayedFbSize(bool top)
{
    return (top ? GPU_FB_TOP_STRIDE : GPU_FB_BOTTOM_STRIDE) * (top ? TOP_WIDTH : BOTTOM_WIDTH);
}

// Captures screen columns [col0, col0 + cols) (one image row each)
// The image number (displayedImage) is the same for both parts of the top
// screen captured from the same displayed buffer: the
// parts of the top screen captured from the same displayed buffer (the same
// game frame) carry the same number. The client shows a split screen once
// both parts of an image arrived, never half an old and half a new one.
static bool captureStart(bool top, u32 col0, u32 cols, u8 *dst, Capture *c)
{
    u32 format = (top ? GPU_FB_TOP_FMT : GPU_FB_BOTTOM_FMT) & 7;
    if(format > JPEG_FMT_RGBA4)
        return false;

    u32 bpp = jpegBytesPerPixel(format);
    u32 stride = top ? GPU_FB_TOP_STRIDE : GPU_FB_BOTTOM_STRIDE;
    u32 columns = cols;
    u32 size = stride * columns;
    if(stride < SCREEN_HEIGHT * bpp || size > CAPTURE_BUF_SIZE || (stride & 3))
        return false;

    u32 pa = displayedFbPa(top) + col0 * stride;

    c->top = top;
    c->dst = dst;
    c->pa = pa;
    c->size = size;
    c->ci.format = format;
    c->ci.stride = stride;
    c->ci.columns = columns;
    c->dma = 0;
    c->needCpuCopy = true;
    c->startTick = svcGetSystemTick();
    c->active = true;

    DmaConfig config;
    dmaConfigInitDefault(&config);

    LightLock_Lock(&captureLock); // game handle state is shared by the encoders
    u32 fbPa = pa - col0 * stride;
    c->image = displayedImage(top, fbPa);
    c->seq = (u16)c->image;
    // A flip the monitor has not seen yet happened within the last ms; a screen
    // without flips is drawn in place: now
    u64 shown = __atomic_load_n(&flipTick[top], __ATOMIC_RELAXED);
    if((u32)(__atomic_load_n(&flipState[top], __ATOMIC_ACQUIRE) >> 32) != fbPa || c->startTick - shown > SYSCLOCK_ARM11 / 4)
        shown = c->startTick;
    c->shownMs = (u16)(shown / (SYSCLOCK_ARM11 / 1000));
    if(c->shownMs == 0)
        c->shownMs = 1;
    Handle srcProcess = 0;
    u32 srcAddr = 0;
    if(pa >= 0x18000000 && pa + size <= 0x18600000) // VRAM, mapped at 0x1F000000 (see RSF)
    {
        srcProcess = hSelf;
        srcAddr = 0x1F000000 + (pa - 0x18000000);
    }
    else if(dmaMode && pa >= 0x20000000 && pa < 0x30000000) // FCRAM: the application's linear heap
    {
        srcProcess = getFbOwner(pa, size);
        srcAddr = gameFcramBase + (pa - 0x20000000);
    }

    if(srcProcess != 0)
    {
        if(*captureDirtyFlag(dst))
            invalidateCapture(dst, CAPTURE_BUF_SIZE);
        *captureDirtyFlag(dst) = false;
        Result res = svcStartInterProcessDma(&c->dma, hSelf, (u32)dst, srcProcess, srcAddr, size, &config);
        if(R_SUCCEEDED(res) && c->dma != 0)
        {
            c->needCpuCopy = false;
            // While the DMA runs: nobody reads the buffer before it is done, and there is only waiting to do
            invalidateCapture(dst, size);
        }
        else
        {
            c->dma = 0;
            if(srcProcess == gameHandle)
                closeGameHandle(); // not (or no longer) the owner: look again next time
        }
    }
    LightLock_Unlock(&captureLock);
    return true;
}

static void captureFinish(Capture *c)
{
    if(!c->active)
        return;
    if(c->dma != 0)
    {
        bool done = false;
        DmaState state;
        for(u32 spins = 0; spins < 2000 && R_SUCCEEDED(svcGetDmaState(&state, c->dma)); spins++)
        {
            if(state == DMASTATE_DONE)
            {
                done = true;
                break;
            }
            svcSleepThread(50 * 1000);
        }
        svcCloseHandle(c->dma);
        c->dma = 0;
        if(!done)
        {
            dmaTimeouts++;
            c->needCpuCopy = true;
        }
    }
    if(c->needCpuCopy)
    {
        cpuCaptures++;
        *captureDirtyFlag(c->dst) = true;
        memcpy(c->dst, PA_PTR(c->pa), c->size);
    }
    else
        dmaCaptures++;
    c->active = false;
}

// Sparse hash (1 word in 61) for the "did the screen change?" check before
// capturing; works on the framebuffer itself or on a captured copy.
static u32 sampleHash(const void *buf, u32 size)
{
    const vu32 *p = (const vu32 *)buf;
    u32 h = 2166136261u;
    for(u32 i = 0; i < size / 4; i += 61)
        h = (h ^ p[i]) * 16777619u;
    return h;
}

static u32 frameHash(const u8 *buf, u32 size)
{
    const u32 *p = (const u32 *)buf;
    u32 h = 2166136261u;
    for(u32 i = 0; i < size / 4; i += 29)
        h = (h ^ p[i]) * 16777619u;
    return h;
}

// ----------------------------------------------------------------------
// Encoder threads
//
// Each encoder takes, among the screens it may encode, the one whose last
// frame is the oldest and that has a new image. Single mode: one encoder,
// both screens. Dual mode (both screens, New 3DS): encoder 0 on core 3 may
// take either screen, encoder 1 on core 1 only the bottom one, so core 3's
// spare time goes to the bottom screen too. A per-screen claim keeps two
// encoders off the same screen. The application cores (0, and 2 on New 3DS)
// are never used: games run there.
//
// Split mode (both screens, encoder 1 on core 2, client flag bit7): the top
// screen is encoded as two parts, screen columns [0, SPLIT_COLS) and
// [SPLIT_COLS, 400), and both encoders take any part or the bottom screen:
// a game that changes its whole top screen every frame needs more than one
// core (~20 ms per full frame on core 3 alone), while the bottom screen
// rarely does. Each part has its own state (unit) like a screen.

static volatile u8 streamScreens = 1;  // bit0 top, bit1 bottom
static volatile u8 streamQuality[2] = { 70, 70 }; // index 1 top, 0 bottom; current
static volatile u8 maxQuality[2] = { 70, 70 };    // as set by the client (automatic quality: upper limit)
static volatile u8 autoQuality;                    // 0x2B: 0 off, 1 steps, 2 size budget per frame
static volatile u8 autoMinQuality = 30;
static volatile u8 bottomMinFps;                   // 0x2C
static volatile bool preferBottom;                 // the bottom screen is below bottomMinFps
static volatile bool deltaFrames;      // start flag bit4 (TCP): changed-blocks frames
static volatile bool keepAlive;        // start flag bit5 (with deltaFrames): still screens are not sent again
static volatile u8 maxFps[2];          // 0x34: index 1 top, 0 bottom; 0 = no limit
static volatile bool singleEncoder;    // start flag bit6: only the core 3 encoder, even for both screens

// Core 2 (the New 3DS's extra application core) for encoder 1 (bottom screen)
// while no other thread on the console is assigned to it, e.g. in games made
// for the old 3DS (0x2F). Checked when the encoders start and every second
// while streaming; encoder 1 moves back to core 1 when something else wants
// core 2 (a thread's core is fixed: the encoders are restarted).
static volatile u8 core2Mode = 1;     // 0 never, 1 when free
static bool core2Free, core2Broken;   // broken: thread creation failed or it never ran
static u32 core2Foreign, core2ForeignPid, core2ScanUs, core2FullScanUs, core2Scans, core2Switches, appPid;
static u8 appAffinityMask;
static u64 lastCore2Check;

// full: every process; otherwise only applications and applets (system
// modules, KIPs included, have no access to core 2), ~10x cheaper.
// Core 2 counts as used by a process when its affinity mask allows core 2: a
// process can only put threads on cores in its mask. (Listing the threads
// would be more precise, but svcGetThreadList leaks a reference to the
// process on every call, measured: such a process can never be freed after
// it exits, its memory stays taken and the next game hangs at start.)
static void scanCore2(bool full)
{
    u64 t0 = svcGetSystemTick();
    u32 mePid = 0;
    svcGetProcessId(&mePid, CUR_PROCESS_HANDLE);
    s32 n = 0;
    u32 pids[64];
    u32 foreign = 0, firstForeign = 0, app = 0;
    u8 appMask = 0;
    bool ok = R_SUCCEEDED(svcGetProcessList(&n, pids, 64));
    for(s32 i = 0; ok && i < n; i++)
    {
        Handle ph;
        if(pids[i] == mePid || R_FAILED(svcOpenProcess(&ph, pids[i])))
            continue;
        if(svcWaitSynchronization(ph, 0) == 0) // exited
        {
            svcCloseHandle(ph);
            continue;
        }
        u8 mask = 0;
        bool maskOk = R_SUCCEEDED(svcGetProcessAffinityMask(&mask, ph, 4));
        u64 tid = 0;
        svcGetProcessInfo((s64 *)&tid, ph, 0x10001);
        svcCloseHandle(ph);
        u32 tidHigh = (u32)(tid >> 32);
        if(!full && (tid == 0 || (tidHigh & 0xFFFFFFF0) == 0x00040130))
            continue;
        if(tidHigh == 0x00040000) // the application
        {
            app = pids[i];
            appMask = mask;
        }
        if(!maskOk || (mask & 4))
        {
            if(foreign++ == 0)
                firstForeign = pids[i];
        }
    }
    if(ok) // 0 once the application has exited
    {
        appPid = app;
        appAffinityMask = appMask;
    }
    core2ForeignPid = firstForeign;
    core2Foreign = foreign;
    core2Free = ok && foreign == 0;
    core2Scans++;
    if(full)
        core2FullScanUs = ticksToUs(svcGetSystemTick() - t0);
    else
        core2ScanUs = ticksToUs(svcGetSystemTick() - t0);
}
                                       // (leaves core 1 to the network stack)
static vu32 keyGeneration;             // incremented to request full frames
static volatile bool profiling;        // start flag bit1
static volatile bool legacyPipeline;   // start flag bit2: reference encoder, sampled hash
static u32 clockOverheadTicks;         // cost of one svcGetSystemTick, x1000

static void setupThreadVars(void)
{
    // Thread vars for newlib, same as Rosalina's MyThread _thread_begin
    u32 *tls = (u32 *)getThreadLocalStorage();
    memset(tls, 0, 0x80);
    tls[0] = 0x21545624; // THREADVARS_MAGIC
    tls[2] = (u32)_impure_ptr;
}

// Per-screen state, index 1 = top, 0 = bottom. Only the encoder holding a
// screen's claim reads or writes the rest of its state.
typedef struct ScreenState {
    u32 claim;
    u32 unsent;       // frames produced and not sent yet (atomic)
    s32 producer;     // encoder that produced the last frame
    // Changed-blocks frames: hashes of the client's image of the screen
    u32 mcuHash[MAX_MCUS];
    u32 numMcus;      // 0: no reference image
    u32 format;
    u32 keyGen;
    u64 lastKey;
    u32 lastPa;       // framebuffer captured last
    u32 lastImage;    // its image number (displayedImage)
    u64 due;          // frame rate limit: ideal time of the next frame
    u64 shownAt;      // when the app showed the image to be taken; 0: unknown
    u64 lastVerified; // keep-alive mode: last time a still screen was compared in full
    u64 changedAt;    // other codecs: the last frame that changed something
    u8 stillQuality;  // quality of the full frame the client has, 0: it has block updates
    u32 lastSample;   // its sparse hash
    u32 lastHash;     // full hash of the last frame produced
    u64 lastFlip;     // last time the displayed buffer was seen changing
    u64 lastProduced; // capture time of the last frame produced
    u64 lastCheck;    // last sparse-hash check of the framebuffer
    bool inPlace;     // the capture under way was triggered by drawing, not by a flip
    bool predictFull; // most blocks changed last time: encode a full frame directly
    u64 settleAt;     // recapture then: the app may have been drawing during the capture
} ScreenState;

#define NUM_UNITS   3          // 0 bottom, 1 top (split: its first part), 2 the top's second part
#define SPLIT_COLS  208        // 13 MCU rows: parts of 208 and 192 columns
static ScreenState screenState[NUM_UNITS];
static volatile bool splitAllowed; // start flag bit7 (TCP): the client pastes top screen parts
static volatile bool splitTop;     // split mode active (set by startEncoders)
static volatile bool completeInfo; // start flag bit3: the client understands complete images

// Split mode: the whole top screen is captured once, and each part of it is
// encoded by whichever encoder is free. The next image is only captured after
// both parts of this one were encoded, so every image sent has two matching
// parts, also when the link is slow. (With a capture per part, most images
// lost one of them then: the client showed halves of different images.)
static struct {
    u8 *buf;         // encoder 0's second capture buffer; NULL: a capture per part
    u32 lock;        // held while looking for and capturing a new image
    u32 owed;        // bits 1, 2: parts of the capture not finished yet
    u32 todo;        // bits 1, 2: parts no encoder has taken yet
    u32 decided;     // bits 1, 2: part finished; bits 3, 4: and it changed
    s32 capturer;    // encoder whose core invalidated the buffer's cached lines
    Capture cap;
    u32 captureUs;
} topPair;
static u32 slotOrder;

// Part u is finished. Returns true if the other one was finished before and
// `other` tells whether it changed.
static bool pairDecide(u32 u, bool changed, bool *other)
{
    u32 old = __atomic_fetch_or(&topPair.decided, (1u << u) | (changed ? 4u << u : 0), __ATOMIC_ACQ_REL);
    *other = (old & (4u << (3 - u))) != 0;
    return (old & (1u << (3 - u))) != 0;
}

static inline void pairFinish(u32 u)
{
    __atomic_and_fetch(&topPair.owed, ~(1u << u), __ATOMIC_RELEASE);
}

static inline void unitGeometry(u32 u, bool split, bool *top, u32 *col0, u32 *cols)
{
    *top = u != 0;
    *col0 = u == 2 ? SPLIT_COLS : 0;
    *cols = u == 0 ? BOTTOM_WIDTH : (!split ? TOP_WIDTH : (u == 1 ? SPLIT_COLS : TOP_WIDTH - SPLIT_COLS));
}

static inline bool claimScreen(u32 s)
{
    u32 expected = 0;
    return __atomic_compare_exchange_n(&screenState[s].claim, &expected, 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

static inline void releaseScreen(u32 s)
{
    __atomic_store_n(&screenState[s].claim, 0, __ATOMIC_RELEASE);
}

// Frame rate limit (0x34). The images are chosen by when the app showed them,
// not by when an encoder gets to them: otherwise the other screen, which keeps
// the encoder busy, decides which ones are left out. An image is allowed from
// half an image (8 ms) before the ideal time, and also if it is due and no
// other one followed (the app stopped or is slow). The other part of the top
// screen already taken from the same image is always allowed: the client needs
// both.
static bool rateAllows(u32 u, bool split, bool flipped, u32 image, u64 now)
{
    ScreenState *st = &screenState[u];
    u32 fps = maxFps[u != 0];
    st->shownAt = now;
    if(fps == 0)
        return true;
    if(!flipped)
        return now + SYSCLOCK_ARM11 / 1000 >= st->due;
    bool seen = (u32)__atomic_load_n(&flipState[u != 0], __ATOMIC_ACQUIRE) == image; // by the flip monitor
    u64 flip = seen ? __atomic_load_n(&flipTick[u != 0], __ATOMIC_RELAXED) : now;
    bool inTime = flip + SYSCLOCK_ARM11 / 125 >= st->due;
    if(inTime)
        st->shownAt = flip;
    if(split && u != 0 && __atomic_load_n(&screenState[3 - u].lastImage, __ATOMIC_RELAXED) == image)
        return true;
    return inTime || (now >= st->due && now > flip + SYSCLOCK_ARM11 / 50);
}

static void rateFrameTaken(u32 u, u64 now)
{
    ScreenState *st = &screenState[u];
    u32 fps = maxFps[u != 0];
    if(fps == 0)
    {
        st->due = 0;
        return;
    }
    // On an even grid, but at most half an image (8 ms) ahead of the real ones:
    // 30 fps stays locked to every second flip of a 59.8 Hz screen
    u64 interval = SYSCLOCK_ARM11 / fps;
    u64 shown = st->shownAt != 0 && st->shownAt <= now ? st->shownAt : now;
    u64 earliest = shown + interval - SYSCLOCK_ARM11 / 125;
    st->due = st->due + interval > earliest ? st->due + interval : earliest;
    if(st->due > shown + interval + SYSCLOCK_ARM11 / 100) // the limit was raised
        st->due = shown + interval;
}

// With the claim held: does screen s have an image worth encoding? A
// double-buffered app flips the displayed buffer for every frame (free to
// check); for an app drawing in place, compare a sparse hash read straight
// from the framebuffer (at most every 4 ms).
static bool newFrameReady(u32 u, bool split, u64 now)
{
    ScreenState *st = &screenState[u];
    u64 last = keepAlive && st->lastVerified > st->lastProduced ? st->lastVerified : st->lastProduced;
    st->shownAt = 0;
    if(legacyPipeline || now - last >= REFRESH_TICKS)
        return true;

    bool top;
    u32 col0, cols;
    unitGeometry(u, split, &top, &col0, &cols);
    u32 pa = displayedFbPa(top);
    u32 image = displayedImage(top, pa);
    if(pa != st->lastPa || image != st->lastImage)
    {
        if(!rateAllows(u, split, true, image, now))
            return false;
        st->lastFlip = now;
        st->inPlace = false;
        return true;
    }
    if(now - st->lastFlip < SYSCLOCK_ARM11 / 4)
        return false; // flipping app: wait for its next flip

    if(!rateAllows(u, split, false, image, now))
        return false;

    // An app drawing into the displayed buffer: a capture may have caught it
    // mid-frame (tearing), and the sparse hash can miss the rest of the
    // drawing, so capture once more shortly after. Unchanged blocks cost
    // nothing; with whole frames an identical one is dropped after encoding.
    if(st->settleAt != 0 && now >= st->settleAt)
    {
        st->settleAt = 0;
        st->inPlace = true;
        return true;
    }
    if(now - st->lastCheck < SYSCLOCK_ARM11 / 250)
        return false;
    st->lastCheck = now;
    u32 stride = top ? GPU_FB_TOP_STRIDE : GPU_FB_BOTTOM_STRIDE;
    if(sampleHash(PA_PTR(pa + col0 * stride), cols * stride) != st->lastSample)
    {
        st->inPlace = true;
        return true;
    }
    streamerDiag.framesSkipped++;
    return false;
}

// Claims a unit (screen or top screen part) with a new image, oldest frame
// first (the bottom screen first while it has priority); -1 if none. A unit
// whose last frame from another encoder is not sent yet is left alone, so
// that the frames of each unit are sent in order.
static inline bool unitBefore(u32 a, u32 b)
{
    if(preferBottom && (a == 0 || b == 0))
        return a == 0;
    return screenState[a].lastProduced < screenState[b].lastProduced;
}

static inline bool pairTake(u32 u)
{
    return (__atomic_fetch_and(&topPair.todo, ~(1u << u), __ATOMIC_ACQ_REL) & (1u << u)) != 0;
}

// Split mode, with the claim on part u: is there something to encode? Either
// this part of the last capture, or a new image, which is captured here.
static bool pairReady(u32 u, u64 now, s32 me)
{
    if(__atomic_load_n(&topPair.owed, __ATOMIC_ACQUIRE) != 0)
        return pairTake(u);
    u32 expected = 0;
    if(!__atomic_compare_exchange_n(&topPair.lock, &expected, 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
        return false;

    // Nobody encodes a part now and we have the lock: both states are ours
    bool ready = false;
    ScreenState *st = &screenState[u], *other = &screenState[3 - u];
    if(__atomic_load_n(&topPair.owed, __ATOMIC_ACQUIRE) != 0)
        ready = pairTake(u); // captured in the meantime
    else if(newFrameReady(u, true, now))
    {
        Capture *c = &topPair.cap;
        memset(c, 0, sizeof(*c));
        if(captureStart(true, 0, TOP_WIDTH, topPair.buf, c))
        {
            st->lastImage = other->lastImage = c->image;
            st->lastPa = other->lastPa = c->pa;
            other->lastFlip = st->lastFlip;
            other->inPlace = st->inPlace;
            other->settleAt = st->settleAt;
            rateFrameTaken(u, now);
            other->due = st->due;
            captureFinish(c);
            topPair.capturer = me;
            topPair.captureUs = ticksToUs(svcGetSystemTick() - now);
            __atomic_store_n(&topPair.decided, 0, __ATOMIC_RELAXED);
            __atomic_store_n(&topPair.todo, 6u & ~(1u << u), __ATOMIC_RELAXED); // u is ours
            __atomic_store_n(&topPair.owed, 6, __ATOMIC_RELEASE);
            ready = true;
        }
    }
    __atomic_store_n(&topPair.lock, 0, __ATOMIC_RELEASE);
    return ready;
}

static int pickUnit(u8 screens, bool split, u64 now, s32 me)
{
    u32 order[NUM_UNITS], n = 0;
    if(screens & 1)
    {
        order[n++] = 1;
        if(split)
            order[n++] = 2;
    }
    if(screens & 2)
        order[n++] = 0;
    for(u32 i = 1; i < n; i++) // stable: the top screen first on ties
        for(u32 j = i; j > 0 && unitBefore(order[j], order[j - 1]); j--)
        {
            u32 t = order[j];
            order[j] = order[j - 1];
            order[j - 1] = t;
        }

    for(u32 i = 0; i < n; i++)
    {
        u32 u = order[i];
        if(!claimScreen(u))
            continue; // another encoder is on it
        if(__atomic_load_n(&screenState[u].unsent, __ATOMIC_ACQUIRE) != 0 && screenState[u].producer != me)
        {
            releaseScreen(u);
            continue;
        }
        if(split && u != 0 && topPair.buf != NULL)
        {
            if(pairReady(u, now, me))
                return (int)u;
        }
        else if(newFrameReady(u, split, now))
            return (int)u;
        releaseScreen(u);
    }
    return -1;
}

// Size budget per frame (0x2B mode 2). The sender measures the speed of the
// link (linkRate). Bytes accrue at 90% of it and every frame takes its size
// off that credit; a frame may use one image interval's worth plus a small
// part of the credit. The size at a quality is predicted from the last
// frames, normalized to quality 85. The constants come from a simulation with
// link stalls: faster reactions made the quality swing between the limits.
#define LINK_RATE_START 1500000u
#define LINK_RATE_MIN   100000u
#define LINK_RATE_MAX   2500000u
#define JPEG_HEADERS    620     // about, does not depend on the quality

enum { BUDGET_FULL, BUDGET_DELTA, BUDGET_CODEC, BUDGET_H264, NUM_BUDGETS }; // kinds of frames, see mcuSize

static volatile u32 linkRate = LINK_RATE_START; // bytes/s, written by the session thread
static struct {
    u32 lock;
    u64 tick;
    s32 credit;             // bytes
    u32 image;              // top screen image topQ was chosen for (split: same for both parts)
    u8 topQ;                // 0: none
    u8 fullQ[2];            // last quality of a full frame, per screen
    u32 unitSize[NUM_UNITS];// last size of each unit at quality 85
    u32 rateImage[2];       // images per second of the app: count and time of the last measurement
    u64 rateTick[2];
    u32 imageFps[2];        // 0: unknown (or not flipping)
    u32 share;              // part of the allowed size that is used, 1/256 (see budgetShare)
    u32 waitPct;            // smoothed
    u64 shareTick, waitTicks;
    u32 topAllowed;         // bytes the last image of the top screen was allowed to have
    u32 mcuSize[2][NUM_BUDGETS]; // [screen][full, changed blocks, JPEG+, H.264]: size of a block at quality 85, 1/16 bytes
} budget;

// Frame size relative to quality 85 (256), at qualities 5, 10 .. 100.
// Measured on near-lossless recordings (HOME Menu, a 2D game) with the tables of jpeg.c, 4:2:0
static const u16 qualitySize[20] = {
    29, 45, 59, 71, 81, 89, 98, 106, 113, 122, 131, 142, 156, 174, 194, 221, 256, 327, 445, 712
};

static u32 relativeSize(u32 q)
{
    if(q <= 5)
        return qualitySize[0];
    u32 i = q / 5 - 1, f = q % 5;
    return f == 0 ? qualitySize[i] : (qualitySize[i] * (5 - f) + qualitySize[i + 1] * f) / 5;
}

static void budgetLock(void)
{
    u32 expected = 0;
    while(!__atomic_compare_exchange_n(&budget.lock, &expected, 1, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
    {
        expected = 0;
        svcSleepThread(20 * 1000); // held for a few us by the other encoder
    }
}

static void budgetUnlock(void)
{
    __atomic_store_n(&budget.lock, 0, __ATOMIC_RELEASE);
}

// While no encoder runs
static void budgetReset(void)
{
    memset(&budget, 0, sizeof(budget));
    budget.tick = budget.shareTick = svcGetSystemTick();
    budget.share = 256;
    for(u32 i = 0; i < 2; i++)
    {
        budget.mcuSize[i][BUDGET_FULL] = budget.mcuSize[i][BUDGET_DELTA] = 100 * 16; // 37 KB for a full top screen
        budget.mcuSize[i][BUDGET_CODEC] = budget.mcuSize[i][BUDGET_H264] = 50 * 16;
    }
    linkRate = LINK_RATE_START;
}

// The frame rate comes first: while the encoder waits for the sender, the frames get smaller, and
// slowly larger again after that. Every 500 ms; the constants come from a simulation, too.
static void budgetShare(u64 now)
{
    u64 dt = now - budget.shareTick;
    if(dt < SYSCLOCK_ARM11 / 2)
        return;
    u64 wait = encoders[0].slotWaitTicks;
    u32 pct = wait > budget.waitTicks ? (u32)((wait - budget.waitTicks) * 100 / dt) : 0;
    budget.shareTick = now;
    budget.waitTicks = wait;
    budget.waitPct = (budget.waitPct * 2 + (pct > 100 ? 100 : pct) * 3) / 5;
    if(budget.waitPct > 15)
    {
        u32 less = (budget.waitPct - 15) / 2; // percent
        budget.share = budget.share * (100 - (less > 20 ? 20 : less)) / 100;
        if(budget.share < 90)
            budget.share = 90;
    }
    else if(budget.waitPct < 9)
        budget.share = budget.share + 5 > 256 ? 256 : budget.share + 5;
}

// Quality for a frame of numMcus blocks of unit u
static int budgetQuality(u32 u, bool split, u32 image, u32 kind, u32 numMcus)
{
    u32 s = u != 0;
    int maxQ = maxQuality[s], minQ = autoMinQuality < maxQ ? autoMinQuality : maxQ;
    budgetLock();
    u64 now = svcGetSystemTick();
    s32 rate = (s32)(linkRate / 10 * 9);
    u64 dt = now - budget.tick;
    budget.tick = now;
    budgetShare(now);
    if(dt > SYSCLOCK_ARM11 / 25)
        dt = SYSCLOCK_ARM11 / 25; // the time of a stall is lost, not saved up
    s32 credit = budget.credit + (s32)((u64)rate * dt / SYSCLOCK_ARM11);
    budget.credit = credit = credit > rate / 15 ? rate / 15 : credit;

    int q;
    if(split && u != 0 && budget.topQ != 0 && budget.image == image)
        q = budget.topQ < maxQ ? budget.topQ : maxQ; // no visible seam between the parts
    else
    {
        u32 size = numMcus * budget.mcuSize[s][kind] / 16;
        if(split && u != 0)
            size += budget.unitSize[3 - u];
        u64 since = now - budget.rateTick[s];
        if(since >= SYSCLOCK_ARM11 / 2)
        {
            u32 fps = (u32)(((u64)(image - budget.rateImage[s]) * SYSCLOCK_ARM11 + since / 2) / since);
            budget.imageFps[s] = budget.rateTick[s] != 0 && fps >= 10 && fps <= 60 ? fps : 0;
            budget.rateTick[s] = now;
            budget.rateImage[s] = image;
        }
        u32 fps = maxFps[s] != 0 ? maxFps[s] : 60;
        if(budget.imageFps[s] != 0 && budget.imageFps[s] < fps)
            fps = budget.imageFps[s];
        s32 allowed = rate / (s32)fps;
        if(s == 0 && (streamScreens & 1))
            allowed /= 2; // most of it is for the top screen
        s32 least = allowed / 4;
        allowed += credit / 12;
        if(allowed < least)
            allowed = least;
        allowed = allowed * (s32)budget.share / 256;
        if(s == 1)
            budget.topAllowed = (u32)allowed;

        q = maxQ;
        while(q > minQ && (u64)size * relativeSize((u32)q) / 256 > (u32)allowed)
            q--;
        if(kind != BUDGET_DELTA)
        {
            // Down at once, up slowly, and no flicker by one or two points
            int last = budget.fullQ[s];
            if(last != 0 && q > last)
                q = q < last + 4 && q < maxQ ? last : last + 1;
            q = q > maxQ ? maxQ : (q < minQ ? minQ : q);
            budget.fullQ[s] = (u8)q;
        }
        if(s == 1)
        {
            budget.topQ = (u8)q;
            budget.image = image;
        }
        streamQuality[s] = (u8)q;
    }
    budgetUnlock();
    return q;
}

// size 0: the unit did not change
static void budgetFrame(u32 u, u32 kind, u32 numMcus, int q, u32 size)
{
    u32 s = u != 0;
    budgetLock();
    u32 headers = kind >= BUDGET_CODEC ? 0 : JPEG_HEADERS;
    u32 ref = size > headers ? (size - headers) * 256 / relativeSize((u32)q) : 0;
    budget.unitSize[u] = ref;
    if(ref != 0 && numMcus != 0)
    {
        u32 *m = &budget.mcuSize[s][kind];
        *m = (*m + ref * 16 / numMcus) / 2;
    }
    s32 credit = budget.credit - (s32)size, least = -(s32)(linkRate / 10);
    budget.credit = credit < least ? least : credit;
    budgetUnlock();
}

// Session thread, after sending a frame: the speed of the link while sending.
// send() returns at once while the socket's buffer has room, so with little
// to send this is too high; such samples only count while the quality is
// reduced (then they are what raises it again).
static void linkRateSample(u32 bytes, u64 ticks, bool reset)
{
    static u32 sumBytes;
    static u64 sumTicks;
    if(reset)
        sumBytes = 0, sumTicks = 0;
    sumBytes += bytes;
    sumTicks += ticks;
    const u64 unit = SYSCLOCK_ARM11 / 50; // 20 ms
    if(sumTicks < unit)
        return;
    u64 sample = (u64)sumBytes * SYSCLOCK_ARM11 / sumTicks;
    if(sample > LINK_RATE_MAX)
        sample = LINK_RATE_MAX;
    // Average over ~1.3 s of sending; one long stall counts at most double
    s32 weight = sumTicks >= 2 * unit ? 2 : 1;
    sumBytes = 0;
    sumTicks = 0;
    s32 rate = (s32)linkRate;
    bool reduced = ((streamScreens & 1) && streamQuality[1] < maxQuality[1]) ||
                   ((streamScreens & 2) && streamQuality[0] < maxQuality[0]);
    if((s32)sample > rate && !reduced)
        return;
    rate += ((s32)sample - rate) / 64 * weight;
    linkRate = rate < (s32)LINK_RATE_MIN ? LINK_RATE_MIN : (u32)rate;
}

// Part u of the shared capture did not change. True: send an empty part (the
// other one was sent and waits for it). Otherwise the part is finished here.
static bool partUnchanged(u32 u)
{
    bool otherChanged;
    if(pairDecide(u, false, &otherChanged) && otherChanged && completeInfo)
        return true;
    pairFinish(u);
    return false;
}

// ----------------------------------------------------------------------
// Other codecs (0x38): encoder 0 (core 3) takes both screens in turn and splits
// every image between itself and helper threads: on core 2 while nothing else
// uses it, and on core 0 with the lowest priority, in the time the game leaves.

#define NUM_CODECS      3
#define NUM_HELPERS     2
#define HELPER_STACK    0x4000
#define TEAM_ADDR       (BUFFERS_ADDR + BUFFERS_STRIDE) // encoder 1's, which does not run then

static const Codec *const codecs[NUM_CODECS] = { NULL, &codecJpegPlus, &codecH264 };
#define CODEC_AUTO      3           // top screen: JPEG+ or H.264, see autoFormat
static volatile u8 screenCodec[2];  // index 1 top, 0 bottom
static volatile bool useCore0 = true;
static u64 core0Retry;              // not before: the game needed the core
static u32 core0Pause, core0Drops;  // seconds
static vu32 core0Boosts;

static struct {
    u8 *mem;                        // NULL: not in use
    u32 size;
    const Codec *codec[2];          // per screen, NULL: JPEG
    void *work[2], *topWork[2];     // topWork: of JPEG+ and H.264, if the format is automatic
    CodecEnv env;
    Handle thread[NUM_HELPERS], start[NUM_HELPERS], finished;
    s32 core[NUM_HELPERS];
    u32 numHelpers;
    bool hasCore0, hasCore2;
    volatile bool quit;
    // The jobs of one run(): taken with a compare-and-swap of `ticket` (number of the run << 16 |
    // jobs << 8 | next job). Who got one may use the rest: the run ends only after that job, too.
    void (*job)(void *, uint32_t);
    void *arg;
    u32 run, ticket, left;
    const u8 *fb;                   // the image, and its number
    u32 image;
    bool fbFromCpu;                 // copied by the CPU: the caches agree, and may hold the only copy
    u64 frameWait, waitTicks;       // for helpers that were not done yet: last frame, all
    u32 frames, slow;
    volatile bool core0Busy;
} team;

static s32 teamTake(void)
{
    u32 t = __atomic_load_n(&team.ticket, __ATOMIC_ACQUIRE);
    while((t & 0xFF) < (t >> 8 & 0xFF))
        if(__atomic_compare_exchange_n(&team.ticket, &t, t + 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return (s32)(t & 0xFF);
    return -1;
}

static void helperMain(void *arg)
{
    u32 me = (u32)arg, image = 0;
    setupThreadVars();
    for(;;)
    {
        svcWaitSynchronization(team.start[me], -1LL);
        if(team.quit)
            break;
        for(s32 i; (i = teamTake()) >= 0;)
        {
            if(image != team.image) // this core may still cache lines of the image before
            {
                image = team.image;
                if(!team.fbFromCpu)
                    flushOwnCache();
            }
            team.job(team.arg, (u32)i);
            if(__atomic_sub_fetch(&team.left, 1, __ATOMIC_ACQ_REL) == 0)
                svcSignalEvent(team.finished);
        }
    }
    svcExitThread();
}

// CodecEnv.run, on encoder 0
static void teamRun(void *user, void (*job)(void *, uint32_t), void *arg, uint32_t n)
{
    (void)user;
    if(n == 0)
        return;
    team.job = job;
    team.arg = arg;
    __atomic_store_n(&team.left, n, __ATOMIC_RELEASE);
    __atomic_store_n(&team.ticket, ++team.run << 16 | n << 8, __ATOMIC_RELEASE);
    for(u32 i = 0; i < team.numHelpers && i + 1 < n; i++)
        svcSignalEvent(team.start[i]);
    for(s32 i; (i = teamTake()) >= 0;)
    {
        job(arg, (u32)i);
        __atomic_sub_fetch(&team.left, 1, __ATOMIC_ACQ_REL);
    }
    if(__atomic_load_n(&team.left, __ATOMIC_ACQUIRE) == 0)
        return;
    // A helper that has not started yet is not waited for: its jobs were done here. One that has
    // may have lost its core to the game in the middle: after 15 ms it goes before the game once.
    u64 t0 = svcGetSystemTick();
    bool boosted = false;
    while(__atomic_load_n(&team.left, __ATOMIC_ACQUIRE) != 0)
    {
        if(svcWaitSynchronization(team.finished, 15 * 1000 * 1000LL) != 0 && !boosted)
        {
            s32 prio = 60;
            svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
            for(u32 i = 0; i < team.numHelpers; i++)
                svcSetThreadPriority(team.thread[i], prio);
            boosted = true;
            core0Boosts++;
        }
    }
    for(u32 i = 0; boosted && i < team.numHelpers; i++)
        svcSetThreadPriority(team.thread[i], 63);
    team.frameWait += svcGetSystemTick() - t0;
}

static void stopTeam(void)
{
    if(team.mem == NULL)
        return;
    team.quit = true;
    for(u32 i = 0; i < team.numHelpers; i++)
    {
        svcSetThreadPriority(team.thread[i], 60); // it must get to run to end
        svcSignalEvent(team.start[i]);
        svcWaitSynchronization(team.thread[i], -1LL);
        svcCloseHandle(team.thread[i]);
        svcCloseHandle(team.start[i]);
    }
    if(team.finished != 0)
        svcCloseHandle(team.finished);
    u32 tmp;
    svcControlMemory(&tmp, (u32)team.mem, 0, team.size, MEMOP_FREE, 0);
    memset(&team, 0, sizeof(team));
}

// Automatic format of the top screen. JPEG+ is the fast one (60 images/s), H.264 needs about half the
// data, but twice the time. So: H.264 once the link only leaves a poor quality for JPEG+, and back when
// JPEG+ would be good again. That is known from the sizes of both right after a change; the pause
// before going back gets longer each time it turns out to be too early.
// In the same scene on the same link JPEG+ had quality 65 where H.264 had 75, at the same 52 images/s. On a
// good link JPEG+ has 80 at 59 images/s. Above 75, H.264 takes too long.
#define AUTO_POOR   67
#define AUTO_GOOD   74
#define AUTO_H264_MAX 75
static struct {
    bool h264;
    u64 since;          // last change
    u64 sign;           // since when the reason to change has been there, 0: it is not
    u32 quality;        // smoothed, * 256; 0: none yet
    u32 need;           // H.264: size JPEG+ would have at AUTO_GOOD, in percent of the allowed one, * 256
    u32 jpegSize;       // H.264: budget size of JPEG+ at the change
    u32 ratio;          // JPEG+ to H.264, * 256; 0: not known yet
    u32 pause;          // seconds
    u32 changes;
} autoTop;

static inline u32 smooth(u32 average, u32 value) // value * 256, over ~1 s
{
    return average == 0 ? value * 256 : average + (s32)(value * 256 - average) / 32;
}

// Before an image of the top screen. True: change the format
static bool autoFormat(u64 now)
{
    const u64 second = SYSCLOCK_ARM11;
    u32 q = budget.fullQ[1], maxQ = (u32)maxQuality[1];
    if(autoQuality != 2 || q == 0 || budget.topAllowed == 0)
        return false; // a fixed quality says nothing about the link
    if(autoTop.since == 0)
        autoTop.since = now;
    u64 age = now - autoTop.since;
    autoTop.quality = smooth(autoTop.quality, q);
    bool reason;
    u64 wait;
    if(!autoTop.h264)
    {
        u32 poor = maxQ * 7 / 8 < AUTO_POOR ? maxQ * 7 / 8 : AUTO_POOR;
        reason = age > 3 * second && autoTop.quality < poor * 256;
        wait = 2 * second;
    }
    else
    {
        u32 size = budget.mcuSize[1][BUDGET_H264], good = maxQ < AUTO_GOOD ? maxQ : AUTO_GOOD;
        if(age < 2 * second || size == 0)
            return false;
        if(autoTop.ratio == 0)
        {
            autoTop.ratio = autoTop.jpegSize * 256 / size;
            autoTop.ratio = autoTop.ratio < 256 ? 256 : (autoTop.ratio > 1024 ? 1024 : autoTop.ratio);
        }
        u32 jpeg = (u32)((u64)size * autoTop.ratio / 256 * MAX_MCUS / 16 * relativeSize(good) / 256);
        u32 percent = jpeg / (budget.topAllowed / 100 + 1);
        autoTop.need = smooth(autoTop.need, percent > 1000 ? 1000 : percent);
        // Or the link has become faster without notice (it is only measured when it is used fully): try
        u32 best = maxQ < AUTO_H264_MAX ? maxQ : AUTO_H264_MAX;
        bool idle = age > 30 * second && autoTop.quality >= (best - 1) * 256;
        reason = age > autoTop.pause * second && (idle || autoTop.need < 90 * 256);
        wait = 4 * second;
    }
    if(!reason)
    {
        autoTop.sign = 0;
        return false;
    }
    if(autoTop.sign == 0)
        autoTop.sign = now;
    if(now - autoTop.sign < wait)
        return false;

    if(!autoTop.h264)
    {
        bool early = autoTop.changes != 0 && age < 20 * second;
        autoTop.pause = !early ? 8 : (autoTop.pause < 120 ? autoTop.pause * 2 : 240);
        autoTop.jpegSize = budget.mcuSize[1][BUDGET_CODEC];
    }
    autoTop.h264 = !autoTop.h264;
    autoTop.since = now;
    autoTop.sign = 0;
    autoTop.quality = autoTop.need = autoTop.ratio = 0;
    autoTop.changes++;
    return true;
}

static bool core0Wanted(void)
{
    return useCore0 && svcGetSystemTick() >= core0Retry;
}

// Before the encoder's thread. False: no memory
static bool startTeam(bool allowHelpers)
{
    s32 cores[NUM_HELPERS];
    u32 wanted = 0;
    if(allowHelpers && core2Mode && !core2Broken)
    {
        scanCore2(true);
        lastCore2Check = svcGetSystemTick();
        if(core2Free)
            cores[wanted++] = 2;
    }
    if(allowHelpers && core0Wanted())
        cores[wanted++] = 0;

    // Automatic: memory for both formats. H.264 is too slow for one core alone
    bool both = (streamScreens & 1) && screenCodec[1] == CODEC_AUTO && wanted != 0;
    const Codec *first[2];
    for(u32 s = 0; s < 2; s++)
    {
        u32 id = screenCodec[s] == CODEC_AUTO ? 1 : screenCodec[s];
        first[s] = (streamScreens & (s ? 1 : 2)) ? codecs[id] : NULL;
    }
    u32 workSize[3], stacks = wanted * HELPER_STACK, size = 0;
    Result res = -1;
    u32 addr = 0;
    for(u32 attempt = both ? 0 : 2; attempt < 4 && R_FAILED(res); attempt++) // BASE and SYSTEM, then only JPEG+
    {
        u32 region = attempt & 1;
        both = attempt < 2;
        size = stacks;
        for(u32 s = 0; s < 3; s++)
        {
            const Codec *codec = s < 2 ? first[s] : (both ? &codecH264 : NULL);
            workSize[s] = codec == NULL ? 0 :
                ((u32)codec->workSize(SCREEN_HEIGHT, s ? TOP_WIDTH : BOTTOM_WIDTH, wanted + 1) + 31) & ~31u;
            size += workSize[s];
        }
        size = (size + 0xFFF) & ~0xFFFu;
        if(size > BUFFERS_STRIDE)
            continue;
        if(region == 0 && regionFree(3) < (s64)size + CAPTURE_BUF_SIZE + NUM_SLOTS * SLOT_BUF_SIZE + BASE_RESERVE)
            continue; // the encoder's buffers come after this
        res = svcControlMemoryEx(&addr, TEAM_ADDR, 0, size,
                                 MEMOP_ALLOC | (region == 0 ? MEMOP_REGION_BASE : MEMOP_REGION_SYSTEM),
                                 MEMPERM_READ | MEMPERM_WRITE, true);
    }
    if(R_FAILED(res))
        return false;
    memset(&team, 0, sizeof(team));
    team.mem = (u8 *)addr;
    team.size = size;

    bool ok = R_SUCCEEDED(svcCreateEvent(&team.finished, RESET_ONESHOT));
    for(u32 i = 0; ok && i < wanted; i++)
    {
        u32 n = team.numHelpers;
        if(R_FAILED(svcCreateEvent(&team.start[n], RESET_ONESHOT)))
            break;
        if(R_FAILED(svcCreateThread(&team.thread[n], helperMain, n, (u32 *)(team.mem + (n + 1) * HELPER_STACK), 63, cores[i])))
        {
            svcCloseHandle(team.start[n]);
            continue;
        }
        team.core[n] = cores[i];
        team.hasCore0 = team.hasCore0 || cores[i] == 0;
        team.hasCore2 = team.hasCore2 || cores[i] == 2;
        team.numHelpers++;
    }
    team.env = (CodecEnv){ team.numHelpers + 1, teamRun, NULL };
    u8 *work = team.mem + stacks;
    for(u32 s = 0; ok && s < 2; s++)
    {
        if(workSize[s] == 0)
            continue;
        ok = first[s]->init(work, workSize[s], SCREEN_HEIGHT, s ? TOP_WIDTH : BOTTOM_WIDTH, &team.env);
        team.codec[s] = first[s];
        team.work[s] = work;
        work += workSize[s];
    }
    if(ok && workSize[2] != 0 && team.numHelpers != 0)
    {
        ok = codecH264.init(work, workSize[2], SCREEN_HEIGHT, TOP_WIDTH, &team.env);
        team.topWork[0] = team.work[1];
        team.topWork[1] = work;
        if(autoTop.h264) // as before the encoders were restarted
        {
            team.codec[1] = &codecH264;
            team.work[1] = work;
        }
    }
    if(!ok)
        stopTeam();
    return ok;
}

// A captured image of unit u (a whole screen), claimed. True: the slot has a frame to send.
// sameSample: the sparse hash is the one of the image before.
static bool codecFrame(Encoder *e, FrameSlot *slot, u32 u, const Capture *c, u64 t0, u64 t1, bool sameSample)
{
    u32 s = u != 0, numMcus = MCUS_X * (c->ci.columns / 16);
    ScreenState *st = &screenState[u];
    if(s == 1 && team.topWork[1] != NULL && autoFormat(t1))
    {
        team.codec[1] = autoTop.h264 ? &codecH264 : &codecJpegPlus;
        team.work[1] = team.topWork[autoTop.h264];
        st->numMcus = 0; // a key frame
    }
    const Codec *codec = team.codec[s];
    bool h264 = codec == &codecH264;
    u32 generation = keyGeneration;
    bool key = st->numMcus != numMcus || st->format != c->ci.format || st->keyGen != generation;
    // Still for 500 ms: once more at the set quality. H.264 improves the blocks that were coded
    // with less, JPEG+ needs a key frame for that
    bool refine = !key && sameSample && st->stillQuality < maxQuality[s] && t1 - st->changedAt >= REFRESH_TICKS;
    bool sendKey = key || (refine && !h264);
    u32 kind = sendKey ? BUDGET_FULL : h264 ? BUDGET_H264 : BUDGET_CODEC;
    bool budgeted = autoQuality == 2 && !refine;
    int q = refine ? maxQuality[s] : budgeted ? budgetQuality(u, false, c->image, kind, numMcus) : streamQuality[s];
    if(budgeted && h264 && s == 1 && team.topWork[1] != NULL && q > AUTO_H264_MAX)
        q = AUTO_H264_MAX;

    team.fb = c->dst;
    team.fbFromCpu = *captureDirtyFlag(c->dst);
    team.frameWait = 0;
    __atomic_add_fetch(&team.image, 1, __ATOMIC_RELEASE);
    const CodecFrame frame = { c->dst, c->ci.format, c->ci.stride, SCREEN_HEIGHT, c->ci.columns };
    u32 size = (u32)codec->encode(team.work[s], &frame, q, sendKey, slot->data, SLOT_DATA_CAP);
    u64 t2 = svcGetSystemTick();

    team.frames++;
    team.waitTicks += team.frameWait;
    if(team.hasCore0) // often late: the game needs its core
    {
        if(team.frameWait > SYSCLOCK_ARM11 / 1000 * 6)
            team.slow += 3;
        else if(team.slow > 0)
            team.slow--;
        if(team.slow >= 30)
            team.core0Busy = true;
    }

    if(size == 0) // did not fit: a key frame with less quality
    {
        st->numMcus = 0;
        if(refine)
            st->changedAt = t1;
        else if(budgeted)
        {
            budgetFrame(u, kind, numMcus, q, SLOT_DATA_CAP * 2);
            __atomic_store_n(&budget.topQ, 0, __ATOMIC_RELAXED);
        }
        else
            streamQuality[s] = (u8)(q > 15 ? q - 10 : 5);
        releaseScreen(u);
        return false;
    }

    // Did anything change? H.264: a few bytes per slice if not
    bool unchanged = !sendKey && (h264 ? size <= 16 * team.env.cores : size == 1);
    if(sendKey || (h264 && !unchanged))
        st->stillQuality = (u8)q;
    else if(h264 ? q > st->stillQuality : !unchanged && q < st->stillQuality)
        st->stillQuality = (u8)q;
    if(!unchanged && !refine)
        st->changedAt = t1;
    st->numMcus = numMcus;
    st->format = c->ci.format;
    st->keyGen = generation;
    budgetFrame(u, kind, numMcus, q, size);
    st->settleAt = st->inPlace ? t1 + SYSCLOCK_ARM11 / 125 : 0;
    st->inPlace = false;
    if(unchanged && !h264) // the client needs nothing (but every packet of H.264: they are numbered)
    {
        st->lastVerified = t1;
        streamerDiag.framesSkipped++;
        releaseScreen(u);
        svcSleepThread(1 * 1000 * 1000LL);
        return false;
    }
    st->lastProduced = t1;
    st->producer = (s32)(e - encoders);
    __atomic_add_fetch(&st->unsent, 1, __ATOMIC_RELEASE);
    releaseScreen(u);

    slot->size = size;
    slot->screen = (u8)s;
    slot->unit = (u8)u;
    slot->part = slot->complete = slot->delta = false;
    slot->partRow = slot->partRows = 0;
    slot->codec = h264 ? 2 : 1;
    slot->key = h264 ? slot->data[4] == 0x67 : sendKey; // (H.264 may have needed a second try, as a key frame)
    slot->seq = c->seq;
    slot->shownMs = c->shownMs;
    slot->quality = (u8)q;
    slot->captureUs = ticksToUs(t1 - t0);
    slot->encodeUs = ticksToUs(t2 - t1);
    slot->order = __atomic_fetch_add(&slotOrder, 1, __ATOMIC_ACQ_REL);
    streamerDiag.lastCaptureUs = slot->captureUs;
    streamerDiag.lastEncodeUs = slot->encodeUs;
    streamerDiag.framesEncoded++;
    e->framesEncoded++;
    return true;
}

static void encoderMain(void *arg)
{
    Encoder *e = (Encoder *)arg;
    setupThreadVars();

    s32 me = (s32)(e - encoders);
    JpegEncoder encs[2]; // per screen (quality)
    int encQuality[2] = { -1, -1 }, encChroma[2] = { -1, -1 };
    memset(encs, 0, sizeof(encs));
    for(u32 i = 0; i < 2; i++)
    {
        encs[i].clock = profiling ? svcGetSystemTick : NULL;
        encs[i].reference = legacyPipeline;
    }
    u32 slotIdx = 0;

    while(e->run)
    {
        e->loops++;
        u64 tw = svcGetSystemTick();
        Result wr = svcWaitSynchronization(e->semFree, 50 * 1000 * 1000LL);
        e->slotWaitTicks += svcGetSystemTick() - tw;
        if(wr != 0)
            continue; // timeout: re-check run

        FrameSlot *slot = &e->slots[slotIdx];
        bool produced = false;
        u32 pairBit = 0;

        while(e->run && !produced)
        {
            u8 screens = streamScreens & e->screenMask;
            if(screens == 0)
            {
                svcSleepThread(10 * 1000 * 1000LL); // none of our screens is selected
                continue;
            }

            bool split = splitTop; // may change while we run: one value per frame
            u64 t0 = svcGetSystemTick();
            if(!hwEnter()) // about to sleep
            {
                svcSleepThread(10 * 1000 * 1000LL);
                continue;
            }
            int u = pickUnit(screens, split, t0, me);
            if(u < 0)
            {
                hwLeave();
                svcSleepThread(1 * 1000 * 1000LL); // nothing new yet
                continue;
            }

            int s = u == 0 ? 0 : 1; // screen
            ScreenState *st = &screenState[u];
            JpegEncoder *enc = &encs[s];
            bool top;
            u32 col0, cols;
            unitGeometry((u32)u, split, &top, &col0, &cols);
            bool paired = split && u != 0 && topPair.buf != NULL;
            Capture c;
            memset(&c, 0, sizeof(c));
            if(paired)
            {
                // This part of the shared capture
                c = topPair.cap;
                c.dst = topPair.buf + col0 * c.ci.stride;
                c.ci.columns = cols;
                if(topPair.capturer != me) // our core may still cache lines of the image before
                    flushOwnCache();
            }
            else if(!captureStart(top, col0, cols, e->capture[0], &c))
            {
                hwLeave();
                releaseScreen((u32)u);
                svcSleepThread(5 * 1000 * 1000LL);
                continue;
            }
            if(!paired)
            {
                __atomic_store_n(&st->lastImage, c.image, __ATOMIC_RELAXED);
                rateFrameTaken((u32)u, t0);
                captureFinish(&c);
                st->lastPa = c.pa - col0 * c.ci.stride; // the framebuffer, not the part's first column
            }
            hwLeave(); // from here on only our own memory
            CaptureInfo ci = c.ci;
            u8 *img = c.dst;
            u32 sampleBefore = st->lastSample;
            if(!legacyPipeline)
                st->lastSample = sampleHash(img, ci.stride * ci.columns); // also warms the cache
            u64 t1 = svcGetSystemTick();
            if(team.codec[s] != NULL)
            {
                produced = codecFrame(e, slot, (u32)u, &c, t0, t1, st->lastSample == sampleBefore);
                continue;
            }

            u32 h = 0;
            u64 th = t1;
            u32 numMcus = MCUS_X * (ci.columns / 16), nChanged = 0;
            bool delta = false, key = false, hashedWhileEncoding = false, still = false;
            if(deltaFrames && !enc->reference)
            {
                key = st->numMcus != numMcus || st->format != ci.format || st->keyGen != keyGeneration ||
                      t1 - st->lastKey >= KEYFRAME_TICKS;
                // A screen that changed almost entirely last time (a game in motion) most likely
                // did again: encode a full frame right away and get the block hashes from the
                // color conversion, instead of a separate pass over the image
                hashedWhileEncoding = key || st->predictFull;
            }
            if(deltaFrames && !enc->reference && !hashedWhileEncoding)
            {
                // Changed-blocks frame unless most blocks changed
                jpegMcuHashes(img, ci.format, ci.stride, SCREEN_HEIGHT, ci.columns, e->mcuHash);
                th = svcGetSystemTick();
                {
                    for(u32 i = 0; i < numMcus; i++)
                        if(e->mcuHash[i] != st->mcuHash[i])
                            e->mcuList[nChanged++] = (u16)i;
                    // Still for 500 ms: a full frame at the set quality, once (keep-alive
                    // mode; else every 500 ms)
                    still = nChanged == 0 && t1 - st->lastProduced >= REFRESH_TICKS;
                    if(still && keepAlive)
                    {
                        st->lastVerified = t1;
                        still = st->stillQuality != maxQuality[s];
                    }
                    if(nChanged == 0 && !still)
                    {
                        budgetFrame((u32)u, BUDGET_DELTA, 0, 85, 0);
                        st->predictFull = false;
                        streamerDiag.framesSkipped++;
                        if(paired && partUnchanged((u32)u))
                            goto emptyPart;
                        releaseScreen((u32)u);
                        svcSleepThread((paired ? 1 : 2) * 1000 * 1000LL); // unchanged
                        continue;
                    }
                    delta = nChanged != 0 && nChanged * 10 <= numMcus * 4; // else a full frame is as good (blocks: 4:4:4)
                    st->predictFull = !delta && !still;
                }
            }
            else if(enc->reference) // legacy: sampled hash before encoding
            {
                h = frameHash(img, ci.stride * ci.columns);
                th = svcGetSystemTick();
                if(h == st->lastHash && t1 - st->lastProduced < REFRESH_TICKS)
                {
                    streamerDiag.framesSkipped++;
                    releaseScreen((u32)u);
                    svcSleepThread(2 * 1000 * 1000LL); // unchanged: poll again soon
                    continue;
                }
            }

            // A single full frame of a screen sent as block updates (first frame, every few
            // seconds) is not motion: full quality, the credit pays for it
            bool budgeted = autoQuality == 2 && deltaFrames && !enc->reference &&
                            !(key && !st->predictFull);
            u32 mcusEncoded = delta ? nChanged : numMcus;
            int q = still && keepAlive ? maxQuality[s] :
                    budgeted ? budgetQuality((u32)u, split, c.image, delta, mcusEncoded) :
                    autoQuality == 2 ? maxQuality[s] : streamQuality[s];
            int cq = chromaQualityMax != 0 && chromaQualityMax < q ? chromaQualityMax : q;
            if(q != encQuality[s] || cq != encChroma[s])
            {
                jpegInitChroma(enc, q, cq);
                encQuality[s] = q;
                encChroma[s] = cq;
            }

            // A changed-blocks frame starts with the bitmap of its blocks
            u32 bitmapSize = delta ? (numMcus + 7) / 8 : 0;
            if(delta)
            {
                memset(slot->data, 0, bitmapSize);
                for(u32 i = 0; i < nChanged; i++)
                    slot->data[e->mcuList[i] >> 3] |= (u8)(1 << (e->mcuList[i] & 7));
            }

            u32 fullHash = 0;
            size_t size = jpegEncode(enc, slot->data + bitmapSize, SLOT_DATA_CAP - bitmapSize, img, ci.format,
                                     ci.stride, SCREEN_HEIGHT, ci.columns, &fullHash,
                                     delta ? e->mcuList : NULL, nChanged,
                                     hashedWhileEncoding ? e->mcuHash : NULL);
            u64 t2 = svcGetSystemTick();
            if(size == 0)
            {
                if(paired) // to be encoded again
                    __atomic_fetch_or(&topPair.todo, 1u << u, __ATOMIC_RELEASE);
                releaseScreen((u32)u);
                if(still && keepAlive)
                {
                    st->stillQuality = (u8)q; // does not fit: keep what the client has
                    continue; // (split mode: the same part again, now unchanged)
                }
                // Did not fit: lower the quality and retry
                if(budgeted)
                {
                    budgetFrame((u32)u, delta, mcusEncoded, q, SLOT_DATA_CAP * 2);
                    __atomic_store_n(&budget.topQ, 0, __ATOMIC_RELAXED);
                }
                else if(autoQuality == 2)
                    st->predictFull = true; // single full frame: the budget decides after all
                streamQuality[s] = (u8)(q > 15 ? q - 10 : 5);
                continue;
            }
            size += bitmapSize;

            if(deltaFrames && !enc->reference)
            {
                if(hashedWhileEncoding && !key)
                {
                    // Was the prediction right? Drop an unchanged frame; go back to block
                    // updates once the screen calms down.
                    for(u32 i = 0; i < numMcus; i++)
                        nChanged += e->mcuHash[i] != st->mcuHash[i];
                    if(nChanged == 0 && (keepAlive || t1 - st->lastProduced < REFRESH_TICKS))
                    {
                        // Without this, a still screen of an app that keeps flipping was
                        // encoded in full and dropped again at every flip
                        st->predictFull = false;
                        budgetFrame((u32)u, BUDGET_FULL, 0, 85, 0);
                        streamerDiag.framesSkipped++;
                        if(paired && partUnchanged((u32)u))
                            goto emptyPart;
                        releaseScreen((u32)u);
                        svcSleepThread((paired ? 1 : 2) * 1000 * 1000LL);
                        continue;
                    }
                    st->predictFull = nChanged * 10 > numMcus * 4;
                }
                // The client's image is now this frame
                memcpy(st->mcuHash, e->mcuHash, numMcus * sizeof(u32));
                st->numMcus = numMcus;
                st->format = ci.format;
                st->stillQuality = delta ? 0 : (u8)q;
                if(!delta)
                {
                    st->keyGen = keyGeneration;
                    st->lastKey = t1;
                }
            }
            else if(!enc->reference)
            {
                // The fast pipeline hashes every pixel while encoding: drop frames identical
                // to the last one produced (e.g. a flip to an unchanged image)
                h = fullHash;
                if(h == st->lastHash && t1 - st->lastProduced < REFRESH_TICKS)
                {
                    streamerDiag.framesSkipped++;
                    if(paired)
                        partUnchanged((u32)u);
                    releaseScreen((u32)u);
                    svcSleepThread(2 * 1000 * 1000LL);
                    continue;
                }
            }

            budgetFrame((u32)u, delta, mcusEncoded, q, (u32)size);
            st->lastHash = h;
            st->lastProduced = t1;
            st->settleAt = st->inPlace ? t1 + SYSCLOCK_ARM11 / 125 : 0; // 8 ms
            st->inPlace = false;
            st->producer = me;
            __atomic_add_fetch(&st->unsent, 1, __ATOMIC_RELEASE);
            releaseScreen((u32)u);

            if(enc->clock != NULL)
            {
                e->captureTicks += t1 - t0;
                e->hashTicks += th - t1;
                e->encodeTicks += t2 - th;
                e->profFrames++;
                JpegProfile *a = &encs[0].profile, *b = &encs[1].profile;
                e->prof = (JpegProfile){ a->convert + b->convert, a->dct + b->dct, a->quant + b->quant,
                                         a->entropy + b->entropy, a->frames + b->frames, a->blocks + b->blocks };
            }

            slot->complete = false;
            if(paired)
            {
                bool otherChanged;
                slot->complete = pairDecide((u32)u, true, &otherChanged) && !otherChanged && completeInfo;
            }
            if(false)
            {
            emptyPart: // unchanged, but the other part of this image was sent: complete it
                size = (numMcus + 7) / 8;
                memset(slot->data, 0, size);
                slot->complete = false;
                delta = true;
                q = streamQuality[s];
                t2 = th;
                st->producer = me;
                __atomic_add_fetch(&st->unsent, 1, __ATOMIC_RELEASE);
                releaseScreen((u32)u);
            }
            pairBit = paired ? (u32)u : 0;

            slot->size = (u32)size;
            slot->screen = top ? 1 : 0;
            slot->unit = (u8)u;
            slot->part = top && cols != TOP_WIDTH;
            slot->partRow = (u8)(col0 / 16);
            slot->partRows = (u8)(cols / 16);
            slot->seq = c.seq;
            slot->shownMs = c.shownMs;
            slot->quality = (u8)q;
            slot->captureUs = paired ? topPair.captureUs : ticksToUs(t1 - t0);
            slot->order = __atomic_fetch_add(&slotOrder, 1, __ATOMIC_ACQ_REL);
            slot->encodeUs = ticksToUs(t2 - th);
            slot->delta = delta;
            slot->codec = 0;
            streamerDiag.lastCaptureUs = slot->captureUs;
            streamerDiag.lastEncodeUs = slot->encodeUs;
            streamerDiag.framesEncoded++;
            e->framesEncoded++;
            produced = true;
        }

        s32 count;
        if(produced)
        {
            svcReleaseSemaphore(&count, e->semFull, 1);
            if(pairBit != 0) // only now may the next image be captured: see the order in pumpFrames
                pairFinish(pairBit);
            slotIdx = (slotIdx + 1) % NUM_SLOTS;
        }
        else
            svcReleaseSemaphore(&count, e->semFree, 1); // stopping: give the slot back
    }

    svcExitThread();
}

static bool startEncoderThread(u32 i, s32 core, u8 screenMask, s32 prio)
{
    Encoder *e = &encoders[i];
    if(e->buf == NULL)
        return false;
    if(R_FAILED(svcCreateSemaphore(&e->semFree, NUM_SLOTS, NUM_SLOTS)))
        return false;
    if(R_FAILED(svcCreateSemaphore(&e->semFull, 0, NUM_SLOTS)))
    {
        svcCloseHandle(e->semFree);
        e->semFree = 0;
        return false;
    }

    e->run = true;
    e->screenMask = screenMask;
    e->sendIdx = 0;
    e->framesEncoded = 0;
    e->loops = 0;
    memset(&e->prof, 0, sizeof(e->prof));
    e->captureTicks = e->hashTicks = e->encodeTicks = 0;
    e->profFrames = 0;
    e->slotWaitTicks = 0;
    if(R_FAILED(svcCreateThread(&e->thread, encoderMain, (u32)e,
                                (u32 *)(encoderStacks[i] + sizeof(encoderStacks[i])), prio, core)))
    {
        e->run = false;
        svcCloseHandle(e->semFree);
        svcCloseHandle(e->semFull);
        e->semFree = e->semFull = e->thread = 0;
        return false;
    }

    e->core = core;
    logPrintf("encoder %lu on core %ld (screens %u)", (unsigned long)i, (long)core, (unsigned)screenMask);
    return true;
}

static void stopEncoderThread(u32 i)
{
    Encoder *e = &encoders[i];
    if(e->thread == 0)
        return;
    e->run = false;
    svcWaitSynchronization(e->thread, -1LL);
    svcCloseHandle(e->thread);
    svcCloseHandle(e->semFree);
    svcCloseHandle(e->semFull);
    e->thread = e->semFree = e->semFull = 0;
}

// Encoder 0: New 3DS core 3 (a system core) if possible, else the process
// default (core 1, the RSF's ideal processor). firstCore indexes
// encoderCores; the watchdog in pumpFrames moves on to the next one if a
// core accepts the thread but never runs it.
static const s32 encoderCores[] = { 3, -2 };
#define NUM_ENCODER_CORES (sizeof(encoderCores) / sizeof(encoderCores[0]))
static u32 encoderCoreIdx;
static u32 numEncoders; // running
static u32 lastNumEncoders; // of the last stream, for the info command
static bool dualPlanned;    // dual mode wanted and possible (encoder 0 on core 3): checkCore2 re-plans

// Flip monitor: counts the buffer flips of each screen (= frames the app
// displays, for a double-buffered app) while streaming, for the info
// command. Polls every 1 ms on core 1 at a high priority (a few register
// reads per wakeup), so no flip is missed even while core 1 is busy.
static vu32 flipCount[2]; // index 1 top, 0 bottom; totals since boot
// Wakeup intervals of the monitor (asks for 1 ms): how much core 1 is taken
// by threads of higher priority (e.g. an old-3DS game's threads on core 1)
static u64 monIntervalSum, monIntervalMax;
static u32 monWakes;
// Wi-Fi SDIO controller (TMIO-style, 16-bit registers at PA 0x10122000),
// sampled by the flip monitor: clock divider, bus width and FIFO mode that
// nwm actually uses. Read-only; never touches the data FIFOs (0x30, 0x10C).
#define WIFI_REG16(off)         (*(vu16 *)PA_PTR(0x10122000 + (off)))
static u32 wifiSamples, wifiClkOn, wifiBus1, wifiData32;
static u16 wifiClk, wifiOpt, wifiBlkLen, wifiDataCtl, wifiCtl32, wifiBlkLen32, wifiClkOr, wifiClkAnd = 0xFFFF;

static void sampleWifiController(void)
{
    u16 clk = WIFI_REG16(0x24), opt = WIFI_REG16(0x28), dataCtl = WIFI_REG16(0xD8);
    wifiSamples++;
    if(dataCtl & 2)
        wifiData32++;
    if(!(clk & 0x100)) // SD clock stopped (idle): the rest is not interesting
        return;
    wifiClkOn++;
    if(opt & 0x8000)
        wifiBus1++;
    wifiClkOr |= clk;
    wifiClkAnd &= clk;
    wifiClk = clk;
    wifiOpt = opt;
    wifiDataCtl = dataCtl;
    wifiBlkLen = WIFI_REG16(0x26);
    wifiCtl32 = WIFI_REG16(0x100);
    wifiBlkLen32 = WIFI_REG16(0x104);
}

// ----------------------------------------------------------------------
// Sound: the DSP firmware leaves its final mix in the memory it shares with
// the application, two buffers used in turn. When the application submits
// frame n (a counter in buffer n & 1), that buffer still holds the last
// finished mix, for at least one more DSP frame (4.9 ms). The flip monitor
// polls the counters every ms; the session thread sends.

#define DSP_BUF(i)          ((vu32 *)PA_PTR(0x1FF50000 + (i) * 0x20000))
#define DSP_COUNTER(i)      (*(vu16 *)PA_PTR(0x1FF57FFE + (i) * 0x20000))
#define DSP_FINAL_MIX       (0xA80 / 4)
#define DSP_SAMPLES         160
// DSP configuration, written by the application: +0 u32 fields that changed (the DSP
// clears it), +0x16 u16 output mode: 0 mono, 1 stereo, 2 surround
#define DSP_CHANGED_HI(i)   (*(vu16 *)PA_PTR(0x1FF52862 + (i) * 0x20000))
#define DSP_OUTPUT_MODE(i)  (*(vu16 *)PA_PTR(0x1FF52876 + (i) * 0x20000))
#define DSP_HEADPHONES(i)   (*(vu16 *)PA_PTR(0x1FF5287A + (i) * 0x20000))
#define DSP_CHANGED_OUTPUT  (1 << 10) // bit 26
#define AUDIO_RING          64 // DSP frames, 313 ms
#define AUDIO_BATCH         4  // DSP frames per message
static u32 audioRing[AUDIO_RING][DSP_SAMPLES]; // left | right << 16
static u16 audioRingFrame[AUDIO_RING];
static u32 audioWrite, audioRead; // free running
static vu8 audioMode;
static u16 audioCounter[2], audioFrame;
static vu32 audioFrames, audioMissed, audioTorn, audioDropped;

// The surround mode shifts the phases for the console's own speakers; anywhere else
// that sounds hollow. So surround becomes stereo while the sound is streamed: the
// mode is only written when it changes, usually to just one of the buffers.
static bool audioForced[2];
static vu32 audioForceCount;

static void audioForceStereo(u32 i)
{
    if(DSP_OUTPUT_MODE(i) != 2)
        return;
    DSP_OUTPUT_MODE(i) = 1;
    DSP_CHANGED_HI(i) |= DSP_CHANGED_OUTPUT;
    audioForced[i] = true;
    audioForceCount++;
}

static void audioRestoreOutput(void)
{
    for(u32 i = 0; i < 2; i++)
    {
        if(audioForced[i] && DSP_OUTPUT_MODE(i) == 1)
        {
            DSP_OUTPUT_MODE(i) = 2;
            DSP_CHANGED_HI(i) |= DSP_CHANGED_OUTPUT;
        }
        audioForced[i] = false;
    }
}

static void audioPoll(void)
{
    // Which buffer was submitted? At most one per DSP frame, if we are in time
    for(u32 i = 0; i < 2; i++)
    {
        u16 n = DSP_COUNTER(i);
        if(n == audioCounter[i])
            continue;
        u16 step = (u16)(n - audioCounter[i]);
        audioCounter[i] = n;
        audioFrame++;
        if(step >= 64)
            audioForced[i] = false; // another application, with its own mode
        audioForceStereo(i);
        if(step > 2 && step < 64) // each buffer's counter goes up by 2
        {
            audioMissed += step / 2 - 1;
            audioFrame = (u16)(audioFrame + step / 2 - 1);
        }
        u32 w = audioWrite;
        if(w - __atomic_load_n(&audioRead, __ATOMIC_ACQUIRE) >= AUDIO_RING)
        {
            audioDropped++; // the link is stuck
            continue;
        }
        u32 *dst = audioRing[w % AUDIO_RING];
        vu32 *src = DSP_BUF(i) + DSP_FINAL_MIX;
        for(u32 k = 0; k < DSP_SAMPLES; k++)
            dst[k] = src[k];
        if(DSP_COUNTER(i ^ 1) != audioCounter[i ^ 1]) // submitted meanwhile: may be overwritten
            audioTorn++;
        audioRingFrame[w % AUDIO_RING] = audioFrame;
        audioFrames++;
        __atomic_store_n(&audioWrite, w + 1, __ATOMIC_RELEASE);
    }
}

static volatile bool flipMonitorRun;
static Handle flipMonitorThread;
static u8 CTR_ALIGN(8) flipMonitorStack[0x400];

static void flipMonitorMain(void *arg)
{
    (void)arg;
    u64 prev = svcGetSystemTick();
    bool audioOn = false;
    while(flipMonitorRun)
    {
        u64 now = svcGetSystemTick();
        monIntervalSum += now - prev;
        if(now - prev > monIntervalMax)
            monIntervalMax = now - prev;
        monWakes++;
        prev = now;
        if(!hwEnter())
        {
            svcSleepThread(10 * 1000 * 1000LL);
            continue;
        }
        u8 audio = audioMode;
        if(audio != 0)
            audioPoll();
        else if(audioOn)
            audioRestoreOutput();
        audioOn = audio != 0;
        sampleWifiController();
        for(u32 s = 0; s < 2; s++)
        {
            u32 pa = displayedFbPa(s == 1);
            u64 f = flipState[s]; // only written here while streaming
            if(pa != (u32)(f >> 32))
            {
                __atomic_store_n(&flipTick[s], now, __ATOMIC_RELAXED);
                __atomic_store_n(&flipState[s], (u64)pa << 32 | (u32)((u32)f + 1), __ATOMIC_RELEASE);
                flipCount[s]++;
            }
        }
        hwLeave();
        svcSleepThread(1 * 1000 * 1000LL);
    }
    if(hwEnter()) // else pauseHardware did it
    {
        audioRestoreOutput();
        hwLeave();
    }
    svcExitThread();
}

static void startFlipMonitor(s32 prio)
{
    if(flipMonitorThread != 0)
        return;
    flipMonitorRun = true;
    monIntervalSum = monIntervalMax = 0;
    monWakes = 0;
    wifiSamples = wifiClkOn = wifiBus1 = wifiData32 = 0;
    wifiClkOr = 0;
    wifiClkAnd = 0xFFFF;
    if(R_FAILED(svcCreateThread(&flipMonitorThread, flipMonitorMain, 0,
                                (u32 *)(flipMonitorStack + sizeof(flipMonitorStack)), prio, 1)))
        flipMonitorThread = 0;
}

static void stopFlipMonitor(void)
{
    if(flipMonitorThread == 0)
        return;
    flipMonitorRun = false;
    svcWaitSynchronization(flipMonitorThread, -1LL);
    svcCloseHandle(flipMonitorThread);
    flipMonitorThread = 0;
}

static void stopEncoders(void)
{
    stopFlipMonitor();
    // Both threads first: encoder 1 also reads encoder 0's buffers (topPair.buf)
    for(u32 i = 0; i < NUM_ENCODERS; i++)
        encoders[i].run = false;
    for(u32 i = 0; i < NUM_ENCODERS; i++)
        stopEncoderThread(i);
    stopTeam();
    topPair.buf = NULL;
    for(u32 i = 0; i < NUM_ENCODERS; i++)
        freeEncoderBuffers(i);
    numEncoders = 0;
}

static bool startEncoders(u32 firstCore, bool allowDual)
{
    stopEncoders();

    s32 prio = 60;
    svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
    prio = prio < 63 ? prio + 1 : 63; // the sender (us) must win on a shared core

    // Dual mode: both screens (encoder 1: the bottom screen, and in split mode
    // half of the top one), or the top screen alone in split mode (encoder 1
    // only on core 2: on core 1 it would compete with the network stack)
    bool both = (streamScreens & 3) == 3;
    bool topSplit = (streamScreens & 3) == 1 && splitAllowed && !legacyPipeline;
    // Other codecs split every image between the cores instead: one encoder, with helpers
    bool coded = deltaFrames && !legacyPipeline && (((streamScreens & 1) && screenCodec[1]) || ((streamScreens & 2) && screenCodec[0]));
    if(coded && !startTeam(allowDual && isNew3DS))
    {
        logPrintf("codecs: no memory, using JPEG");
        coded = false;
    }
    bool dual = allowDual && isNew3DS && (both || topSplit) && !coded;
    if(!isNew3DS && firstCore < NUM_ENCODER_CORES - 1)
        firstCore = NUM_ENCODER_CORES - 1;

    memset(screenState, 0, sizeof(screenState));
    splitTop = false;
    dualPlanned = false;
    Result res = allocEncoderBuffers(0, dual && splitAllowed && !legacyPipeline);
    memset(&topPair, 0, sizeof(topPair));
    if(encoders[0].numCapture == 2)
        topPair.buf = encoders[0].capture[1];
    if(R_FAILED(res))
    {
        logPrintf("encoder buffers: allocation failed: %08lX", (unsigned long)res);
        return false;
    }

    u32 i;
    for(i = firstCore; i < NUM_ENCODER_CORES; i++)
        if(startEncoderThread(0, encoderCores[i], 3, prio))
            break;
    if(i == NUM_ENCODER_CORES)
    {
        logPrintf("encoder thread: creation failed");
        return false;
    }
    encoderCoreIdx = i;
    streamerDiag.encoderCore = encoderCores[i];
    numEncoders = 1;
    if(coded)
        dualPlanned = allowDual && isNew3DS;

    // Dual mode only pays off if encoder 0 got core 3: encoder 1 takes core 2
    // if nothing else uses it, else core 1
    if(dual && encoderCores[i] == 3)
    {
        dualPlanned = true;
        res = allocEncoderBuffers(1, false);
        bool useCore2 = false;
        if(R_SUCCEEDED(res) && core2Mode && !core2Broken)
        {
            scanCore2(true);
            useCore2 = core2Free;
        }
        lastCore2Check = svcGetSystemTick();
        // Split mode only with core 2: on core 1 the encoder competes with the network stack
        bool split = useCore2 && splitAllowed && !legacyPipeline;
        if(R_SUCCEEDED(res) && useCore2 && !startEncoderThread(1, 2, !both ? 1 : (split ? 3 : 2), prio))
        {
            logPrintf("encoder 1: core 2 refused, using core 1");
            core2Broken = true;
        }
        else if(R_SUCCEEDED(res) && useCore2)
            splitTop = split;
        if(R_SUCCEEDED(res) && (encoders[1].thread != 0 || (both && startEncoderThread(1, 1, 2, prio))))
            numEncoders = 2;
        else if(!both)
            freeEncoderBuffers(1); // top screen alone, core 2 busy: one encoder
        else
        {
            logPrintf("dual mode unavailable (alloc %08lX), alternating", (unsigned long)res);
            freeEncoderBuffers(1);
        }
    }
    lastNumEncoders = numEncoders;
    startFlipMonitor(prio > 2 ? prio - 2 : 0); // above the sender
    return true;
}

// ----------------------------------------------------------------------
// Sleep (lid) handling: the console drops Wi-Fi while asleep, which kills
// every socket. NS broadcasts 0x214 when the lid closes and 0x213 when it
// opens; on wake-up the session ends and the listening socket is re-created.
//
// Before that, ptm asks every subscriber of 0x101 whether the system may sleep
// and waits for the answers. We stop using the hardware first, then agree. The
// system is allowed to run us until the very end (RunnableOnSleep), else we
// could not answer. 0x102: somebody refused (e.g. music with headphones),
// 0x106: awake again.

static volatile bool stopRequested; // pm asked this process to end (0x100)

static bool serverOff(void)
{
    return stopRequested;
}

static vu32 wakeGeneration;   // incremented when the lid opens after being closed
static volatile bool lidClosed;

static void applyCpuBoost(void);

static void pauseHardware(void)
{
    __atomic_store_n(&hwPaused, true, __ATOMIC_SEQ_CST);
    u32 ms = 0;
    while(__atomic_load_n(&hwUsers, __ATOMIC_SEQ_CST) != 0 && ms < 500) // a capture takes 100 ms at most
    {
        svcSleepThread(1 * 1000 * 1000LL);
        ms++;
    }
    audioRestoreOutput();
    applyCpuBoost();
    remoteInputSetSleeping(true);
    logPrintf("sleep: hardware released after %lu ms%s", (unsigned long)ms, ms < 500 ? "" : " (TIMEOUT)");
}

static void resumeHardware(void)
{
    __atomic_store_n(&hwPaused, false, __ATOMIC_SEQ_CST);
    applyCpuBoost();
    remoteInputSetSleeping(false);
}

// ptm:sysm accepts few sessions: only open it when needed
static bool answerSleepRequest(void)
{
    for(u32 i = 0; i < 50; i++)
    {
        if(R_SUCCEEDED(ptmSysmInit()))
        {
            Result res = PTMSYSM_ReplyToSleepQuery(false);
            ptmSysmExit();
            logPrintf("sleep: agreed, %08lX", (unsigned long)res);
            return true;
        }
        svcSleepThread(20 * 1000 * 1000LL);
    }
    logPrintf("sleep: ptm:sysm is not available");
    return false;
}

// ----------------------------------------------------------------------
// Session (one TCP control connection)

typedef struct Session {
    int ctrl;
    struct sockaddr_in peer;
    bool streaming;
    bool useUdp;
    int udp;
    struct sockaddr_in udpDest;
    u32 nextEncoder;  // fairness between the encoders
    u32 frameNo;      // next frame number (in sending order)
    u32 lastAck;      // UDP: last frame acked + 1
    u32 lastSent;     // UDP: last frame sent + 1
    u64 encoderStartTick;
    u64 lastSendTick; // keep-alive messages
    bool reportRemoteInput; // 0x37
    RemoteInputStatus remoteInputReported;
} Session;

static u32 sndbufSetting; // bytes, 0 = system default
// TCP send buffer of the listening socket, inherited by the accepted
// connection. socket only resizes it on a socket that is neither listening
// nor connected, so 0x24 takes effect from the next connection on (the
// listening socket is re-created when the session ends).
//
// 16 KB (12 packets), measured on the PC side: with more in flight the
// console's own Wi-Fi queue overflows. 64 KB: 5-6 packets lost per second,
// each holds everything after it back for 30-50 ms, sometimes for 510 ms (TCP
// timeout); 24 KB: 3-5, 20 KB: 2-4, 16 KB: 0.2-0.7 at the same speed; 12 and
// 8 KB are slower. (>= 96 KB is refused.)
static u32 listenSndbuf = 16 * 1024;
static volatile bool listenerStale;
static s32 listenSndbufRes = 1; // 1 = not set

// New 3DS CPU boost while streaming: 804 MHz + L2 cache, locked (Luma's
// KernelSetState(10) extension: bit2 locks the faster setting against later
// requests, e.g. by the system for the HOME menu; bit3 unlocks).
static bool boostActive;
static u32 boostPrevMask;
static Result boostRes, boostLockRes;

static bool boostWanted;
static u32 clockFront;         // the last restoreClock: program in front (NS_APPID)
static s32 clockRestored = -1; // and the clock it got, -1: unknown, the one from before the boost
static LightLock boostLock = 1; // unlocked. Session and notification threads

static void applyCpuBoost(void)
{
    LightLock_Lock(&boostLock);
    bool on = boostWanted && !hwPaused;
    if(isNew3DS && on != boostActive)
    {
        if(on)
        {
            s64 clk = 268, l2 = 0;
            svcGetSystemInfo(&clk, 0x10001, 0);
            svcGetSystemInfo(&l2, 0x10001, 2);
            boostPrevMask = (clk != 268 ? 1u : 0u) | (l2 ? 2u : 0u);
            boostRes = svcKernelSetState(10, 3);
            boostLockRes = svcKernelSetState(10, 4);
            logPrintf("cpu boost: set %08lX lock %08lX (was mask %lu)", (unsigned long)boostRes,
                      (unsigned long)boostLockRes, (unsigned long)boostPrevMask);
        }
        else
        {
            svcKernelSetState(10, 8);
            svcKernelSetState(10, boostPrevMask);
        }
        boostActive = on;
    }
    LightLock_Unlock(&boostLock);
}

// The program in front: an NS_APPID, or 0 if unknown. Asked directly, since
// aptInit would register us as an applet. The lock is the one all APT users share.
static u32 frontAppId(void)
{
    Handle apt, lock = 0;
    if(R_FAILED(srvGetServiceHandle(&apt, "APT:U")))
        return 0;
    u32 id = 0;
    u32 *cmdbuf = getThreadCommandBuffer();
    cmdbuf[0] = IPC_MakeHeader(0x1, 1, 0); // GetLockHandle
    cmdbuf[1] = 0;
    if(R_SUCCEEDED(svcSendSyncRequest(apt)) && R_SUCCEEDED((Result)cmdbuf[1]))
        lock = cmdbuf[5];
    if(lock != 0 && svcWaitSynchronization(lock, 500 * 1000 * 1000LL) == 0)
    {
        cmdbuf[0] = IPC_MakeHeader(0x5, 1, 0); // GetAppletManInfo
        cmdbuf[1] = (u32)APTPOS_NONE;
        if(R_SUCCEEDED(svcSendSyncRequest(apt)) && R_SUCCEEDED((Result)cmdbuf[1]))
            id = cmdbuf[5];
        svcReleaseMutex(lock);
    }
    if(lock != 0)
        svcCloseHandle(lock);
    svcCloseHandle(apt);
    return id;
}

#define LUMA_NEWCPU 4 // position in Luma's options with several choices

// The clock and L2 cache (as for KernelSetState(10)) that the application
// asks for in its extended header, or -1 if unknown
static s32 applicationClock(void)
{
    s32 n = 0, mask = -1;
    u32 pids[64];
    s64 tid = 0;
    if(R_FAILED(svcGetProcessList(&n, pids, 64)))
        return -1;
    for(s32 i = 0; i < n; i++)
    {
        Handle ph;
        s64 id = 0;
        if(R_FAILED(svcOpenProcess(&ph, pids[i])))
            continue;
        if(svcWaitSynchronization(ph, 0) != 0) // not exited
            svcGetProcessInfo(&id, ph, 0x10001);
        svcCloseHandle(ph);
        if((u32)(id >> 32) == 0x00040000)
            tid = id;
    }
    if(tid == 0 || R_FAILED(pmAppInit()))
        return -1;
    static const FS_MediaType media[] = { MEDIATYPE_SD, MEDIATYPE_GAME_CARD, MEDIATYPE_NAND };
    for(u32 i = 0; i < 3 && mask < 0; i++)
    {
        const FS_ProgramInfo info = { .programId = (u64)tid, .mediaType = media[i] };
        ExHeader_Arm11CoreInfo core;
        ExHeader_SystemInfoFlags flags;
        if(R_SUCCEEDED(PMAPP_GetTitleExheaderFlags(&core, &flags, &info)))
            mask = (core.use_cpu_clockrate_804MHz ? 1 : 0) | (core.enable_l2c ? 2 : 0);
    }
    pmAppExit();
    // Luma's option "New 3DS CPU" adds clock and/or L2 cache for all applications
    s64 lumaOptions = 0;
    if(mask >= 0 && svcGetSystemInfo(&lumaOptions, 0x10000, 4) == 0)
        mask |= (s32)(lumaOptions >> (2 * LUMA_NEWCPU)) & 3;
    return mask;
}

// After the boost: the system sets the clock whenever another program comes to
// the front (old games 268 MHz, the HOME menu 804 MHz with L2 cache), but our
// lock hid that. The value from before the boost is only right if the same
// program is still in front.
static void restoreClock(void)
{
    for(u32 i = 0; i < 3; i++)
    {
        u32 front = frontAppId();
        // Library applets (0x4xx: keyboard, error message...) belong to the application
        s32 mask = front == 0 ? -1 : front == APPID_APPLICATION || front >= 0x400 ? applicationClock() : 3;
        clockFront = front;
        clockRestored = mask;
        if(mask < 0)
            return;
        svcKernelSetState(10, (u32)mask);
        if(frontAppId() == front)
            return; // later changes are the system's again
    }
}

static void cpuBoost(bool on)
{
    bool restore = !on && boostWanted && isNew3DS;
    boostWanted = on;
    applyCpuBoost();
    if(restore && !hwPaused && !serverOff()) // pm waits for us when the server is stopped: no questions to it
        restoreClock();
}

static bool sendAll(int fd, const void *buf, u32 len)
{
    const u8 *p = (const u8 *)buf;
    static u8 msg[WEB_HEADER_MAX + 2048]; // only used by the session's thread
    if(fd == webSocketFd)
    {
        u32 n = webHeader(msg, len);
        if(len <= sizeof(msg) - WEB_HEADER_MAX) // in one packet
        {
            memcpy(msg + n, buf, len);
            p = msg;
            len += n;
        }
        else if(socSend(fd, msg, n, 0) != (ssize_t)n)
            return false;
    }
    while(len > 0)
    {
        ssize_t r = socSend(fd, p, len, 0);
        if(r <= 0)
            return false;
        p += r;
        len -= (u32)r;
    }
    return true;
}

static bool recvAll(int fd, void *buf, u32 len)
{
    u8 *p = (u8 *)buf;
    while(fd == webSocketFd && len > 0)
    {
        s32 n = webRecv(fd, p, len);
        if(n < 0)
            return false;
        p += n;
        len -= (u32)n;
    }
    while(len > 0)
    {
        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        if(socPoll(&pfd, 1, 2000) <= 0)
            return false;
        ssize_t r = socRecv(fd, p, len, 0);
        if(r <= 0)
            return false;
        p += r;
        len -= (u32)r;
    }
    return true;
}

static void applySndbuf(int fd)
{
    if(fd >= 0 && sndbufSetting != 0)
        socSetsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbufSetting, sizeof(sndbufSetting));
}

static int getIntOpt(int fd, int level, int opt)
{
    int v = -1;
    socklen_t len = sizeof(v);
    if(fd < 0 || socGetsockopt(fd, level, opt, &v, &len) != 0)
        return -1;
    return v;
}

static void putHeader(u8 *h, u8 type, const FrameSlot *s, u16 idx, u16 count)
{
    h[0] = 0x13; h[1] = type; h[2] = (u8)(s->screen | (s->part ? 2 : 0) | (s->complete ? 4 : 0)); h[3] = s->quality;
    memcpy(h + 4, &s->frameNo, 4);
    memcpy(h + 8, &idx, 2);
    memcpy(h + 10, &count, 2);
    memcpy(h + 12, &s->size, 4);
    u32 capture = s->captureUs;
    if(completeInfo)
        capture = (capture > 0xFFFF ? 0xFFFF : capture) | (u32)s->shownMs << 16;
    memcpy(h + 16, &capture, 4);
    memcpy(h + 20, &s->encodeUs, 4);
}

static bool udpSendRetry(int fd, const void *buf, u32 len, const struct sockaddr_in *dst, u32 *retries)
{
    for(u32 attempt = 0; attempt < 100; attempt++)
    {
        if(socSendto(fd, buf, len, 0, (const struct sockaddr *)dst, sizeof(*dst)) == (ssize_t)len)
            return true;
        if(retries != NULL)
            (*retries)++;
        svcSleepThread(200 * 1000); // transmit queue full: back off briefly
    }
    return false;
}

// TCP frame sending (0x2E) and per-send() statistics, split at the 8 KB
// boundary where minisoc switches from a copied static buffer (cmd 0xA) to
// a mapped buffer (cmd 0x9).
static u32 sendChunk;     // max bytes per send() call, 0 = whole frame
static bool sendMerge = true; // header + frame in one call (saves a ~0.5 ms send() per frame)
static u32 statCalls[2], statPartial;
static u64 statCallTicks[2], statCallBytes[2];

static bool sendCounted(int fd, const void *buf, u32 len)
{
    const u8 *p = (const u8 *)buf;
    while(len > 0)
    {
        u32 n = sendChunk != 0 && len > sendChunk ? sendChunk : len;
        u32 k = n >= 0x2000;
        u64 t0 = svcGetSystemTick();
        ssize_t r = socSend(fd, p, n, 0);
        statCallTicks[k] += svcGetSystemTick() - t0;
        statCalls[k]++;
        if(r <= 0)
            return false;
        statCallBytes[k] += (u32)r;
        if((u32)r < n)
            statPartial++;
        p += r;
        len -= (u32)r;
    }
    return true;
}

static bool sendFrameTcp(Session *s, const FrameSlot *slot)
{
    u16 part = slot->part ? (u16)(slot->partRow | slot->partRows << 8) : slot->codec;
    u16 count = slot->codec ? slot->key : slot->part ? slot->seq : 1;
    u8 type = slot->codec ? 0x44 : slot->delta ? 0x40 : 0x38;
    if(sendMerge || s->ctrl == webSocketFd)
    {
        u8 *h = slot->data - 24; // SLOT_HEADROOM in front of the data
        putHeader(h, type, slot, part, count);
        if(s->ctrl == webSocketFd)
        {
            u8 web[WEB_HEADER_MAX];
            u32 n = webHeader(web, slot->size + 24);
            memcpy(h - n, web, n);
            return sendCounted(s->ctrl, h - n, slot->size + 24 + n);
        }
        return sendCounted(s->ctrl, h, slot->size + 24);
    }
    u8 h[24];
    putHeader(h, type, slot, part, count);
    return sendCounted(s->ctrl, h, sizeof(h)) && sendCounted(s->ctrl, slot->data, slot->size);
}

typedef struct AdpcmState {
    s32 predictor;
    s32 index;
} AdpcmState;
static AdpcmState audioState[2];

static u32 adpcmEncode(AdpcmState *a, s32 sample)
{
    static const s8 indexStep[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
    static const u16 steps[89] = {
        7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66,
        73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408,
        449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
        2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
        9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
    };
    s32 step = steps[a->index], diff = sample - a->predictor, delta = step >> 3;
    u32 code = 0;
    if(diff < 0)
    {
        code = 8;
        diff = -diff;
    }
    for(u32 bit = 4; bit != 0; bit >>= 1, step >>= 1)
        if(diff >= step)
        {
            code |= bit;
            diff -= step;
            delta += step;
        }
    s32 p = code & 8 ? a->predictor - delta : a->predictor + delta;
    a->predictor = p < -32768 ? -32768 : (p > 32767 ? 32767 : p);
    s32 index = a->index + indexStep[code & 7];
    a->index = index < 0 ? 0 : (index > 88 ? 88 : index);
    return code;
}

// Sends the sound captured so far, in messages of consecutive DSP frames
static bool pumpAudio(Session *s)
{
    static u8 CTR_ALIGN(4) msg[20 + AUDIO_BATCH * DSP_SAMPLES * 4];
    u8 mode = audioMode;
    if(mode == 0)
        return true;
    for(;;)
    {
        u32 r = audioRead;
        if(__atomic_load_n(&audioWrite, __ATOMIC_ACQUIRE) - r < AUDIO_BATCH)
            return true;
        u16 first = audioRingFrame[r % AUDIO_RING];
        u32 n = 1;
        while(n < AUDIO_BATCH && audioRingFrame[(r + n) % AUDIO_RING] == (u16)(first + n))
            n++;

        u16 count = (u16)(n * DSP_SAMPLES);
        msg[0] = 0x13; msg[1] = 0x42; msg[2] = mode; msg[3] = 0;
        memcpy(msg + 4, &count, 2);
        memcpy(msg + 6, &first, 2);
        msg[8] = msg[9] = 0;
        u32 size = 10;
        if(mode == 1)
        {
            for(u32 c = 0; c < 2; c++)
            {
                s16 p = (s16)audioState[c].predictor;
                memcpy(msg + size, &p, 2);
                msg[size + 2] = (u8)audioState[c].index;
                msg[size + 3] = 0;
                size += 4;
            }
        }
        for(u32 i = 0; i < n; i++)
        {
            const u32 *src = audioRing[(r + i) % AUDIO_RING];
            if(mode == 1)
            {
                for(u32 k = 0; k < DSP_SAMPLES; k++)
                    msg[size++] = (u8)(adpcmEncode(&audioState[0], (s16)src[k]) |
                                       adpcmEncode(&audioState[1], (s16)(src[k] >> 16)) << 4);
            }
            else
            {
                memcpy(msg + size, src, DSP_SAMPLES * 4);
                size += DSP_SAMPLES * 4;
            }
        }
        __atomic_store_n(&audioRead, r + n, __ATOMIC_RELEASE);
        if(!sendAll(s->ctrl, msg, size))
            return false;
    }
}

static void sendFrameUdp(Session *s, const FrameSlot *slot)
{
    static u8 dgram[24 + UDP_PAYLOAD];
    u16 count = (u16)((slot->size + UDP_PAYLOAD - 1) / UDP_PAYLOAD);
    for(u16 i = 0; i < count; i++)
    {
        u32 off = (u32)i * UDP_PAYLOAD;
        u32 n = slot->size - off < UDP_PAYLOAD ? slot->size - off : UDP_PAYLOAD;
        putHeader(dgram, 0x39, slot, i, count);
        memcpy(dgram + 24, slot->data + off, n);
        if(!udpSendRetry(s->udp, dgram, 24 + n, &s->udpDest, NULL))
            return; // give up this frame; the client times it out
    }
}

// Sender statistics of the current/last stream (info command)
static u64 statStartTick, statEndTick, statSendTicks, statIdleTicks, statSendBytes;
static u32 statSendFrames;
static u32 sentPerScreen[2];
static u64 bytesPerScreen[2];
static void adaptStream(bool reset);

static void stopStreaming(Session *s)
{
    if(s->streaming)
        statEndTick = svcGetSystemTick();
    stopEncoders();
    audioMode = 0;
    gameHandleHousekeeping(true); // no capture runs any more
    if(s->udp >= 0)
    {
        socClose(s->udp);
        s->udp = -1;
    }
    s->streaming = false;
}

static bool startStreaming(Session *s, u8 screens, u8 quality, u8 transport, u16 port, u8 flags)
{
    stopStreaming(s);
    statStartTick = svcGetSystemTick();
    statEndTick = 0;
    statSendTicks = statIdleTicks = statSendBytes = 0;
    statSendFrames = 0;
    statCalls[0] = statCalls[1] = statPartial = 0;
    statCallTicks[0] = statCallTicks[1] = statCallBytes[0] = statCallBytes[1] = 0;
    sentPerScreen[0] = sentPerScreen[1] = 0;
    bytesPerScreen[0] = bytesPerScreen[1] = 0;

    streamScreens = screens & 3 ? screens & 3 : 1;
    streamQuality[0] = streamQuality[1] = maxQuality[0] = maxQuality[1] =
        quality < 1 ? 1 : (quality > 100 ? 100 : quality);
    autoQuality = 0;
    budgetReset();
    linkRateSample(0, 0, true);
    chromaQualityMax = 0; // per stream, like the quality (0x33 after the start)
    core0Retry = core0Pause = 0;
    memset(&autoTop, 0, sizeof(autoTop));
    bottomMinFps = 0;
    preferBottom = false;
    maxFps[0] = maxFps[1] = 0;
    s->lastSendTick = svcGetSystemTick();
    s->useUdp = transport == 1;
    deltaFrames = (flags & 16) != 0 && !s->useUdp; // a lost delta would corrupt the image
    keepAlive = (flags & 32) != 0 && deltaFrames;
    s->nextEncoder = 0;
    s->frameNo = 0;
    s->lastAck = s->lastSent = 0;

    cpuBoost((flags & 1) != 0);

    profiling = (flags & 2) != 0;
    legacyPipeline = (flags & 4) != 0;
    singleEncoder = (flags & 64) != 0;
    splitAllowed = (flags & 128) != 0 && !s->useUdp;
    completeInfo = splitAllowed && deltaFrames && (flags & 8) != 0;
    if(profiling)
    {
        u64 t0 = svcGetSystemTick();
        for(u32 i = 0; i < 1000; i++)
            svcGetSystemTick();
        clockOverheadTicks = (u32)(svcGetSystemTick() - t0);
    }

    if(s->useUdp)
    {
        s->udp = socSocket(AF_INET, SOCK_DGRAM, 0);
        if(s->udp < 0)
            return false;
        applySndbuf(s->udp);
        s->udpDest = s->peer;
        s->udpDest.sin_port = htons(port);
    }

    if(!startEncoders(0, !singleEncoder))
    {
        stopStreaming(s);
        return false;
    }
    s->encoderStartTick = svcGetSystemTick();
    adaptStream(true);

    s->streaming = true;
    logPrintf("stream start: screens %u q %u %s, %lu encoder(s)", (unsigned)streamScreens,
              (unsigned)streamQuality[1], s->useUdp ? "UDP" : "TCP", (unsigned long)numEncoders);
    return true;
}

static int appendProfile(char *text, int n, int cap)
{
    if(n < 0 || n >= cap)
        return n;
    s64 clk = 0, l2 = 0;
    svcGetSystemInfo(&clk, 0x10001, 0);
    svcGetSystemInfo(&l2, 0x10001, 2);
    n += snprintf(text + n, (size_t)(cap - n), " cpuMHz=%ld l2=%ld boost=%d boostRes=%08lX lockRes=%08lX clockFront=%lX clockRestored=%ld",
                  (long)clk, (long)l2, (int)boostActive, (unsigned long)boostRes, (unsigned long)boostLockRes,
                  (unsigned long)clockFront, (long)clockRestored);
    if(n >= cap)
        return n;
    // Memory (KB) that the Internet Browser and other applets need, too
    n += snprintf(text + n, (size_t)(cap - n), " systemFreeKB=%ld baseFreeKB=%ld buffersInBase=%d,%d",
                  (long)(regionFree(2) / 1024), (long)(regionFree(3) / 1024),
                  encoders[0].buf ? encoders[0].bufInBase : -1, encoders[1].buf ? encoders[1].bufInBase : -1);
    if(n >= cap)
        return n;
    n += snprintf(text + n, (size_t)(cap - n), " legacy=%d clockOverheadNsX1000=%lu", (int)legacyPipeline,
                  (unsigned long)((u64)clockOverheadTicks * 1000000000ULL / SYSCLOCK_ARM11));
    for(u32 i = 0; i < lastNumEncoders && n < cap; i++)
    {
        const Encoder *e = &encoders[i];
        u32 f = e->profFrames ? e->profFrames : 1;
        const JpegProfile *p = &e->prof;
        n += snprintf(text + n, (size_t)(cap - n),
            " | enc%lu core=%ld frames=%lu blocks=%lu usPerFrame: capture=%lu hash=%lu encode=%lu "
            "[convert=%lu dct=%lu quant=%lu entropy=%lu]",
            (unsigned long)i, (long)e->core, (unsigned long)e->profFrames, (unsigned long)p->blocks,
            (unsigned long)(ticksToUs(e->captureTicks) / f), (unsigned long)(ticksToUs(e->hashTicks) / f),
            (unsigned long)(ticksToUs(e->encodeTicks) / f),
            (unsigned long)(ticksToUs(p->convert) / f), (unsigned long)(ticksToUs(p->dct) / f),
            (unsigned long)(ticksToUs(p->quant) / f), (unsigned long)(ticksToUs(p->entropy) / f));
    }
    return n;
}

static void sendInfo(Session *s)
{
    while(!hwEnter())
        svcSleepThread(10 * 1000 * 1000LL);
    u64 streamTicks = (statEndTick ? statEndTick : svcGetSystemTick()) - statStartTick;
    char text[3000];
    int n = snprintf(text, sizeof(text),
        "build=" BUILD_ID " new3ds=%d encoders=%lu listenSndbuf=%lu listenSndbufRes=%ld cores=%ld,%ld tcpSndbuf=%d tcpRcvbuf=%d udpSndbuf=%d sndbufSetting=%lu "
        "topFmt=%lu topStride=%lu botFmt=%lu botStride=%lu encoded=%lu sent=%lu skipped=%lu "
        "lastCaptureUs=%lu lastEncodeUs=%lu flipsTop=%lu flipsBottom=%lu "
        "dmaCaptures=%lu cpuCaptures=%lu dmaTimeouts=%lu ownerLookups=%lu topFb=%08lX botFb=%08lX "
        "streamMs=%lu sentFrames=%lu sendUsPerFrame=%lu sendKBps=%lu senderIdlePct=%lu "
        "slotWaitPct0=%lu slotWaitPct1=%lu core1WakeAvgUs=%lu core1WakeMaxUs=%lu "
        "autoQuality=%d qTop=%u qBottom=%u preferBottom=%d",
        (int)isNew3DS, (unsigned long)lastNumEncoders, (unsigned long)listenSndbuf, (long)listenSndbufRes, (long)encoders[0].core,
        lastNumEncoders > 1 ? (long)encoders[1].core : -1L,
        getIntOpt(s->ctrl, SOL_SOCKET, SO_SNDBUF), getIntOpt(s->ctrl, SOL_SOCKET, SO_RCVBUF),
        getIntOpt(s->udp, SOL_SOCKET, SO_SNDBUF), (unsigned long)sndbufSetting,
        (unsigned long)(GPU_FB_TOP_FMT & 7), (unsigned long)GPU_FB_TOP_STRIDE,
        (unsigned long)(GPU_FB_BOTTOM_FMT & 7), (unsigned long)GPU_FB_BOTTOM_STRIDE,
        (unsigned long)streamerDiag.framesEncoded, (unsigned long)streamerDiag.framesSent,
        (unsigned long)streamerDiag.framesSkipped,
        (unsigned long)streamerDiag.lastCaptureUs, (unsigned long)streamerDiag.lastEncodeUs,
        (unsigned long)flipCount[1], (unsigned long)flipCount[0],
        (unsigned long)dmaCaptures, (unsigned long)cpuCaptures, (unsigned long)dmaTimeouts,
        (unsigned long)ownerLookups, (unsigned long)displayedFbPa(true), (unsigned long)displayedFbPa(false),
        (unsigned long)(streamTicks / (SYSCLOCK_ARM11 / 1000)), (unsigned long)statSendFrames,
        (unsigned long)(statSendFrames ? ticksToUs(statSendTicks) / statSendFrames : 0),
        (unsigned long)(statSendTicks ? statSendBytes * 1000 / ticksToUs(statSendTicks) : 0), // bytes/ms = KB/s
        (unsigned long)(streamTicks ? statIdleTicks * 100 / streamTicks : 0),
        (unsigned long)(streamTicks ? encoders[0].slotWaitTicks * 100 / streamTicks : 0),
        (unsigned long)(streamTicks && lastNumEncoders > 1 ? encoders[1].slotWaitTicks * 100 / streamTicks : 0),
        (unsigned long)(monWakes ? ticksToUs(monIntervalSum) / monWakes : 0),
        (unsigned long)ticksToUs(monIntervalMax),
        (int)autoQuality, (unsigned)streamQuality[1], (unsigned)streamQuality[0], (int)preferBottom);
    if(n >= 0 && n < (int)sizeof(text))
    {
        for(u32 k = 0; k < 2 && n < (int)sizeof(text); k++)
            n += snprintf(text + n, sizeof(text) - (size_t)n,
                " send%s: calls=%lu avgBytes=%lu avgUs=%lu",
                k ? "Big" : "Small", (unsigned long)statCalls[k],
                (unsigned long)(statCalls[k] ? statCallBytes[k] / statCalls[k] : 0),
                (unsigned long)(statCalls[k] ? ticksToUs(statCallTicks[k]) / statCalls[k] : 0));
        if(n < (int)sizeof(text))
            n += snprintf(text + n, sizeof(text) - (size_t)n, " sendPartial=%lu sendChunk=%lu sendMerge=%d",
                          (unsigned long)statPartial, (unsigned long)sendChunk, (int)sendMerge);
    }
    if(n >= 0 && n < (int)sizeof(text))
    {
        sampleWifiController(); // also gives values when no stream ran yet
        n += snprintf(text + n, sizeof(text) - (size_t)n,
            " meterCore=%d meterMs=%lu meterIdlePermille=%ld meterBatchUs10=%lu"
            " audioMode=%u audioFrames=%lu audioMissed=%lu audioTorn=%lu audioDropped=%lu dspBank2=%02X dspBank6=%02X dspOutput=%X,%X dspHeadphones=%X,%X audioForced=%lu"
            " remoteInput=%d remoteInputRes=%08lX pairedCapture=%d l2id=%08lX l2ctrl=%lX l2aux=%08lX l2tag=%lX l2data=%lX l2prefetch=%08lX invalidates=%lu invalidateUs=%lu"
            " codecTop=%u codecBottom=%u codecCores=%lu codecMemKB=%lu codecWaitUs=%lu core0=%d core0Drops=%lu core0Boosts=%lu"
            " autoH264=%d autoChanges=%lu autoNeedPct=%lu autoRatioPct=%lu autoPause=%lu linkRate=%lu budgetCredit=%ld budgetShare=%lu maxFpsTop=%u maxFpsBottom=%u keepAlive=%d chromaQualityMax=%u dmaMode=%u splitTop=%d splitAllowed=%d core2Mode=%u core2Free=%d core2Foreign=%lu core2ForeignPid=%lu core2Broken=%d core2Scans=%lu core2ScanUs=%lu core2FullScanUs=%lu "
            "core2Switches=%lu appPid=%lu appAffinity=%X gameHandleOpen=%d gameHandleDrops=%lu"
            " wifiSamples=%lu wifiClkOnPct=%lu wifiBus1bitPct=%lu wifiData32Pct=%lu wifiClk=%04X wifiClkOr=%04X "
            "wifiClkAnd=%04X wifiOpt=%04X wifiBlkLen=%u wifiDataCtl=%04X wifiCtl32=%04X wifiBlkLen32=%u",
            (int)meterCore, (unsigned long)meterMs, (long)meterIdlePermille, (unsigned long)meterBatchUs10,
            (unsigned)audioMode, (unsigned long)audioFrames, (unsigned long)audioMissed, (unsigned long)audioTorn,
            (unsigned long)audioDropped, (unsigned)*(vu8 *)PA_PTR(0x1014000A), (unsigned)*(vu8 *)PA_PTR(0x1014000E),
            DSP_OUTPUT_MODE(0), DSP_OUTPUT_MODE(1), DSP_HEADPHONES(0), DSP_HEADPHONES(1), (unsigned long)audioForceCount,
            (int)remoteInputStatus, (unsigned long)remoteInputResult,
            (int)(topPair.buf != NULL), (unsigned long)(isNew3DS ? L2C_REG(0) : 0), (unsigned long)(isNew3DS ? L2C_REG(0x100) : 0),
            (unsigned long)(isNew3DS ? L2C_REG(0x104) : 0), (unsigned long)(isNew3DS ? L2C_REG(0x108) : 0),
            (unsigned long)(isNew3DS ? L2C_REG(0x10C) : 0), (unsigned long)(isNew3DS ? L2C_REG(0xF60) : 0),
            (unsigned long)invalidateCount, (unsigned long)(invalidateCount ? ticksToUs(invalidateTicks) / invalidateCount : 0),
            (unsigned)screenCodec[1], (unsigned)screenCodec[0], (unsigned long)(team.mem ? team.env.cores : 0), (unsigned long)team.size >> 10,
            (unsigned long)(team.frames ? ticksToUs(team.waitTicks) / team.frames : 0), (int)team.hasCore0, (unsigned long)core0Drops, (unsigned long)core0Boosts,
            (int)autoTop.h264, (unsigned long)autoTop.changes,
            (unsigned long)autoTop.need / 256, (unsigned long)autoTop.ratio * 100 / 256, (unsigned long)autoTop.pause,
            (unsigned long)linkRate, (long)budget.credit, (unsigned long)budget.share, (unsigned)maxFps[1], (unsigned)maxFps[0], (int)keepAlive, (unsigned)chromaQualityMax, (unsigned)dmaMode, (int)splitTop, (int)splitAllowed, (unsigned)core2Mode, (int)core2Free, (unsigned long)core2Foreign, (unsigned long)core2ForeignPid, (int)core2Broken,
            (unsigned long)core2Scans, (unsigned long)core2ScanUs, (unsigned long)core2FullScanUs, (unsigned long)core2Switches,
            (unsigned long)appPid, (unsigned)appAffinityMask, (int)(gameHandle != 0), (unsigned long)gameHandleDrops,
            (unsigned long)wifiSamples, (unsigned long)(wifiSamples ? wifiClkOn * 100 / wifiSamples : 0),
            (unsigned long)(wifiClkOn ? wifiBus1 * 100 / wifiClkOn : 0),
            (unsigned long)(wifiSamples ? wifiData32 * 100 / wifiSamples : 0),
            (unsigned)wifiClk, (unsigned)wifiClkOr, (unsigned)wifiClkAnd, (unsigned)wifiOpt, (unsigned)wifiBlkLen,
            (unsigned)wifiDataCtl, (unsigned)wifiCtl32, (unsigned)wifiBlkLen32);
    }
    hwLeave();
    n = appendProfile(text, n, (int)sizeof(text));
    if(n < 0)
        return;
    u16 len = (u16)(n < (int)sizeof(text) ? n : (int)sizeof(text) - 1);
    u8 h[4] = { 0x13, 0x3A, (u8)len, (u8)(len >> 8) };
    sendAll(s->ctrl, h, sizeof(h));
    sendAll(s->ctrl, text, len);
}

// ----------------------------------------------------------------------
// CPU/memory microbenchmark (command 0x28), run on a chosen core

static u8 CTR_ALIGN(32) benchBss[8192];
static u8 CTR_ALIGN(8) benchStack[0x2000];

typedef struct BenchJob {
    u8 *sysBuf;            // SYSTEM-region buffer (capture buffer), may be NULL
    u32 aluUs, aluIters;   // 64 dependent ADDs per iteration
    u32 stackUs, bssUs, sysUs, passes; // 8 KiB read `passes` times
    u32 sink;
} BenchJob;

static u32 __attribute__((noinline)) benchAlu(u32 iters)
{
    u32 acc = 0, one = 1;
    __asm__ volatile(
        "1:\n"
        ".rept 64\n"
        "add %[acc], %[acc], %[one]\n"
        ".endr\n"
        "subs %[n], %[n], #1\n"
        "bne 1b\n"
        : [acc] "+r"(acc), [n] "+r"(iters) : [one] "r"(one) : "cc");
    return acc;
}

static u32 __attribute__((noinline)) benchRead(const u32 *p, u32 words, u32 passes)
{
    u32 a = 0, b = 0, c = 0, d = 0;
    for(u32 k = 0; k < passes; k++)
        for(u32 i = 0; i < words; i += 4)
        {
            a += p[i]; b += p[i + 1]; c += p[i + 2]; d += p[i + 3];
        }
    return a ^ b ^ c ^ d;
}

static void benchMain(void *arg)
{
    BenchJob *j = (BenchJob *)arg;
    u32 stackArr[2048];
    memset(stackArr, 1, sizeof(stackArr));
    memset(benchBss, 1, sizeof(benchBss));

    u64 t0 = svcGetSystemTick();
    j->sink = benchAlu(j->aluIters);
    u64 t1 = svcGetSystemTick();
    j->aluUs = ticksToUs(t1 - t0);

    j->sink ^= benchRead(stackArr, 2048, 1); // warm up
    t0 = svcGetSystemTick();
    j->sink ^= benchRead(stackArr, 2048, j->passes);
    j->stackUs = ticksToUs(svcGetSystemTick() - t0);

    j->sink ^= benchRead((const u32 *)benchBss, 2048, 1);
    t0 = svcGetSystemTick();
    j->sink ^= benchRead((const u32 *)benchBss, 2048, j->passes);
    j->bssUs = ticksToUs(svcGetSystemTick() - t0);

    if(j->sysBuf != NULL)
    {
        memset(j->sysBuf, 1, 8192);
        j->sink ^= benchRead((const u32 *)j->sysBuf, 2048, 1);
        t0 = svcGetSystemTick();
        j->sink ^= benchRead((const u32 *)j->sysBuf, 2048, j->passes);
        j->sysUs = ticksToUs(svcGetSystemTick() - t0);
    }
    svcExitThread();
}

static bool runBench(Session *s, s8 core)
{
    bool allocated = encoders[0].buf == NULL && R_SUCCEEDED(allocEncoderBuffers(0, false));
    static BenchJob job;
    memset(&job, 0, sizeof(job));
    job.sysBuf = encoders[0].buf;
    job.aluIters = 1000000;
    job.passes = 500;

    s32 prio = 60;
    svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
    Handle t;
    char text[300];
    int n;
    Result res = svcCreateThread(&t, benchMain, (u32)&job, (u32 *)(benchStack + sizeof(benchStack)),
                                 prio < 63 ? prio + 1 : 63, core);
    if(R_SUCCEEDED(res))
    {
        svcWaitSynchronization(t, -1LL);
        svcCloseHandle(t);
        s64 clk = 0;
        svcGetSystemInfo(&clk, 0x10001, 0);
        n = snprintf(text, sizeof(text),
                     "bench core=%d cpuMHz=%ld aluIters=%lu aluUs=%lu readPasses=%lu(8KiB) stackUs=%lu bssUs=%lu sysUs=%lu",
                     (int)core, (long)clk, (unsigned long)job.aluIters, (unsigned long)job.aluUs,
                     (unsigned long)job.passes, (unsigned long)job.stackUs, (unsigned long)job.bssUs,
                     (unsigned long)job.sysUs);
    }
    else
        n = snprintf(text, sizeof(text), "bench core=%d: thread creation failed %08lX", (int)core, (unsigned long)res);

    if(allocated)
        freeEncoderBuffers(0);
    if(n < 0)
        return false;
    u16 len = (u16)(n < (int)sizeof(text) ? n : (int)sizeof(text) - 1);
    u8 h[4] = { 0x13, 0x3A, (u8)len, (u8)(len >> 8) };
    return sendAll(s->ctrl, h, sizeof(h)) && sendAll(s->ctrl, text, len);
}

// Idle meter (command 0x32): a thread of the lowest priority spins on a core
// in short batches; the shortest batch is an uninterrupted one, so batches *
// shortest / elapsed = the share of time nothing else ran there. Runs in the
// background, results in the info text, e.g. while a throughput test runs.
static u8 CTR_ALIGN(8) meterStack[0x800];
static Handle meterThread;

static void meterMain(void *arg)
{
    (void)arg;
    u64 start = svcGetSystemTick(), end = start + (u64)meterMs * (SYSCLOCK_ARM11 / 1000);
    u64 minDt = ~0ull, now = start;
    u32 batches = 0;
    while(now < end)
    {
        u64 t = svcGetSystemTick();
        benchAlu(16); // ~1000 cycles
        now = svcGetSystemTick();
        if(now - t < minDt)
            minDt = now - t;
        batches++;
    }
    u64 elapsed = now - start;
    meterIdlePermille = elapsed ? (u32)(batches * minDt * 1000 / elapsed) : 0;
    meterBatchUs10 = (u32)(minDt * 10000000ull / SYSCLOCK_ARM11);
    svcExitThread();
}

static void startMeter(s8 core, u32 ms)
{
    if(meterThread != 0)
    {
        if(svcWaitSynchronization(meterThread, 0) != 0)
            return; // still running
        svcCloseHandle(meterThread);
        meterThread = 0;
    }
    meterCore = core;
    meterMs = ms;
    meterIdlePermille = 0xFFFFFFFF; // running
    if(R_FAILED(svcCreateThread(&meterThread, meterMain, 0, (u32 *)(meterStack + sizeof(meterStack)), 63, core)))
    {
        meterThread = 0;
        meterIdlePermille = 0xFFFFFFFE; // creation failed
    }
}

#ifdef CODEC_BENCH
#include "../bench/bench.inc.h"
#endif

// Raw throughput tests: measure what the link can do, independent of encoding
static bool tcpThroughputTest(Session *s, u8 mib)
{
    u32 total = (u32)mib << 20;
    u8 h[6] = { 0x13, 0x3B };
    memcpy(h + 2, &total, 4);
    if(!sendAll(s->ctrl, h, sizeof(h)))
        return false;

    if(R_FAILED(allocEncoderBuffers(0, false)))
        return false;
    u8 *data = encoders[0].slots[0].data;
    memset(data, 0x55, 0x10000);
    u64 t0 = svcGetSystemTick();
    bool ok = true;
    for(u32 sent = 0; ok && sent < total; sent += 0x10000)
        ok = sendAll(s->ctrl, data, 0x10000);
    u32 us = ticksToUs(svcGetSystemTick() - t0);
    freeEncoderBuffers(0);
    if(!ok)
        return false;

    u8 t[6] = { 0x13, 0x3C };
    memcpy(t + 2, &us, 4);
    return sendAll(s->ctrl, t, sizeof(t));
}

// rateKBps: pace the datagrams to this rate (0: as fast as possible)
static bool udpThroughputTest(Session *s, u8 mib, u16 port, u32 rateKBps)
{
    if(R_FAILED(allocEncoderBuffers(0, false)))
        return false;
    int fd = socSocket(AF_INET, SOCK_DGRAM, 0);
    if(fd < 0)
    {
        freeEncoderBuffers(0);
        return false;
    }
    applySndbuf(fd);

    struct sockaddr_in dst = s->peer;
    dst.sin_port = htons(port);

    u32 count = ((u32)mib << 20) / UDP_PAYLOAD, sent = 0, retries = 0;
    u8 *dgram = encoders[0].slots[0].data;
    memset(dgram, 0x55, UDP_PAYLOAD);
    u64 t0 = svcGetSystemTick();
    u64 ticksPerDgram = rateKBps ? (u64)SYSCLOCK_ARM11 * UDP_PAYLOAD / (rateKBps * 1000ULL) : 0;
    for(u32 i = 0; i < count; i++)
    {
        if(ticksPerDgram != 0)
        {
            u64 due = t0 + i * ticksPerDgram, now = svcGetSystemTick();
            if(due > now)
            {
                u64 waitNs = (due - now) * 1000000000ULL / SYSCLOCK_ARM11;
                if(waitNs > 200000)
                    svcSleepThread((s64)(waitNs - 100000));
                while(svcGetSystemTick() < due)
                    ;
            }
        }
        memcpy(dgram, &i, 4);
        if(udpSendRetry(fd, dgram, UDP_PAYLOAD, &dst, &retries))
            sent++;
    }
    u32 us = ticksToUs(svcGetSystemTick() - t0);
    socClose(fd);
    freeEncoderBuffers(0);

    u8 r[14] = { 0x13, 0x3D };
    memcpy(r + 2, &sent, 4);
    memcpy(r + 6, &retries, 4);
    memcpy(r + 10, &us, 4);
    return sendAll(s->ctrl, r, sizeof(r));
}

// Handles one command whose opcode has been read. Returns false to end the session.
static bool handleCommand(Session *s, u8 op)
{
    u8 a[8];
    switch(op)
    {
        case 0x06:
            return false;
        case 0x20:
            if(!recvAll(s->ctrl, a, 6))
                return false;
            if(!startStreaming(s, a[0], a[1], a[2], (u16)(a[3] | (a[4] << 8)), a[5]))
                logPrintf("stream start failed");
            return true;
        case 0x21:
        {
            stopStreaming(s);
            // End-of-stream marker: everything before it on TCP belongs to the stream
            static const u8 marker[2] = { 0x13, 0x3E };
            return sendAll(s->ctrl, marker, sizeof(marker));
        }
        case 0x22:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            streamQuality[0] = streamQuality[1] = maxQuality[0] = maxQuality[1] =
                a[0] < 1 ? 1 : (a[0] > 100 ? 100 : a[0]);
            return true;
        case 0x29:
            if(!recvAll(s->ctrl, a, 2))
                return false;
            streamQuality[a[0] ? 1 : 0] = maxQuality[a[0] ? 1 : 0] = a[1] < 1 ? 1 : (a[1] > 100 ? 100 : a[1]);
            return true;
        case 0x2B:
            if(!recvAll(s->ctrl, a, 2))
                return false;
            autoQuality = a[0] == 2 && (!deltaFrames || legacyPipeline) ? 1 : a[0];
            autoMinQuality = a[1] < 5 ? 5 : (a[1] > 100 ? 100 : a[1]);
            if(!autoQuality)
            {
                streamQuality[0] = maxQuality[0];
                streamQuality[1] = maxQuality[1];
            }
            return true;
        case 0x2C:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            bottomMinFps = a[0];
            if(bottomMinFps == 0)
                preferBottom = false;
            return true;
        case 0x2A:
            keyGeneration++;
            return true;
        case 0x23:
            if(!recvAll(s->ctrl, a, 1))
                return false;
        {
            u8 old = streamScreens;
            streamScreens = a[0] & 3 ? a[0] & 3 : 1;
            keyGeneration++; // the client may have dropped its image of a hidden screen
            // Other screens: re-plan the encoders (dual mode, split mode)
            if(s->streaming && old != streamScreens)
            {
                if(!startEncoders(0, !singleEncoder))
                    s->streaming = false;
                s->nextEncoder = 0;
                s->encoderStartTick = svcGetSystemTick();
                adaptStream(true); // the encoders' counters restarted
            }
            return true;
        }
        case 0x24:
            if(!recvAll(s->ctrl, a, 2))
                return false;
            sndbufSetting = (u32)(a[0] | (a[1] << 8)) * 1024;
            applySndbuf(s->udp);
            if(sndbufSetting != listenSndbuf)
            {
                listenSndbuf = sndbufSetting;
                listenerStale = true;
            }
            return true;
        case 0x25:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            stopStreaming(s);
            return tcpThroughputTest(s, a[0]);
        case 0x26:
            sendInfo(s);
            return true;
        case 0x27:
            if(!recvAll(s->ctrl, a, 3))
                return false;
            stopStreaming(s);
            return udpThroughputTest(s, a[0], (u16)(a[1] | (a[2] << 8)), 0);
        case 0x2D:
            if(!recvAll(s->ctrl, a, 5))
                return false;
            stopStreaming(s);
            return udpThroughputTest(s, a[0], (u16)(a[1] | (a[2] << 8)), (u32)(a[3] | (a[4] << 8)));
        case 0x2E:
            if(!recvAll(s->ctrl, a, 5))
                return false;
            sendChunk = (u32)a[0] | (u32)a[1] << 8 | (u32)a[2] << 16 | (u32)a[3] << 24;
            sendMerge = a[4] != 0;
            return true;
        case 0x2F:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            core2Mode = a[0] != 0 ? 1 : 0;
            if(core2Mode)
                core2Broken = false; // try again
            lastCore2Check = 0;      // apply at the next frame
            return true;
        case 0x31:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            dmaMode = a[0] != 0 ? 1 : 0;
            return true;
        case 0x33: // color quality limit
            if(!recvAll(s->ctrl, a, 1))
                return false;
            chromaQualityMax = a[0] > 100 ? 100 : a[0];
            return true;
        case 0x34: // frame rate limit
            if(!recvAll(s->ctrl, a, 2))
                return false;
            maxFps[a[0] ? 1 : 0] = a[1] >= 60 ? 0 : a[1];
            return true;
        case 0x35: // remote control
        {
            u32 in[5];
            if(!recvAll(s->ctrl, in, sizeof(in)))
                return false;
            remoteInputSet(in);
            return true;
        }
        case 0x37: // report the state of the remote control
            s->reportRemoteInput = true;
            return true;
        case 0x36: // sound
            if(!recvAll(s->ctrl, a, 1))
                return false;
            if(!s->streaming || a[0] > 2)
                return true;
            if(audioMode == 0) // the flip monitor does not touch any of this now
            {
                if(!hwEnter())
                    return true; // about to sleep: this connection ends anyway
                __atomic_store_n(&audioRead, audioWrite, __ATOMIC_RELEASE);
                for(u32 i = 0; i < 2; i++)
                {
                    audioCounter[i] = DSP_COUNTER(i);
                    audioState[i] = (AdpcmState){ 0, 0 };
                }
                hwLeave();
                audioFrames = audioMissed = audioTorn = audioDropped = 0;
            }
            audioMode = a[0];
            return true;
        case 0x38: // codec of each screen
            if(!recvAll(s->ctrl, a, 3))
                return false;
        {
            u8 top = a[0] <= CODEC_AUTO ? a[0] : 0, bottom = a[1] < NUM_CODECS ? a[1] : 0;
            bool core0 = (a[2] & 1) != 0;
            bool same = top == screenCodec[1] && bottom == screenCodec[0] && core0 == useCore0;
            screenCodec[1] = top;
            screenCodec[0] = bottom;
            useCore0 = core0;
            if(!same)
                memset(&autoTop, 0, sizeof(autoTop));
            if(s->streaming && !same)
            {
                keyGeneration++;
                budgetReset();
                if(!startEncoders(0, !singleEncoder))
                    s->streaming = false;
                s->nextEncoder = 0;
                s->encoderStartTick = svcGetSystemTick();
                adaptStream(true);
            }
            return true;
        }
        case 0x32: // idle meter: core8 ms16
            if(!recvAll(s->ctrl, a, 3))
                return false;
            startMeter((s8)a[0], (u32)(a[1] | a[2] << 8));
            return true;
        case 0x28:
            if(!recvAll(s->ctrl, a, 1))
                return false;
            stopStreaming(s);
            return runBench(s, (s8)a[0]);
#ifdef CODEC_BENCH
        case 0x70: // codec comparison, see bench.inc.h
        {
            u8 p[8];
            return recvAll(s->ctrl, p, sizeof(p)) && runCodecBench(s, p);
        }
#endif
        case 0x30:
        {
            if(!recvAll(s->ctrl, a, 4))
                return false;
            u32 f;
            memcpy(&f, a, 4);
            if(f + 1 > s->lastAck)
                s->lastAck = f + 1;
            return true;
        }
        default:
            return true; // unknown: ignore
    }
}

// Processes pending commands; waits up to timeoutMs for the first one.
static bool pumpCommands(Session *s, int timeoutMs)
{
    for(;;)
    {
        struct pollfd pfd = { .fd = s->ctrl, .events = POLLIN, .revents = 0 };
        int r = socPoll(&pfd, 1, timeoutMs);
        if(r < 0)
            return false;
        if(r == 0 || !(pfd.revents & (POLLIN | POLLHUP | POLLERR)))
            return true;

        u8 op;
        if(s->ctrl == webSocketFd)
        {
            s32 n = webRecv(s->ctrl, &op, 1);
            if(n < 0)
                return false;
            if(n == 0)
                continue;
        }
        else if(socRecv(s->ctrl, &op, 1, 0) <= 0)
            return false; // disconnected
        if(!handleCommand(s, op))
            return false;
        timeoutMs = 0; // drain whatever else is pending, without waiting
    }
}

// Every 500 ms: bottom screen priority (0x2C) and automatic quality (0x2B).
// The network is the bottleneck when the sender is almost never idle and
// encoder 0 waits for free slots; there is room when the sender is idle
// often. Steps of 5 quality points.
static struct {
    u64 tick, idle, slotWait;
    u32 sent[2];
    u64 bytes[2];
} adaptWin;

static void adaptStream(bool reset)
{
    u64 now = svcGetSystemTick();
    u64 dt = now - adaptWin.tick;
    if(!reset && dt < SYSCLOCK_ARM11 / 2)
        return;

    u32 sent[2];
    u64 bytes[2];
    for(u32 i = 0; i < 2; i++)
    {
        sent[i] = sentPerScreen[i] - adaptWin.sent[i];
        bytes[i] = bytesPerScreen[i] - adaptWin.bytes[i];
    }
    u64 idle = statIdleTicks - adaptWin.idle, slotWait = encoders[0].slotWaitTicks - adaptWin.slotWait;

    adaptWin.tick = now;
    adaptWin.idle = statIdleTicks;
    adaptWin.slotWait = encoders[0].slotWaitTicks;
    for(u32 i = 0; i < 2; i++)
    {
        adaptWin.sent[i] = sentPerScreen[i];
        adaptWin.bytes[i] = bytesPerScreen[i];
    }
    if(reset || dt == 0)
        return;

    u8 screens = streamScreens;
    u32 bottomFps = (u32)(sent[0] * (u64)SYSCLOCK_ARM11 / dt);
    u32 minFps = bottomMinFps; // a limit at or below it must not keep the priority on for good
    if(maxFps[0] != 0 && minFps * 4 > maxFps[0] * 3u)
        minFps = maxFps[0] * 3u / 4;
    preferBottom = screens == 3 && bottomFps < minFps;

    if(autoQuality != 1)
        return;
    u32 busyPct = idle >= dt ? 0 : (u32)(100 - idle * 100 / dt);
    u32 slotWaitPct = (u32)(slotWait * 100 / dt);
    if(busyPct >= 85 && slotWaitPct >= 10)
    {
        // Network-bound: the selected screen that used the most bytes (the top one while
        // the bottom screen has priority)
        u32 sc = screens == 3 ? (preferBottom || bytes[1] >= bytes[0] ? 1 : 0) : (screens == 1 ? 1 : 0);
        u32 q = streamQuality[sc];
        if(q > autoMinQuality)
            streamQuality[sc] = (u8)(q - 5 > autoMinQuality ? q - 5 : autoMinQuality);
    }
    else if(busyPct < 60)
    {
        // Room: the selected screen furthest below its quality
        s32 best = -1;
        u32 bestGap = 0;
        for(u32 sc = 0; sc < 2; sc++)
        {
            if(!(screens & (sc == 1 ? 1 : 2)) || streamQuality[sc] >= maxQuality[sc])
                continue;
            u32 gap = maxQuality[sc] - streamQuality[sc];
            if(gap > bestGap)
            {
                bestGap = gap;
                best = (s32)sc;
            }
        }
        if(best >= 0)
        {
            u32 q = streamQuality[best] + 5;
            streamQuality[best] = (u8)(q < maxQuality[best] ? q : maxQuality[best]);
        }
    }
}

// Every second while dual mode is planned: move encoder 1 between core 2 and
// core 1 (both screens) or start/stop it (top screen alone, split mode) when
// core 2 became busy/free or the switch (0x2F) changed.
static void checkCore2(Session *s)
{
    if(!dualPlanned || !s->streaming)
        return;
    u64 now = svcGetSystemTick();
    if(now - lastCore2Check < SYSCLOCK_ARM11)
        return;
    lastCore2Check = now;
    bool coded = team.mem != NULL;
    bool onCore2 = coded ? team.hasCore2 : numEncoders == 2 && encoders[1].core == 2;
    if(onCore2 && !coded && encoders[1].loops == 0 && now - s->encoderStartTick > 3 * (u64)SYSCLOCK_ARM11)
    {
        logPrintf("watchdog: no frame from encoder 1 on core 2");
        core2Broken = true;
    }
    bool want = false;
    if(core2Mode && !core2Broken)
    {
        scanCore2(false);
        want = core2Free;
    }
    bool core0Changes = false;
    if(coded)
    {
        if(team.core0Busy && team.hasCore0)
        {
            core0Pause = core0Pause == 0 ? 10 : (core0Pause < 160 ? core0Pause * 2 : 160);
            core0Retry = now + core0Pause * (u64)SYSCLOCK_ARM11;
            core0Drops++;
        }
        core0Changes = core0Wanted() != team.hasCore0;
    }
    if(want == onCore2 && !core0Changes)
        return;
    logPrintf("encoder 1: moving to core %d (%lu other threads on core 2)", want ? 2 : 1, (unsigned long)core2Foreign);
    core2Switches++;
    if(!startEncoders(0, !singleEncoder))
        s->streaming = false;
    s->nextEncoder = 0;
    s->encoderStartTick = svcGetSystemTick();
    adaptStream(true);
}

// Sends the next encoded frame if one is ready. Returns false on disconnect.
static bool pumpFrames(Session *s)
{
    if(!pumpAudio(s))
        return false;
    if(s->reportRemoteInput && s->remoteInputReported != remoteInputStatus)
    {
        s->remoteInputReported = remoteInputStatus;
        const u8 msg[3] = { 0x13, 0x43, (u8)s->remoteInputReported };
        if(!sendAll(s->ctrl, msg, sizeof(msg)))
            return false;
    }
    adaptStream(false);
    checkCore2(s);
    u64 tw = svcGetSystemTick();
    Handle handles[NUM_ENCODERS];
    u32 which[NUM_ENCODERS];
    for(u32 j = 0; j < numEncoders; j++)
    {
        which[j] = (s->nextEncoder + j) % numEncoders; // round robin when both are ready
        handles[j] = encoders[which[j]].semFull;
    }

    s32 idx = -1;
    Result wr = numEncoders == 0 ? -1 :
        svcWaitSynchronizationN(&idx, handles, (s32)numEncoders, false, 10 * 1000 * 1000LL);
    statIdleTicks += svcGetSystemTick() - tw;
    if(wr != 0 || idx < 0 || idx >= (s32)numEncoders)
    {
        // Watchdog: a core that accepted encoder 0 but never runs it
        if(encoders[0].loops == 0 &&
           svcGetSystemTick() - s->encoderStartTick > 3 * (u64)SYSCLOCK_ARM11 &&
           encoderCoreIdx + 1 < NUM_ENCODER_CORES)
        {
            logPrintf("watchdog: no frame from core %ld, moving the encoder", (long)encoderCores[encoderCoreIdx]);
            if(!startEncoders(encoderCoreIdx + 1, false))
                s->streaming = false;
            adaptStream(true);
            s->nextEncoder = 0;
            s->encoderStartTick = svcGetSystemTick();
        }
        if(keepAlive && svcGetSystemTick() - s->lastSendTick >= REFRESH_TICKS)
        {
            static const u8 alive[2] = { 0x13, 0x41 };
            s->lastSendTick = svcGetSystemTick();
            return sendAll(s->ctrl, alive, sizeof(alive));
        }
        return true; // nothing ready yet
    }

    // Both ready: the frame finished first, so that the parts of an image are
    // never sent after a part of the next one
    s32 count;
    if(numEncoders == 2 && svcWaitSynchronization(handles[1 - idx], 0) == 0)
    {
        Encoder *a = &encoders[which[idx]], *b = &encoders[which[1 - idx]];
        s32 first = (s32)(b->slots[b->sendIdx].order - a->slots[a->sendIdx].order) < 0 ? 1 - idx : idx;
        svcReleaseSemaphore(&count, handles[1 - first], 1);
        idx = first;
    }
    Encoder *e = &encoders[which[idx]];
    s->nextEncoder = (which[idx] + 1) % numEncoders;
    FrameSlot *slot = &e->slots[e->sendIdx];
    slot->frameNo = s->frameNo++;

    bool ok = true;
    u64 ts = svcGetSystemTick();
    if(s->useUdp)
    {
        sendFrameUdp(s, slot);
        s->lastSent = slot->frameNo + 1;
    }
    else
        ok = sendFrameTcp(s, slot);
    s->lastSendTick = svcGetSystemTick();
    statSendTicks += s->lastSendTick - ts;
    statSendBytes += slot->size;
    linkRateSample(slot->size, s->lastSendTick - ts, false);
    statSendFrames++;
    sentPerScreen[slot->screen & 1]++;
    bytesPerScreen[slot->screen & 1] += slot->size;

    streamerDiag.framesSent++;
    __atomic_sub_fetch(&screenState[slot->unit].unsent, 1, __ATOMIC_RELEASE);
    e->sendIdx = (e->sendIdx + 1) % NUM_SLOTS;
    svcReleaseSemaphore(&count, e->semFree, 1);

    // UDP flow control: wait for acks so at most UDP_WINDOW frames are in flight
    if(ok && s->useUdp)
    {
        u64 start = svcGetSystemTick();
        while(s->streaming && s->lastSent - s->lastAck >= UDP_WINDOW)
        {
            if(!pumpCommands(s, 5))
                return false;
            if(svcGetSystemTick() - start > (u64)SYSCLOCK_ARM11 / 1000 * UDP_ACK_TIMEOUT_MS)
            {
                s->lastAck = s->lastSent; // acks lost: move on
                break;
            }
        }
    }
    return ok;
}

static bool isNew3DSAllowed(int ctrl)
{
    // Like the original fork: only the New 3DS is supported
    if(isNew3DS)
        return true;
    const char msg[] = "Old 3DS is not supported!";
    socSend(ctrl, msg, sizeof(msg) - 1, 0);
    logPrintf("session: refused (Old 3DS)");
    return false;
}

// Discovery: the viewer asks the whole network with a UDP broadcast to
// STREAMER_PORT, "T3DS?" u8 version u16 id. The answer is as long as the question
// (nobody can use it to multiply traffic): "T3DS!" u8 inUse u16 id.
static int discoveryFd = -1;

static void openDiscovery(void)
{
    discoveryFd = socSocket(AF_INET, SOCK_DGRAM, 0);
    if(discoveryFd < 0)
    {
        logPrintf("discovery: no socket (%d)", discoveryFd);
        discoveryFd = -1;
        return;
    }
    struct sockaddr_in addr = { 0 };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(STREAMER_PORT);
    addr.sin_addr.s_addr = INADDR_ANY; // broadcasts do not arrive at a socket bound to our address
    if(socBind(discoveryFd, (struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        logPrintf("discovery: bind failed");
        socClose(discoveryFd);
        discoveryFd = -1;
    }
}

static void closeDiscovery(void)
{
    if(discoveryFd >= 0)
        socClose(discoveryFd);
    discoveryFd = -1;
}

// Never blocks: reads only what poll reports
static void answerDiscovery(bool inUse)
{
    for(u32 i = 0; i < 4 && discoveryFd >= 0; i++)
    {
        struct pollfd pfd = { .fd = discoveryFd, .events = POLLIN, .revents = 0 };
        int r = socPoll(&pfd, 1, 0);
        if(r == 0)
            return;
        u8 msg[16];
        struct sockaddr_in from = { 0 };
        socklen_t fromLen = sizeof(from);
        ssize_t n = r > 0 && (pfd.revents & POLLIN) ?
            socRecvfrom(discoveryFd, msg, sizeof(msg), 0, (struct sockaddr *)&from, &fromLen) : -1;
        if(n < 0)
        {
            logPrintf("discovery: socket error");
            closeDiscovery(); // the listen loop opens it again with the next listening socket
            return;
        }
        if(n != 8 || memcmp(msg, "T3DS?", 5) != 0)
            continue;
        msg[4] = '!';
        msg[5] = inUse;
        socSendto(discoveryFd, msg, 8, 0, (struct sockaddr *)&from, sizeof(from));
    }
}

// The web viewer's port. Without it (e.g. another program has it) only
// streaming.py works.
static int webFd = -1;
static u32 webHostId;

static void openWeb(u32 hostId)
{
    webHostId = hostId;
    webFd = webListen(hostId);
    if(webFd < 0)
        logPrintf("web: port %u is not available", (unsigned)WEB_PORT);
}

static void closeWeb(void)
{
    if(webFd >= 0)
        socClose(webFd);
    webFd = -1;
}

// During a session: others get the page, which tells them that the console is in use
static void answerWeb(void)
{
    struct pollfd pfd = { .fd = webFd, .events = POLLIN, .revents = 0 };
    struct sockaddr_in peer;
    if(webFd >= 0 && socPoll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN))
        webAccept(webFd, webHostId, true, &peer);
}

static void streamerSession(int ctrl, const struct sockaddr_in *peer)
{
    if(!isNew3DSAllowed(ctrl))
        return;

    static const char welcome[] = "Connection was accepted!"; // sent with its NUL
    if(!sendAll(ctrl, welcome, sizeof(welcome)))
        return;

    int one = 1;
    socSetsockopt(ctrl, SOL_TCP, TCP_NODELAY, &one, sizeof(one));
    applySndbuf(ctrl);

    Session s = { .ctrl = ctrl, .peer = *peer, .udp = -1 };
    screenCodec[0] = screenCodec[1] = 0;
    u32 generation = wakeGeneration;
    u64 lastDiscovery = 0;
    for(;;)
    {
        gameHandleHousekeeping(false);
        if(wakeGeneration != generation)
        {
            logPrintf("session: ended by sleep");
            break; // its sockets died while the console slept
        }
        if(serverOff())
        {
            logPrintf("session: the module is ending");
            break;
        }
        if(svcGetSystemTick() - lastDiscovery >= (u64)SYSCLOCK_ARM11 / 2)
        {
            lastDiscovery = svcGetSystemTick();
            answerDiscovery(true);
            answerWeb();
        }
        if(!pumpCommands(&s, s.streaming ? 0 : 100))
            break;
        if(s.streaming && !pumpFrames(&s))
            break;
    }
    remoteInputRelease();
    stopStreaming(&s);
    cpuBoost(false);
    gameHandleHousekeeping(true);
}

// ----------------------------------------------------------------------
// Startup

void __ctru_exit(int rc) { (void)rc; } // needed to avoid linking error

// The streamer is a system module (launched by pm), not a homebrew
// app, so libctru's default initSystem must NOT run: it allocates the
// app/linear heaps from the resource limit (the app heap lands at
// 0x08000000, exactly where miniSoc maps its soc:U context) and calls
// __appInit (srv/apt/hid/fs...). Do what the loader and Rosalina do
// instead: minimal init only; services are brought up later.
Result __sync_init(void);
void __system_initSyscalls(void);
void __libc_init_array(void);

extern char *fake_heap_start;
extern char *fake_heap_end;

// Small static newlib heap, in case libc (e.g. vsnprintf) wants to allocate.
static u8 CTR_ALIGN(8) newlibHeap[0x4000];

void initSystem(void)
{
    streamerDiag.magic = 0x4D525453; // 'STRM'
    streamerDiag.stage = 1;
    streamerDiag.encoderCore = -1;
    __sync_init();
    __system_initSyscalls(); // thread vars/reent for the main thread (newlib)

    fake_heap_start = (char *)newlibHeap;
    fake_heap_end = (char *)newlibHeap + sizeof(newlibHeap);

    LightLock_Init(&logLock);
    LightLock_Init(&captureLock);
    __libc_init_array();
}

// hid and ir must not be left with code that points into this process
static void __attribute__((noreturn)) exitStreamer(void)
{
    remoteInputShutdown();
    svcExitProcess();
    __builtin_unreachable();
}

// this is called after main exits
void __wrap_exit(int rc)
{
    (void)rc;
    exitStreamer();
}

static u8 CTR_ALIGN(8) streamerThreadStack[0x4000];
static u8 CTR_ALIGN(8) notificationThreadStack[0x2000];

// srv notifications:
// - 0x2000: pm's terminateAllProcesses() (applet shutdown, firmlaunch,
//   reboot): exit right away and drop the soc:U session, instead of staying
//   alive until pm's termination timeout force-kills the streamer
// - 0x100 (needs no subscription): this process shall end, e.g. the starter app
//   stops it while the console goes on. The session thread closes the
//   connection, restores sound, CPU speed and the Wi-Fi lock, and exits.
//   Without an exit pm kills us after its timeout, with hid and ir patched!
// - 0x214 / 0x213: lid closed / opened (sleep), see above
static void notificationThreadEntry(void *arg)
{
    (void)arg;
    setupThreadVars();

    Handle sem;
    Result res = srvEnableNotification(&sem);
    if(R_FAILED(res))
    {
        logPrintf("notifications: srvEnableNotification failed %08lX", (unsigned long)res);
        svcExitThread();
    }

    // Whoever subscribes to 0x101 must answer, else the system never sleeps:
    // only if ptm:sysm can be used, and last, when 0x102 and 0x106 work
    bool sleepRequests = R_SUCCEEDED(ptmSysmInit());
    if(sleepRequests)
        ptmSysmExit();
    else
        logPrintf("notifications: no access to ptm:sysm");

    static const u32 ids[] = { 0x2000, 0x213, 0x214, PTMNOTIFID_SLEEP_DENIED, PTMNOTIFID_FULLY_AWAKE, PTMNOTIFID_SLEEP_REQUESTED };
    u32 numIds = sizeof(ids) / sizeof(ids[0]);
    if(!sleepRequests)
        numIds -= 3;
    for(u32 i = 0; i < numIds; i++)
        if(R_FAILED(res = srvSubscribe(ids[i])))
            logPrintf("notifications: srvSubscribe(%lX) failed %08lX", (unsigned long)ids[i], (unsigned long)res);

    for(;;)
    {
        if(R_FAILED(svcWaitSynchronization(sem, -1LL)))
            break;
        u32 id = 0;
        if(R_FAILED(srvReceiveNotification(&id)))
            break;

        switch(id)
        {
            case 0x2000:
                logPrintf("pre-term notification: exiting");
                exitStreamer();
                break;
            case PTMNOTIFID_SLEEP_REQUESTED:
                pauseHardware();
                answerSleepRequest();
                break;
            case PTMNOTIFID_SLEEP_DENIED:
            case PTMNOTIFID_FULLY_AWAKE:
                logPrintf(id == PTMNOTIFID_FULLY_AWAKE ? "sleep: awake" : "sleep: refused by somebody");
                resumeHardware();
                break;
            case 0x100:
                logPrintf("termination requested");
                stopRequested = true;
                svcSleepThread(5 * 1000 * 1000 * 1000LL);
                logPrintf("the session thread is stuck: exiting anyway");
                pauseHardware();
                exitStreamer();
                break;
            case 0x214:
                logPrintf("lid closed");
                lidClosed = true;
                if(!sleepRequests)
                    pauseHardware();
                break;
            case 0x213: // also fired at boot
                if(lidClosed)
                {
                    logPrintf("lid opened");
                    lidClosed = false;
                    if(!sleepRequests)
                        resumeHardware();
                    wakeGeneration++;
                }
                break;
            default:
                break;
        }
    }

    svcCloseHandle(sem);
    svcExitThread();
}

static void initNetwork(void)
{
    for(u32 attempt = 1; ; attempt++)
    {
        streamerDiag.heartbeat++;
        streamerDiag.miniSocAttempts = attempt;
        Result res = miniSocInit();
        streamerDiag.miniSocRes = res;
        streamerDiag.miniSocStep = miniSocFailStep;
        if(R_SUCCEEDED(res))
        {
            logPrintf("miniSocInit: OK after %lu attempt(s)", (unsigned long)attempt);
            break;
        }
        if(stopRequested)
            break;
        logPrintf("miniSocInit: attempt %lu failed at step %lu: %08lX",
                  (unsigned long)attempt, (unsigned long)miniSocFailStep, (unsigned long)res);
        svcSleepThread(10 * 1000 * 1000 * 1000LL);
    }
    // No Wi-Fi lock here: it is taken only while a client is connected (see
    // the listen loop), so StreetPass etc. keep working while nobody watches.
}

static void streamerMain(void)
{
    u32 pid = 0;
    svcGetProcessId(&pid, CUR_PROCESS_HANDLE);
    logPrintf("=== telescope3ds sysmodule boot (PID %u) ===", (unsigned)pid);

    s64 sysInfo;
    isNew3DS = svcGetSystemInfo(&sysInfo, 0x10001, 0) == 0;
    logPrintf("isNew3DS: %d", (int)isNew3DS);

    Result res;
    for(res = 0xD88007FA; res == (Result)0xD88007FA; svcSleepThread(500 * 1000LL))
    {
        streamerDiag.heartbeat++;
        streamerDiag.srvAttempts++;
        res = srvInit();
        streamerDiag.srvInitRes = res;
        if(R_FAILED(res) && res != (Result)0xD88007FA)
        {
            logPrintf("srvInit: fatal failure %08lX", (unsigned long)res);
            return;
        }
    }
    streamerDiag.stage = 3;
    logPrintf("srvInit: OK");

    svcDuplicateHandle(&hSelf, CUR_PROCESS_HANDLE);

    // Build the shared Huffman tables now, before any encoder thread runs
    static JpegEncoder warmup;
    jpegInit(&warmup, 70);

    {
        Handle notificationThread;
        s32 prio = 60;
        svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
        res = remoteInputInit(prio);
        if(R_FAILED(res))
            logPrintf("remote input thread: creation failed %08lX", (unsigned long)res);
        res = svcCreateThread(&notificationThread, notificationThreadEntry, 0,
                              (u32 *)(notificationThreadStack + sizeof(notificationThreadStack)), prio, -2);
        if(R_FAILED(res))
            logPrintf("notification thread: creation failed %08lX", (unsigned long)res);
    }

    miniSocStepHook = miniSocStepLogger;
    streamerDiag.stage = 4;

    u32 lastHostId = 0xFFFFFFFF;
    u32 socketFailures = 0;
    bool networkUp = false;
    for(;;)
    {
        // To be ended: release the network first
        if(serverOff())
        {
            if(networkUp)
            {
                logPrintf("network released");
                miniSocExit();
                networkUp = false;
            }
            if(stopRequested) // everything is closed and restored
                exitStreamer();
            svcSleepThread(1 * 1000 * 1000 * 1000LL);
            continue;
        }
        if(!networkUp)
        {
            initNetwork();
            networkUp = true;
            socketFailures = 0;
        }
        if(socketFailures >= 3)
        {
            // The soc:U session itself seems broken (e.g. after sleep): start over
            logPrintf("listen loop: re-initializing the network");
            miniSocExit();
            initNetwork();
            socketFailures = 0;
        }
        streamerDiag.heartbeat++;
        streamerDiag.stage = 5;
        u32 hostId = (u32)socGethostid();
        if(hostId == 0)
        {
            if(lastHostId != 0)
                logPrintf("listen loop: no host id yet");
            lastHostId = 0;
            svcSleepThread(5 * 1000 * 1000 * 1000LL);
            continue;
        }
        if(hostId != lastHostId)
        {
            logPrintf("listen loop: host id %08lX", (unsigned long)hostId);
            lastHostId = hostId;
        }

        int listenFd = socSocket(AF_INET, SOCK_STREAM, 0);
        if(listenFd < 0)
        {
            logPrintf("socSocket failed: %d", listenFd);
            socketFailures++;
            svcSleepThread(2 * 1000 * 1000 * 1000LL);
            continue;
        }

        struct sockaddr_in saddr = { 0 };
        saddr.sin_family = AF_INET;
        saddr.sin_port = htons(STREAMER_PORT);
        saddr.sin_addr.s_addr = hostId;

        listenerStale = false;
        if(listenSndbuf != 0)
        {
            listenSndbufRes = socSetsockopt(listenFd, SOL_SOCKET, SO_SNDBUF, &listenSndbuf, sizeof(listenSndbuf));
            logPrintf("listen socket SO_SNDBUF %lu: %ld", (unsigned long)listenSndbuf, (long)listenSndbufRes);
        }
        if(socBind(listenFd, (struct sockaddr *)&saddr, sizeof(saddr)) != 0 ||
           socListen(listenFd, 1) != 0)
        {
            logPrintf("socBind/socListen failed (fd %d)", listenFd);
            socClose(listenFd);
            socketFailures++;
            svcSleepThread(2 * 1000 * 1000 * 1000LL);
            continue;
        }
        socketFailures = 0;

        streamerDiag.stage = 6;
        logPrintf("listening on port %u (fd %d)", (unsigned)STREAMER_PORT, listenFd);
        openDiscovery();
        openWeb(hostId);

        u32 generation = wakeGeneration;
        for(;;)
        {
            // Poll instead of blocking in accept: notice sleep, address changes and dead sockets
            if(wakeGeneration != generation)
            {
                logPrintf("listen loop: woke up, re-creating the socket");
                break;
            }
            if(serverOff())
                break;
            struct pollfd pfds[3] = { { .fd = listenFd, .events = POLLIN, .revents = 0 } };
            struct pollfd *discovery = NULL, *web = NULL;
            nfds_t count = 1;
            if(discoveryFd >= 0)
            {
                discovery = &pfds[count++];
                *discovery = (struct pollfd){ .fd = discoveryFd, .events = POLLIN, .revents = 0 };
            }
            if(webFd >= 0)
            {
                web = &pfds[count++];
                *web = (struct pollfd){ .fd = webFd, .events = POLLIN, .revents = 0 };
            }
            int r = socPoll(pfds, count, 1000);
            if(r < 0)
            {
                logPrintf("listen loop: poll failed: %d", r);
                break;
            }
            if(r == 0)
            {
                if((u32)socGethostid() != hostId)
                {
                    logPrintf("listen loop: address changed");
                    break;
                }
                continue;
            }
            if(pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL))
            {
                logPrintf("listen loop: socket error (revents %X)", (unsigned)pfds[0].revents);
                break;
            }
            if(discovery != NULL && discovery->revents != 0)
                answerDiscovery(false);
            if(web != NULL && (web->revents & (POLLERR | POLLHUP | POLLNVAL)))
            {
                logPrintf("web: socket error");
                closeWeb(); // until the listening sockets are created again
                web = NULL;
            }

            struct sockaddr_in peer;
            int ctrl;
            if(pfds[0].revents & POLLIN)
            {
                socklen_t peerLen = sizeof(peer);
                ctrl = socAccept(listenFd, (struct sockaddr *)&peer, &peerLen);
                if(ctrl < 0)
                {
                    logPrintf("socAccept failed: %d", ctrl);
                    break;
                }
            }
            else if(web != NULL && (web->revents & POLLIN))
            {
                ctrl = webAccept(webFd, hostId, false, &peer);
                if(ctrl < 0)
                    continue; // was only sent the page
            }
            else
                continue;

            logPrintf("client connected (fd %d)", ctrl);
            // Keep Wi-Fi in infrastructure mode while the client is connected
            // (ndm would otherwise switch to StreetPass when the lid closes,
            // and pause background services), and only then: without the
            // lock, StreetPass and local wireless keep working while idle.
            miniSocLockState();
            streamerSession(ctrl, &peer);
            miniSocUnlockState(false);
            logPrintf("client disconnected (fd %d)", ctrl);
            webSocketFd = -1;
            socClose(ctrl);
            if(listenerStale)
                break; // new send buffer size: re-create the listening socket
        }

        closeDiscovery();
        closeWeb();
        socClose(listenFd);
        svcSleepThread(1 * 1000 * 1000 * 1000LL);
    }
}

static void streamerThreadEntry(void *arg)
{
    (void)arg;
    setupThreadVars();
    streamerMain();
    svcExitThread();
}

int main(void)
{
    streamerDiag.stage = 2;

    s32 prio = 60;
    svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);

    // The real work runs on a thread with a static stack (like Rosalina's
    // threads), so the module's own entry stack can stay at 0x1000.
    Handle thread;
    if(R_FAILED(svcCreateThread(&thread, streamerThreadEntry, 0,
                                (u32 *)(streamerThreadStack + sizeof(streamerThreadStack)), prio, -2)))
        exitStreamer();

    streamerDiag.stage = 7; // main thread: worker started, now idle
    svcWaitSynchronization(thread, -1LL);
    exitStreamer();
    return 0;
}
