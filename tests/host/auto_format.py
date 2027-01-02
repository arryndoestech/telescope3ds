"""The automatic format of the top screen and the quality budget (the functions of streamer.c) on the PC, with a
simulated link and encoder: which format is used, and how often does it change?

  python3 tests/host/auto_format.py [--cc "gcc"]"""
import argparse, os, subprocess, tempfile
SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../module/source/streamer.c")
SHIM = r"""
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64; typedef int32_t s32;
#define SYSCLOCK_ARM11 268111856u
#define MAX_MCUS 375
#define NUM_UNITS 3
static double T; // seconds
static u64 svcGetSystemTick(void) { return (u64)((T + 5) * SYSCLOCK_ARM11); }
static void svcSleepThread(s32 ns) { (void)ns; }
static volatile u8 streamQuality[2] = { 85, 85 }, maxQuality[2] = { 85, 85 }, maxFps[2], autoMinQuality = 30, autoQuality = 2, streamScreens = 3;
static struct { u64 slotWaitTicks; } encoders[1];
"""
MAIN = r"""
static double rnd(double a, double b) { return a + (b - a) * rand() / RAND_MAX; }
// Link (bytes/s) and size of a JPEG+ image at quality 85, in the first and in the second half; the format wanted in
// most of the last minute of each half (1: H.264, -1: any): a short try of the other one is fine
static int run(const char *name, double l0, double l1, double s0, double s1, int wantEnd0, int wantEnd1, u32 most)
{
    srand(1); T = 0; memset(&autoTop, 0, sizeof(autoTop)); encoders[0].slotWaitTicks = 0; budgetReset(); linkRateSample(0, 0, true);
    double sendFree = 0, done[3] = { 0, 0, 0 }, nextTop = 0, nextBottom = 0, stall = rnd(0.5, 2.5), inH264 = 0, qSum = 0, last[2][2] = { { 0 } };
    u32 n = 0, top = 0; const double total = 240;
    while(T < total)
    {
        double link = T < total / 2 ? l0 : l1, size85 = (T < total / 2 ? s0 : s1) * rnd(.85, 1.15);
        if(done[n % 3] > T) { encoders[0].slotWaitTicks += (u64)((done[n % 3] - T) * SYSCLOCK_ARM11); T = done[n % 3]; }
        bool isTop = nextTop <= nextBottom;
        double due = isTop ? nextTop : nextBottom;
        if(due > T) T = due;
        u32 size; int q;
        if(isTop)
        {
            bool key = autoFormat(svcGetSystemTick());
            bool h = autoTop.h264;
            u32 kind = key ? BUDGET_FULL : h ? BUDGET_H264 : BUDGET_CODEC;
            q = budgetQuality(1, false, (u32)(T * 60), kind, 375);
            if(h && !key && q > AUTO_H264_MAX) q = AUTO_H264_MAX; // as codecFrame
            size = (u32)(size85 * (h ? .5 : 1) * (key ? 1.5 : 1) * relativeSize((u32)q) / 256);
            double t = h ? .0165 : .0085;
            budgetFrame(1, kind, 375, q, size);
            nextTop = nextTop + 1 / 60. > T ? nextTop + 1 / 60. : T; T += t;
            if(fmod(T, total / 2) > 60) last[T >= total / 2][h] += t;
            top++; qSum += q; if(h) inH264 += 1;
        }
        else
        {
            q = budgetQuality(0, false, (u32)(T * 30), BUDGET_H264, 300);
            size = 5000; budgetFrame(0, BUDGET_H264, 300, q, size);
            nextBottom = nextBottom + 1 / 30. > T ? nextBottom + 1 / 30. : T; T += .0115;
        }
        double start = sendFree > T ? sendFree : T;
        if(start > stall) { start += rnd(.02, .06); stall = start + rnd(.5, 2.5); }
        double dur = size / link + .0008;
        sendFree = start + dur; done[n++ % 3] = sendFree;
        linkRateSample(size, (u64)(dur * SYSCLOCK_ARM11), false);
    }
    int end0 = last[0][1] > last[0][0], end1 = last[1][1] > last[1][0];
    bool ok = (wantEnd0 < 0 || end0 == wantEnd0) && (wantEnd1 < 0 || end1 == wantEnd1) && autoTop.changes <= most;
    printf("%s %-34s top %2.0f fps, quality %2.0f, H.264 %3.0f%% of the images, %u changes\n", ok ? "ok  " : "FAIL", name,
           top / total, qSum / top, 100 * inH264 / top, autoTop.changes);
    return !ok;
}
int main(void)
{
    int bad = 0;
    bad += run("good link", 1.5e6, 1.5e6, 22000, 22000, 0, 0, 0);
    bad += run("very good link, hard scene", 2e6, 2e6, 35000, 35000, 0, 0, 0);
    bad += run("bad link", .6e6, .6e6, 25000, 25000, 1, -1, 10);
    bad += run("link becomes bad", 1.5e6, .6e6, 25000, 25000, 0, 1, 10);
    bad += run("link becomes good", .6e6, 1.8e6, 25000, 25000, 1, 0, 10);
    bad += run("calm scene, then hard, slow link", .8e6, .8e6, 9000, 30000, 0, 1, 10);
    bad += run("just at the limit", 1.0e6, 1.0e6, 27000, 27000, -1, -1, 10);
    bad += run("just at the limit 2", 1.1e6, 1.1e6, 25000, 25000, -1, -1, 10);
    return bad;
}
"""
p = argparse.ArgumentParser()
p.add_argument("--cc", default=os.environ.get("CC", "cc"))
src = open(SRC).read()
part = lambda a, b: src[src.index(a):src.index(b)]
code = part("#define LINK_RATE_START", "// Part u of the shared capture did not change") + part("#define AUTO_POOR", "static bool core0Wanted(void)")
with tempfile.TemporaryDirectory() as d:
    c, exe = os.path.join(d, "t.c"), os.path.join(d, "t")
    open(c, "w").write(SHIM + code + MAIN)
    subprocess.run([*p.parse_args().cc.split(), "-O2", "-Wall", c, "-o", exe, "-lm"], check=True)
    raise SystemExit(subprocess.run([exe], timeout=60).returncode)
