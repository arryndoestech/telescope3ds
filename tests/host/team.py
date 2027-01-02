"""Runs the work sharing of the streamer (teamTake, helperMain, teamRun) with real threads on the PC, with helpers
that are suspended at random: every job must run exactly once, and run() must not return before the last one.

  python3 tests/host/team.py [--cc "gcc"]"""
import argparse, os, re, subprocess, tempfile
SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../module/source/streamer.c")
SHIM = r"""
#define _GNU_SOURCE
#include <pthread.h>
#include <semaphore.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64; typedef int32_t s32; typedef volatile u32 vu32;
typedef struct { pthread_mutex_t m; pthread_cond_t c; bool set; } Event;
typedef Event *Handle;
#define NUM_HELPERS 2
#define CUR_THREAD_HANDLE NULL
static int svcWaitSynchronization(Handle e, int64_t ns) {
    struct timespec t; clock_gettime(CLOCK_REALTIME, &t);
    ns = ns < 0 ? 20000000000 : ns; t.tv_nsec += ns % 1000000000; t.tv_sec += ns / 1000000000 + t.tv_nsec / 1000000000; t.tv_nsec %= 1000000000;
    int r = 0;
    pthread_mutex_lock(&e->m);
    while(!e->set && r == 0) r = pthread_cond_timedwait(&e->c, &e->m, &t);
    if(e->set) r = 0;
    e->set = false;
    pthread_mutex_unlock(&e->m);
    return r;
}
static void svcSignalEvent(Handle e) { pthread_mutex_lock(&e->m); e->set = true; pthread_cond_signal(&e->c); pthread_mutex_unlock(&e->m); }
static u64 svcGetSystemTick(void) { return 0; }
static void svcGetThreadPriority(s32 *p, Handle h) { (void)h; *p = 60; }
static void svcSetThreadPriority(Handle h, s32 p) { (void)h; (void)p; }
static void setupThreadVars(void) {}
static void svcExitThread(void) {}
static void invalidateCapture(u8 *d, u32 n) { (void)d; (void)n; }
static vu32 core0Boosts;
static struct {
    Handle thread[NUM_HELPERS], start[NUM_HELPERS], finished;
    u32 numHelpers; volatile bool quit;
    void (*job)(void *, uint32_t); void *arg; u32 run, ticket, left;
    const u8 *fb; u32 fbSize, image; bool fbFromCpu; u64 frameWait;
} team;
"""
MAIN = r"""
typedef struct { u32 magic, done[8]; } Work;
static u32 bad;
static __thread unsigned seed;
static void job(void *arg, uint32_t i) {
    Work *w = arg;
    if(w->magic != 0x1234) __atomic_add_fetch(&bad, 1, __ATOMIC_RELAXED);
    if(seed == 0) seed = (unsigned)(uintptr_t)&seed | 1;
    u32 r = (u32)rand_r(&seed);
    if(r % 2000 == 0) { struct timespec t = { 0, 17000000 }; nanosleep(&t, NULL); } // lost its core to the game
    else for(volatile u32 k = r % 400; k > 0; k--);
    __atomic_add_fetch(&w->done[i], 1, __ATOMIC_RELAXED);
}
static void *entry(void *a) { helperMain(a); return NULL; }
int main(void) {
    static Event ev[3]; pthread_t t[2];
    for(int i = 0; i < 3; i++) { pthread_mutex_init(&ev[i].m, NULL); pthread_cond_init(&ev[i].c, NULL); }
    team.start[0] = &ev[0]; team.start[1] = &ev[1]; team.finished = &ev[2]; team.numHelpers = 2;
    for(uintptr_t i = 0; i < 2; i++) pthread_create(&t[i], NULL, entry, (void *)i);
    const u32 runs = 100000;
    for(u32 k = 0; k < runs; k++) {
        u32 n = 1 + k % 6;
        Work w = { .magic = 0x1234 };
        if(k % 3 == 0) __atomic_add_fetch(&team.image, 1, __ATOMIC_RELEASE);
        teamRun(NULL, job, &w, n);
        for(u32 i = 0; i < 8; i++) if(w.done[i] != (i < n)) bad++;
        memset(&w, 0, sizeof(w)); // a job still running would notice
    }
    team.quit = true;
    for(int i = 0; i < 2; i++) { svcSignalEvent(team.start[i]); pthread_join(t[i], NULL); }
    printf("%u runs, %u errors, %u late helpers\n", runs, bad, core0Boosts);
    return bad != 0;
}
"""
p = argparse.ArgumentParser()
p.add_argument("--cc", default=os.environ.get("CC", "cc"))
src = open(SRC).read()
code = src[src.index("static s32 teamTake(void)"):src.index("static void stopTeam(void)")].replace("u32 me = (u32)arg", "u32 me = (u32)(uintptr_t)arg")
with tempfile.TemporaryDirectory() as d:
    c, exe = os.path.join(d, "t.c"), os.path.join(d, "t")
    open(c, "w").write(SHIM + code + MAIN)
    subprocess.run([*p.parse_args().cc.split(), "-O2", "-Wall", "-pthread", c, "-o", exe], check=True)
    raise SystemExit(subprocess.run([exe], timeout=90).returncode)
