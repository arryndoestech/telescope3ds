// Copyright (c) 2026 arryndoestech
// withPm() follows 3ds-recorder, Copyright (c) 2026 BolgarMaxym97 (MIT, see docs/LICENSE-3ds-recorder.txt)
// SPDX-License-Identifier: GPL-3.0-or-later

/*
*   Telescope3DS: starter app for the screen streamer on an unmodified Luma3DS.
*
*   Luma loads /luma/sysmodules/<title ID>.cxi when the title is launched (option
*   "Enable loading external FIRMs and modules"), but nothing in the system
*   launches ours. This app contains the module, copies it to the SD card and
*   asks pm to launch it. The module then runs until it is stopped here or the
*   console is switched off; the app can be closed.
*/

#include <3ds.h>
#include <arpa/inet.h>
#include <malloc.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define MODULE_TID    0x0004013000006A02ULL
#define MODULE_ROMFS    "romfs:/telescope3ds.cxi"
#define MODULE_DIR      "sdmc:/luma/sysmodules"
#define MODULE_SD       MODULE_DIR "/0004013000006A02.cxi"
#define MODULE_TMP      MODULE_SD ".tmp"
#define LUMA_MIN        0x0D0000u // 13.0: major << 16 | minor << 8 | build
#define SOC_SIZE        0x100000

#define RED     "\x1b[31;1m"
#define GREEN   "\x1b[32;1m"
#define YELLOW  "\x1b[33;1m"
#define CYAN    "\x1b[36;1m"
#define PLAIN   "\x1b[0m"

Result svcControlService(u32 op, ...); // Luma

// ----------------------------------------------------------------------
// Luma

static u32 lumaVersion(void) // 0: not Luma
{
    s64 v = 0;
    return R_SUCCEEDED(svcGetSystemInfo(&v, 0x10000, 0)) ? (u32)v >> 8 : 0;
}

static bool lumaLoadsModules(void) // "Enable loading external FIRMs and modules"
{
    s64 config = 0;
    return R_SUCCEEDED(svcGetSystemInfo(&config, 0x10000, 3)) && (config & 2) != 0;
}

static bool lumaFromSd(void) // else it looks for modules in the console's memory (CTRNAND)
{
    s64 sd = 1;
    return R_FAILED(svcGetSystemInfo(&sd, 0x10000, 0x203)) || sd != 0;
}

// ----------------------------------------------------------------------
// The module's process

static bool isRunning(void)
{
    u32 pids[0x40];
    s32 count = 0;
    if(R_FAILED(svcGetProcessList(&count, pids, 0x40)))
        return false;
    bool found = false;
    for(s32 i = 0; i < count && !found; i++)
    {
        Handle h;
        s64 titleId = 0;
        if(R_FAILED(svcOpenProcess(&h, pids[i])))
            continue;
        found = R_SUCCEEDED(svcGetProcessInfo(&titleId, h, 0x10001)) && ((u64)titleId & ~0xF0000000ULL) == MODULE_TID;
        svcCloseHandle(h);
    }
    return found;
}

static bool waitRunning(bool running, u32 ms)
{
    for(u32 t = 0; t < ms; t += 100)
    {
        if(isRunning() == running)
            return true;
        svcSleepThread(100 * 1000 * 1000LL);
    }
    return isRunning() == running;
}

static Result launchModule(void)
{
    const FS_ProgramInfo info = { .programId = MODULE_TID, .mediaType = MEDIATYPE_NAND };
    return PMAPP_LaunchTitle(&info, 0);
}

// The module ends by itself within a few seconds. The time limit must be longer:
// after it pm kills the process, which must not happen while it has patched hid and ir.
static Result terminateModule(void)
{
    return PMAPP_TerminateTitle(MODULE_TID, 12 * 1000 * 1000 * 1000LL);
}

static Result withPm(Result (*func)(void))
{
    Result res = pmAppInit();
    if(R_SUCCEEDED(res))
    {
        res = func();
        pmAppExit();
        return res;
    }
    // No session left: Luma can lend us the one of another process
    Handle *session = pmAppGetSessionHandle();
    res = svcControlService(0 /* SERVICEOP_STEAL_CLIENT_SESSION */, session, "pm:app");
    if(R_SUCCEEDED(res))
    {
        res = func();
        svcCloseHandle(*session);
        *session = 0;
    }
    return res;
}

// ----------------------------------------------------------------------
// The module's file

static u8 *readFile(const char *path, size_t *size)
{
    FILE *f = fopen(path, "rb");
    if(f == NULL)
        return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    rewind(f);
    u8 *data = n > 0 ? malloc((size_t)n) : NULL;
    if(data != NULL && fread(data, 1, (size_t)n, f) != (size_t)n)
    {
        free(data);
        data = NULL;
    }
    fclose(f);
    *size = data != NULL ? (size_t)n : 0;
    return data;
}

static bool sameFile(const char *path, const u8 *data, size_t size)
{
    size_t n;
    u8 *other = readFile(path, &n);
    bool same = other != NULL && n == size && memcmp(other, data, size) == 0;
    free(other);
    return same;
}

typedef enum { FILE_MISSING, FILE_SAME, FILE_OTHER } FileState;

static FileState moduleFile(void)
{
    if(access(MODULE_SD, F_OK) != 0)
        return FILE_MISSING;
    size_t size;
    u8 *data = readFile(MODULE_ROMFS, &size);
    bool same = data != NULL && sameFile(MODULE_SD, data, size);
    free(data);
    return same ? FILE_SAME : FILE_OTHER;
}

// Written under another name and read back first: never a damaged module
static bool installModule(void)
{
    size_t size;
    u8 *data = readFile(MODULE_ROMFS, &size);
    if(data == NULL)
        return false;
    mkdir("sdmc:/luma", 0777);
    mkdir(MODULE_DIR, 0777);
    remove(MODULE_TMP);
    FILE *f = fopen(MODULE_TMP, "wb");
    bool ok = f != NULL && fwrite(data, 1, size, f) == size;
    if(f != NULL)
        ok = fclose(f) == 0 && ok;
    ok = ok && sameFile(MODULE_TMP, data, size);
    if(ok)
    {
        remove(MODULE_SD);
        ok = rename(MODULE_TMP, MODULE_SD) == 0;
    }
    if(!ok)
        remove(MODULE_TMP);
    free(data);
    return ok;
}

// ----------------------------------------------------------------------
// Screens

static PrintConsole top, bottom;
static char message[256];

static void say(const char *color, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void say(const char *color, const char *fmt, ...)
{
    char text[200];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    snprintf(message, sizeof(message), "%s%s" PLAIN, color, text);
}

static void draw(bool ready, bool running, bool busy, u32 ip)
{
    consoleSelect(&top);
    consoleClear();
    printf("\n " CYAN "Telescope3DS" PLAIN "\n\n");
    printf(" Streaming server: %s" PLAIN "\n\n", running ? GREEN "running" : YELLOW "stopped");
    if(running)
    {
        struct in_addr addr = { .s_addr = ip };
        if(ip != 0)
            printf(" On your computer:\n\n   python3 streaming.py\n\n"
                   " If it does not find this console, add:\n\n   --ip %s\n\n", inet_ntoa(addr));
        else
            printf(" Waiting for Wi-Fi...\n\n\n\n\n\n\n\n");
        printf(" You can close this app now. The server keeps\n"
               " running until you stop it here or switch the\n"
               " console off.\n\n"
               YELLOW " Anyone on the same Wi-Fi can watch and control\n"
               " this console while the server is running.\n" PLAIN);
    }
    printf("\n %s\n", message);

    consoleSelect(&bottom);
    consoleClear();
    printf("\n");
    if(busy)
        printf(" Please wait...\n");
    else
    {
        if(running || ready)
            printf(" A      %s the server\n", running ? "Stop" : "Start");
        else
            printf(" A      Try again\n");
        printf(" START  Close this app\n");
    }
    gfxFlushBuffers();
    gfxSwapBuffers();
    gspWaitForVBlank();
}

// ----------------------------------------------------------------------

static bool checkConsole(void)
{
    bool isNew = false;
    APT_CheckNew3DS(&isNew);
    u32 version = lumaVersion();
    if(!isNew)
        say(RED, "This only works on a New 3DS / New 2DS.");
    else if(version == 0)
        say(RED, "Luma3DS was not found.");
    else if(version < LUMA_MIN)
        say(RED, "Luma3DS is too old: please update it to\n version 13.0 or newer.");
    else if(!lumaFromSd())
        say(RED, "Luma3DS was started from the console's memory\n and does not use modules on the SD card.\n Copy boot.firm of Luma3DS to the SD card and\n restart.");
    else if(!lumaLoadsModules())
        say(RED, "Switch on the console while holding SELECT,\n turn on \"Enable loading external FIRMs and\n modules\", press START and come back.");
    else
        return true;
    return false;
}

static bool stopServer(void)
{
    say(PLAIN, "Stopping...");
    draw(true, true, true, 0);
    Result res = withPm(terminateModule);
    if(R_SUCCEEDED(res) && waitRunning(false, 15000))
    {
        say(PLAIN, "The server was stopped.");
        return true;
    }
    say(RED, "The server could not be stopped (%08lX).", (unsigned long)res);
    return false;
}

static void startServer(void)
{
    if(moduleFile() != FILE_SAME)
    {
        say(PLAIN, "Copying the module to the SD card...");
        draw(true, false, true, 0);
        if(!installModule())
        {
            say(RED, "The module could not be written to the SD card.\n Is the card full or write protected?");
            return;
        }
    }
    say(PLAIN, "Starting...");
    draw(true, false, true, 0);
    Result res = withPm(launchModule);
    if(R_FAILED(res) || !waitRunning(true, 3000))
    {
        say(RED, "The server could not be started (%08lX).", (unsigned long)res);
        return;
    }
    svcSleepThread(1000 * 1000 * 1000LL);
    if(isRunning())
        say(GREEN, "The server was started.");
    else
        say(RED, "The server started, but ended again.");
}

int main(void)
{
    gfxInitDefault();
    consoleInit(GFX_TOP, &top);
    consoleInit(GFX_BOTTOM, &bottom);
    Result romfsRes = romfsInit();
    u32 *socBuffer = memalign(0x1000, SOC_SIZE);
    bool soc = socBuffer != NULL && R_SUCCEEDED(socInit(socBuffer, SOC_SIZE));

    bool ready = false;
    if(R_FAILED(romfsRes))
        say(RED, "This app is damaged: please install it again.");
    else if((ready = checkConsole()))
    {
        // Opening the app is all it takes after switching the console on. A
        // module of another version that is running is replaced; one without a
        // file is built into a modified Luma and stays.
        bool running = isRunning();
        if(!running || moduleFile() != FILE_OTHER || stopServer())
            running = isRunning();
        if(!running)
            startServer();
        else
            say(PLAIN, "The server was already running.");
    }

    u32 frame = 0, lastIp = 0;
    bool running = isRunning(), redraw = true;
    while(aptMainLoop())
    {
        hidScanInput();
        u32 keys = hidKeysDown();
        if(keys & KEY_START)
            break;
        if((keys & KEY_A) && R_SUCCEEDED(romfsRes))
        {
            if(isRunning())
                stopServer();
            else if((ready = checkConsole()))
                startServer();
            redraw = true;
        }
        if(frame++ % 60 == 0 || redraw)
        {
            u32 ip = soc ? (u32)gethostid() : 0;
            if(ip == htonl(INADDR_LOOPBACK))
                ip = 0;
            bool now = isRunning();
            if(redraw || now != running || ip != lastIp)
                draw(ready, now, false, ip);
            running = now;
            lastIp = ip;
            redraw = false;
        }
        gspWaitForVBlank();
    }

    if(soc)
        socExit();
    free(socBuffer);
    romfsExit();
    gfxExit();
    return 0;
}
