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
#include <dirent.h>
#include <malloc.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "luma_config.h"
#include "screen.h"

#define MODULE_TID    0x0004013000006A02ULL
#define MODULE_ROMFS    "romfs:/telescope3ds.cxi"
#define MODULE_DIR      "sdmc:/luma/sysmodules"
#define MODULE_SD       MODULE_DIR "/0004013000006A02.cxi"
#define LUMA_CONFIG     "sdmc:/luma/config.ini"
#define MODULE_TMP      MODULE_SD ".tmp"
#define LUMA_MIN        0x0D0000u // 13.0: major << 16 | minor << 8 | build
#define SOC_SIZE        0x100000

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
// Luma's option "Enable loading external FIRMs and modules"

// The option also makes Luma use system files that may lie on the card since
// years: an old one can keep the console from starting. Returns the first one.
static bool findForeignFiles(char *path, size_t size)
{
    static const char *const firms[] = { "native.firm", "twl.firm", "agb.firm", "safe.firm", "sysupdater.firm" };
    for(size_t i = 0; i < sizeof(firms) / sizeof(firms[0]); i++)
    {
        snprintf(path, size, "sdmc:/luma/%s", firms[i]);
        if(access(path, F_OK) == 0)
            return true;
    }
    bool found = false;
    DIR *dir = opendir(MODULE_DIR);
    for(struct dirent *e; dir != NULL && !found && (e = readdir(dir)) != NULL;)
    {
        size_t n = strlen(e->d_name);
        found = n > 4 && strcasecmp(e->d_name + n - 4, ".cxi") == 0 && strcasecmp(e->d_name, "0004013000006A02.cxi") != 0;
        if(found)
            snprintf(path, size, MODULE_DIR "/%.60s", e->d_name);
    }
    if(dir != NULL)
        closedir(dir);
    return found;
}

// Changes one character in place: the file is never missing or half written
static bool turnOnModuleOption(void)
{
    size_t size;
    u8 *text = readFile(LUMA_CONFIG, &size);
    long pos = text != NULL ? findModuleOption((const char *)text, size) : -1;
    bool ok = pos >= 0;
    if(ok && text[pos] != '1') // else it was turned on already, only the restart is missing
    {
        text[pos] = '1';
        FILE *f = fopen(LUMA_CONFIG, "r+b");
        ok = f != NULL && fseek(f, pos, SEEK_SET) == 0 && fputc('1', f) == '1';
        if(f != NULL)
            ok = fclose(f) == 0 && ok;
        ok = ok && sameFile(LUMA_CONFIG, text, size);
    }
    free(text);
    return ok;
}

// ----------------------------------------------------------------------
// Shared by the main thread, which draws, and the job in the background

static LightLock lock; // for note
static Note note;
static volatile bool busy;
static u32 *socBuffer;
static bool ready, offerOption, damaged, online; // only changed by the job

static void say(NoteKind kind, const char *heading, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

static void say(NoteKind kind, const char *heading, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    LightLock_Lock(&lock);
    note.kind = kind;
    snprintf(note.heading, sizeof(note.heading), "%s", heading);
    vsnprintf(note.text, sizeof(note.text), fmt, args);
    LightLock_Unlock(&lock);
    va_end(args);
}

// ----------------------------------------------------------------------

static bool checkConsole(void)
{
    char path[128];
    offerOption = false;
    bool isNew = false;
    APT_CheckNew3DS(&isNew);
    u32 version = lumaVersion();
    if(!isNew)
        say(NOTE_ERROR, "Console not supported", "Telescope3DS only works on a New 3DS or New 2DS.");
    else if(version == 0)
        say(NOTE_ERROR, "Luma3DS was not found", "Telescope3DS needs Luma3DS 13.0 or newer.");
    else if(version < LUMA_MIN)
        say(NOTE_ERROR, "Luma3DS is too old", "Please update it to version 13.0 or newer.");
    else if(!lumaFromSd())
        say(NOTE_ERROR, "Luma3DS ignores the SD card", "It was started from the console's memory and does not load modules from the SD card. "
            "Copy boot.firm of Luma3DS to the SD card and restart.");
    else if(!lumaLoadsModules() && findForeignFiles(path, sizeof(path)))
        say(NOTE_ERROR, "An option of Luma3DS is off", "\"Enable loading external FIRMs and modules\" would also load this file, which may be outdated:\n%s\n"
            "If you don't need it, delete or rename it and press A.", path + strlen("sdmc:"));
    else if(!lumaLoadsModules())
    {
        offerOption = true;
        say(NOTE_WARNING, "An option of Luma3DS is off", "\"Enable loading external FIRMs and modules\" is needed. Press X to turn it on and restart, "
            "then open this app again.");
    }
    else
        return true;
    return false;
}

static void turnOnAndRestart(void)
{
    char path[128];
    if(findForeignFiles(path, sizeof(path)) || !turnOnModuleOption())
    {
        offerOption = false;
        say(NOTE_ERROR, "The option could not be changed", "Please do it yourself: hold SELECT while switching the console on, turn on "
            "\"Enable loading external FIRMs and modules\" and press START.");
        return;
    }
    say(NOTE_INFO, "The option is on", "Restarting the console. Then open this app again.");
    svcSleepThread(2000 * 1000 * 1000LL);
    Result res = APT_HardwareResetAsync();
    if(R_SUCCEEDED(res))
        svcSleepThread(10 * 1000 * 1000 * 1000LL); // the restart comes meanwhile
    offerOption = false;
    say(NOTE_WARNING, "The option is on", "Please switch the console off and on again, then open this app.");
}

static bool stopServer(void)
{
    say(NOTE_INFO, "Stopping the server", "This takes a few seconds.");
    Result res = withPm(terminateModule);
    if(R_SUCCEEDED(res) && waitRunning(false, 15000))
    {
        say(NOTE_INFO, "The server is stopped", "Press A to start it again.");
        return true;
    }
    say(NOTE_ERROR, "The server could not be stopped", "Error %08lX. Switching the console off stops it, too.", (unsigned long)res);
    return false;
}

static void startServer(void)
{
    say(NOTE_INFO, "Starting the server", " ");
    if(moduleFile() != FILE_SAME)
    {
        say(NOTE_INFO, "Starting the server", "Copying the module to the SD card...");
        if(!installModule())
        {
            say(NOTE_ERROR, "The SD card could not be written", "The module could not be copied. Is the card full or write protected?");
            return;
        }
    }
    Result res = withPm(launchModule);
    if(R_FAILED(res) || !waitRunning(true, 3000))
    {
        say(NOTE_ERROR, "The server could not be started", "Error %08lX.", (unsigned long)res);
        return;
    }
    svcSleepThread(1000 * 1000 * 1000LL);
    if(isRunning())
        say(NOTE_INFO, "The server is running", " ");
    else
        say(NOTE_ERROR, "The server ended again", "It was started, but did not keep running.");
}

// ----------------------------------------------------------------------
// Jobs: they take up to some seconds, and the screens go on meanwhile

static void openJob(void)
{
    damaged = R_FAILED(romfsInit());
    if(damaged)
    {
        say(NOTE_ERROR, "This app is damaged", "Please install it again.");
        return;
    }
    socBuffer = memalign(0x1000, SOC_SIZE);
    online = socBuffer != NULL && R_SUCCEEDED(socInit(socBuffer, SOC_SIZE));
    ready = checkConsole();
    if(!ready)
        return;
    // Opening the app is all it takes after switching the console on. A
    // module of another version that is running is replaced; one without a
    // file is built into a modified Luma and stays.
    bool running = isRunning();
    if(!running || moduleFile() != FILE_OTHER || stopServer())
        running = isRunning();
    if(!running)
        startServer();
}

static void serverJob(void)
{
    if(isRunning())
        stopServer();
    else if((ready = checkConsole()))
        startServer();
}

static void jobThread(void *job)
{
    ((void (*)(void))job)();
    busy = false;
}

static Thread jobHandle;

static void endJob(void)
{
    if(jobHandle == NULL)
        return;
    threadJoin(jobHandle, U64_MAX);
    threadFree(jobHandle);
    jobHandle = NULL;
}

static void startJob(void (*job)(void))
{
    endJob();
    busy = true;
    jobHandle = threadCreate(jobThread, (void *)job, 0x8000, 0x31, -2, false);
    if(jobHandle == NULL) // then the screens stand still
        jobThread((void *)job);
}

int main(void)
{
    LightLock_Init(&lock);
    static UiState ui = { .busy = true };
    bool screen = screenInit(&ui), wasBusy = false; // before all else, so that there is no gap after the logo
    say(NOTE_INFO, "One moment", " ");
    startJob(openJob);

    u32 loops = 0;
    while(screen && aptMainLoop())
    {
        hidScanInput();
        u32 keys = hidKeysDown();
        ui.busy = busy;
        if(loops++ % 15 == 0 || ui.busy != wasBusy)
        {
            struct in_addr addr = { .s_addr = online ? (u32)gethostid() : 0 };
            bool connected = addr.s_addr != 0 && addr.s_addr != htonl(INADDR_LOOPBACK);
            snprintf(ui.ip, sizeof(ui.ip), "%s", connected ? inet_ntoa(addr) : "");
            ui.running = isRunning();
        }
        wasBusy = ui.busy;
        if(!ui.busy)
        {
            ui.ready = ready;
            ui.offerOption = offerOption;
        }
        LightLock_Lock(&lock);
        ui.note = note;
        LightLock_Unlock(&lock);

        // A button on the touch screen counts when the pen leaves it
        Action action = ACTION_NONE;
        if(hidKeysHeld() & KEY_TOUCH)
        {
            touchPosition pos;
            hidTouchRead(&pos);
            Action under = uiButtonAt(&ui, pos.px, pos.py);
            ui.pressed = (keys & KEY_TOUCH) || under == ui.pressed ? under : ACTION_NONE;
        }
        else
        {
            action = ui.pressed;
            ui.pressed = ACTION_NONE;
        }
        if(keys & KEY_A)
            action = ACTION_SERVER;
        else if(keys & KEY_X)
            action = ACTION_OPTION;
        else if(keys & (KEY_B | KEY_START))
            action = ACTION_CLOSE;

        if(!ui.busy)
        {
            if(action == ACTION_CLOSE)
                break;
            if(action == ACTION_SERVER && !damaged)
                startJob(serverJob);
            else if(action == ACTION_OPTION && ui.offerOption && !ui.running)
                startJob(turnOnAndRestart);
        }
        screenDraw(&ui);
        // 60 pictures per second for the start, then 30: enough, and leaves more of the Wi-Fi to the stream
        if(ui.frame == 180)
            screenFrameRate(30);
        ui.frame += ui.frame < 180 ? 1 : 2;
    }

    endJob();
    if(online)
        socExit();
    free(socBuffer);
    romfsExit();
    screenExit();
    return 0;
}
