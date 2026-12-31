/*
*   This file is part of Luma3DS
*   Copyright (C) 2016-2020 Aurora Wright, TuxSH
*
*   This program is free software: you can redistribute it and/or modify
*   it under the terms of the GNU General Public License as published by
*   the Free Software Foundation, either version 3 of the License, or
*   (at your option) any later version.
*
*   This program is distributed in the hope that it will be useful,
*   but WITHOUT ANY WARRANTY; without even the implied warranty of
*   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
*   GNU General Public License for more details.
*
*   You should have received a copy of the GNU General Public License
*   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*
*   Additional Terms 7.b and 7.c of GPLv3 apply to this file:
*       * Requiring preservation of specified reasonable legal notices or
*         author attributions in that material or in the Appropriate Legal
*         Notices displayed by works containing it.
*       * Prohibiting misrepresentation of the origin of that material,
*         or requiring that modified versions of such material be marked in
*         reasonable ways as different from the original version.
*/

// Based on Rosalina's input_redirection.c. Differences:
// - No socket: the input comes over the streamer's connection. hid and ir are
//   only patched while a client sends input.
// - Everything is checked before anything is written: if a place holds neither
//   the original code nor ours, somebody else (InputRedirection) patched it.
// - This process can exit while hid and ir go on, so no thread of theirs may
//   sleep in our memory, and all patches are removed before.

#include <3ds.h>
#include <string.h>
#include "csvc.h"
#include "remote_input.h"

#define PA_PTR(addr)        ((void *)((u32)(addr) | 1u << 31))
#define PA_FROM_VA_PTR(va)  PA_PTR(svcConvertVAToPA((const void *)(va), false))

#define HID_MAP_ADDR    0x00100000u
#define IR_MAP_ADDR     0x00800000u
#define MAX_MAP_SIZE    0x00700000u

#define ERR_NOT_FOUND   ((Result)-1) // a module or its original code was not found
#define ERR_MODIFIED    ((Result)-2) // found earlier, but not the original code any more

#define STALL_TICKS     SYSCLOCK_ARM11 // no message for so long: release everything

volatile RemoteInputStatus remoteInputStatus;
volatile Result remoteInputResult;

void hidCodePatchFunc(void);
void irCodePatchFunc(void);
void irSyncPatchFunc(void);

// Read by the hooks in hid and ir. Only accessed by physical address (uncached)
// here too, and aligned so that it does not cross a page.
static struct {
    u32 hid[8]; // local hid, tsrd, cprd, tswr, cpwr, remote hid, touch, circle pad
    u32 ir;     // C-stick, ZL, ZR
} CTR_ALIGN(64) inputData;

static const u32 neutralInput[5] = { 0x00000FFF, 0x02000000, 0x007FF7FF, 0x80800081, 0 };

// ----------------------------------------------------------------------
// Patches

enum { MODULE_HID, MODULE_IR, NUM_MODULES };

typedef struct Module {
    const char *name;
    u32 mapAddr;
    u32 startAddr, size;
    bool mapped;
} Module;

typedef struct Patch {
    u32 module;
    u32 count;     // words
    u32 offset;    // bytes, from the start of the module
    u32 original[5];
    u32 ours[5];
} Patch;

// The hook around ir's read of the C-stick/ZL/ZR stays a little longer than the
// rest. Otherwise ir does one more read when the others are gone, takes the
// data of the idle device for a held C-stick and keeps it until the next real
// C-stick/ZL/ZR input. The hook replaces that data by a neutral state.
enum { PATCH_HID_REG1, PATCH_HID_REG2, PATCH_HID_CODE, PATCH_IR_SYNC, PATCH_IR_FLAG, PATCH_IR_READ, NUM_PATCHES };
#define PATCHES_ALL     ((1u << NUM_PATCHES) - 1)
#define PATCHES_READ    (1u << PATCH_IR_READ)
#define PATCHES_MAIN    (PATCHES_ALL & ~PATCHES_READ)

static Module modules[NUM_MODULES] = {
    { .name = "hid", .mapAddr = HID_MAP_ADDR },
    { .name = "ir",  .mapAddr = IR_MAP_ADDR },
};
static Patch patches[NUM_PATCHES];
static bool patchesLocated;
static u32 installedPatches; // mask

static Result openProcessByName(const char *name, Handle *out)
{
    u32 pids[0x40];
    s32 count = 0;
    Result res = svcGetProcessList(&count, pids, 0x40);
    if(R_FAILED(res))
        return res;

    for(s32 i = 0; i < count; i++)
    {
        Handle h;
        if(R_FAILED(svcOpenProcess(&h, pids[i])))
            continue;
        s64 info = 0;
        char procName[9] = { 0 };
        svcGetProcessInfo(&info, h, 0x10000);
        memcpy(procName, &info, 8);
        if(strcmp(procName, name) == 0)
        {
            *out = h;
            return 0;
        }
        svcCloseHandle(h);
    }
    return ERR_NOT_FOUND;
}

static Result mapModule(Module *m)
{
    Handle h;
    Result res = openProcessByName(m->name, &h);
    if(R_FAILED(res))
        return res;

    // .text, .rodata, .data + .bss (rounded sizes): contiguous, in this order
    s64 text = 0, rodata = 0, data = 0, start = 0;
    svcGetProcessInfo(&text, h, 0x10002);
    svcGetProcessInfo(&rodata, h, 0x10003);
    svcGetProcessInfo(&data, h, 0x10004);
    svcGetProcessInfo(&start, h, 0x10005);
    m->startAddr = (u32)start;
    m->size = (u32)(text + rodata + data);

    if(m->size == 0 || m->size > MAX_MAP_SIZE)
        res = ERR_NOT_FOUND;
    else
        res = svcMapProcessMemoryEx(CUR_PROCESS_HANDLE, m->mapAddr, h, m->startAddr, m->size, 0);
    m->mapped = R_SUCCEEDED(res);
    svcCloseHandle(h);
    return res;
}

static void unmapModules(void)
{
    for(u32 i = 0; i < NUM_MODULES; i++)
    {
        if(modules[i].mapped)
            svcUnmapProcessMemoryEx(CUR_PROCESS_HANDLE, modules[i].mapAddr, modules[i].size);
        modules[i].mapped = false;
    }
}

static Result mapModules(void)
{
    Result res = 0;
    for(u32 i = 0; i < NUM_MODULES && R_SUCCEEDED(res); i++)
        res = mapModule(&modules[i]);
    if(R_FAILED(res))
        unmapModules();
    return res;
}

static u32 *patchAddr(const Patch *p)
{
    return (u32 *)(modules[p->module].mapAddr + p->offset);
}

// Finds the words of `pattern` in the module, from byte offset `from` on
static bool findCode(u32 *offset, u32 module, u32 from, const u32 *pattern, u32 count)
{
    const Module *m = &modules[module];
    for(u32 off = from; off + count * 4 <= m->size; off += 4)
    {
        const u32 *code = (const u32 *)(m->mapAddr + off);
        if(code[0] == pattern[0] && memcmp(code, pattern, count * 4) == 0)
        {
            *offset = off;
            return true;
        }
    }
    return false;
}

static void preparePatch(u32 id, u32 module, u32 offset, u32 count, const u32 *ours)
{
    Patch *p = &patches[id];
    p->module = module;
    p->offset = offset;
    p->count = count;
    memcpy(p->original, patchAddr(p), count * 4);
    memcpy(p->ours, ours, count * 4);
}

// The modules must be mapped and not patched
static Result locatePatches(void)
{
    static const u32 hidRegisterAndValue[] = { 0x1EC46000, 0x4001 };
    static const u32 hidCode[] = {
        0xE92D4070, // push {r4-r6, lr}
        0xE1A05001, // mov  r5, r1
        0xEE1D4F70, // mrc  p15, 0, r4, c13, c0, 3
        0xE3A01801, // mov  r1, #0x10000
        0xE5A41080, // str  r1, [r4,#0x80]!
    };
    static const u32 irReadCode[] = {
        0xE5940000, // ldr r0, [r4]
        0xE1A01005, // mov r1, r5
        0xE3A03005, // mov r3, #5
        0xE3A02011, // mov r2, #17
    };              // bl i2c_read_raw
    static const u32 irSyncCode[] = {
        0xEF000024, // svc 0x24 (WaitSynchronization)
        0xE1B01FA0, // movs r1, r0, lsr#31
        0xE1A0A000, // mov r10, r0
    };
    static const u32 irFlagCode[] = {
        0xE3550000, // cmp r5, #0
        0xE3A0B080, // mov r11, #0x80
    };

    u32 reg1, reg2, code, read, sync, flag;
    if(!findCode(&reg1, MODULE_HID, 0, hidRegisterAndValue, 2) ||
       !findCode(&reg2, MODULE_HID, reg1 + 8, hidRegisterAndValue, 2) ||
       !findCode(&code, MODULE_HID, 0, hidCode, 5) ||
       !findCode(&read, MODULE_IR, 0, irReadCode, 4) ||
       !findCode(&sync, MODULE_IR, 0, irSyncCode, 3) ||
       !findCode(&flag, MODULE_IR, 0, irFlagCode, 2))
        return ERR_NOT_FOUND;

    u32 branch = *(const u32 *)(modules[MODULE_IR].mapAddr + read + 16);
    if((branch & 0xFF000000) != 0xEB000000) // bl
        return ERR_NOT_FOUND;

    u32 hidData = (u32)PA_FROM_VA_PTR(inputData.hid);

    const u32 hidHook[] = {
        0xE59F3004, // ldr r3,  [pc, #4]
        0xE59FC004, // ldr r12, [pc, #4]
        0xE12FFF1C, // bx  r12
        hidData,
        (u32)PA_FROM_VA_PTR(hidCodePatchFunc),
    };
    preparePatch(PATCH_HID_REG1, MODULE_HID, reg1, 1, &hidData);
    preparePatch(PATCH_HID_REG2, MODULE_HID, reg2, 1, &hidData);
    preparePatch(PATCH_HID_CODE, MODULE_HID, code, 5, hidHook);

    // ir's function that reads the device, and the data to replace: words 2 and 3 of the hook
    u32 *readHookCode = (u32 *)PA_FROM_VA_PTR(irCodePatchFunc);
    u32 branchOffset = (u32)((s32)(branch << 8) >> 6);
    readHookCode[2] = modules[MODULE_IR].startAddr + read + 16 + 8 + branchOffset;
    readHookCode[3] = (u32)PA_FROM_VA_PTR(&inputData.ir);

    const u32 irReadHook[] = {
        0xE5940000, // ldr r0, [r4]
        0xE1A01005, // mov r1, r5
        0xE59FC000, // ldr r12, [pc] (actually +8)
        0xE12FFF3C, // blx r12 (the hook skips the next word when it returns)
        (u32)readHookCode,
    };
    preparePatch(PATCH_IR_READ, MODULE_IR, read, 5, irReadHook);

    // The wait for the device stays (it paces ir's thread), but always succeeds
    u32 *syncHookCode = (u32 *)PA_FROM_VA_PTR(irSyncPatchFunc);
    syncHookCode[4] = modules[MODULE_IR].startAddr + sync + 12;
    const u32 irSyncHook[] = {
        0xE51FF004, // ldr pc, [pc, #-4]
        (u32)syncHookCode,
    };
    preparePatch(PATCH_IR_SYNC, MODULE_IR, sync + 4, 2, irSyncHook);

    // This NOPs out a flag check in ir:user's CPP emulation
    const u32 irFlagHook = 0xE3150000; // tst r5, #0
    preparePatch(PATCH_IR_FLAG, MODULE_IR, flag, 1, &irFlagHook);

    patchesLocated = true;
    return 0;
}

// Installs or removes the patches of the mask that are not/are installed: all or none
static Result changePatches(u32 mask, bool install)
{
    mask &= install ? ~installedPatches : installedPatches;
    if(mask == 0)
        return 0;

    Result res = mapModules();
    if(R_FAILED(res))
        return res;

    if(!patchesLocated)
        res = locatePatches();

    for(u32 i = 0; i < NUM_PATCHES && R_SUCCEEDED(res); i++)
    {
        if(!(mask & (1u << i)))
            continue;
        const Patch *p = &patches[i];
        if(memcmp(patchAddr(p), install ? p->original : p->ours, p->count * 4) != 0)
        {
            if(install)
                res = ERR_MODIFIED;
            else
            {
                // Overwritten by somebody else meanwhile: no longer ours to restore
                mask &= ~(1u << i);
                installedPatches &= ~(1u << i);
            }
        }
    }

    if(R_SUCCEEDED(res))
    {
        svcKernelSetState(0x10000, 4); // pause hid and ir
        for(u32 i = 0; i < NUM_PATCHES; i++)
        {
            const Patch *p = &patches[i];
            if(mask & (1u << i))
                memcpy(patchAddr(p), install ? p->ours : p->original, p->count * 4);
        }
        unmapModules(); // flushes the data cache
        svcInvalidateEntireInstructionCache();
        svcKernelSetState(0x10000, 4);
        installedPatches = install ? installedPatches | mask : installedPatches & ~mask;
    }
    else
        unmapModules();
    return res;
}

// ----------------------------------------------------------------------
// State, protected by the lock

static LightLock lock = 1; // unlocked
static LightEvent event;
static bool wanted, sleeping, stopping, released = true;
static bool everPatched;
static u32 input[5];
static u64 lastMessage, removeTime;
static u8 CTR_ALIGN(8) threadStack[0x2000];

static bool isActive(void)
{
    return (installedPatches & PATCHES_MAIN) != 0;
}

static void applySpecialButtons(u32 buttons)
{
    static u32 oldButtons;
    u32 old = oldButtons;
    oldButtons = buttons;

    if(!(old & 1) && (buttons & 1)) // HOME button pressed
        srvPublishToSubscriber(0x204, 0);
    else if((old & 1) && !(buttons & 1)) // HOME button released
        srvPublishToSubscriber(0x205, 0);

    if(!(old & 2) && (buttons & 2)) // POWER button pressed
        srvPublishToSubscriber(0x202, 0);

    if(!(old & 4) && (buttons & 4)) // POWER button held long
        srvPublishToSubscriber(0x203, 0);
}

static void writeInput(const u32 in[5])
{
    vu32 *hid = (vu32 *)PA_FROM_VA_PTR(inputData.hid);
    vu32 *ir = (vu32 *)PA_FROM_VA_PTR(&inputData.ir);
    for(u32 i = 0; i < 3; i++)
        hid[5 + i] = in[i];
    *ir = in[3];
    __dsb();
    applySpecialButtons(in[4]);
}

static bool canPatch(void)
{
    // ir:rst (C-stick, ZL, ZR) comes up some time after boot
    bool registered = false;
    return R_SUCCEEDED(srvIsServiceRegistered(&registered, "ir:rst")) && registered;
}

static void removeMainPatches(void)
{
    if(!isActive())
        return;
    writeInput(neutralInput);
    released = true;
    remoteInputResult = changePatches(PATCHES_MAIN, false);
    removeTime = svcGetSystemTick();
}

static void update(void)
{
    if(sleeping) // hands off hid and ir while the system goes to sleep or wakes up
        return;
    u64 now = svcGetSystemTick();
    bool stalled = now - lastMessage > STALL_TICKS;

    if(wanted)
    {
        if(!isActive())
        {
            // Blocked: try again while the client sends something
            if(stalled || !canPatch())
                return;
            everPatched = true;
            remoteInputResult = changePatches(PATCHES_ALL, true);
            remoteInputStatus = isActive() ? REMOTE_INPUT_ACTIVE : REMOTE_INPUT_BLOCKED;
            if(isActive())
            {
                writeInput(input);
                released = false;
            }
        }
        else if(!released && stalled)
        {
            writeInput(neutralInput); // connection stalled: don't keep buttons held
            released = true;
        }
        return;
    }

    if(isActive())
        removeMainPatches();
    else if(installedPatches != 0 && now - removeTime > SYSCLOCK_ARM11) // ir's last read is over
        remoteInputResult = changePatches(PATCHES_READ, false);
    if(!isActive())
        remoteInputStatus = REMOTE_INPUT_OFF;
}

static void threadMain(void *arg)
{
    (void)arg;
    for(;;)
    {
        LightLock_Lock(&lock);
        if(!stopping)
            update();
        bool idle = stopping || sleeping || (installedPatches == 0 && !wanted);
        LightLock_Unlock(&lock);

        // Nothing to do without a client: no wakeups at all then
        if(idle)
            LightEvent_Wait(&event);
        else
            LightEvent_WaitTimeout(&event, 100 * 1000 * 1000LL);
    }
}

Result remoteInputInit(s32 priority)
{
    // The hooks read this: write it out of the cache's way before they are installed
    static const u32 initialHid[8] = { 0x00000FFF, 0x02000000, 0x007FF7FF, 0, 0, 0x00000FFF, 0x02000000, 0x007FF7FF };
    vu32 *hid = (vu32 *)PA_FROM_VA_PTR(inputData.hid);
    for(u32 i = 0; i < 8; i++)
        hid[i] = initialHid[i];
    *(vu32 *)PA_FROM_VA_PTR(&inputData.ir) = neutralInput[3];

    LightEvent_Init(&event, RESET_ONESHOT);
    Handle thread;
    Result res = svcCreateThread(&thread, threadMain, 0, (u32 *)(threadStack + sizeof(threadStack)), priority, -2);
    if(R_SUCCEEDED(res))
        svcCloseHandle(thread);
    return res;
}

void remoteInputSet(const u32 in[5])
{
    LightLock_Lock(&lock);
    if(sleeping || stopping) // after waking up only a new message starts it again
    {
        LightLock_Unlock(&lock);
        return;
    }
    memcpy(input, in, sizeof(input));
    lastMessage = svcGetSystemTick();
    wanted = true;
    bool active = isActive();
    if(active)
    {
        writeInput(input);
        released = false;
    }
    LightLock_Unlock(&lock);
    if(!active)
        LightEvent_Signal(&event); // patching takes a moment: not on the sender's thread
}

void remoteInputRelease(void)
{
    LightLock_Lock(&lock);
    wanted = false;
    LightLock_Unlock(&lock);
    LightEvent_Signal(&event);
}

void remoteInputSetSleeping(bool isSleeping)
{
    LightLock_Lock(&lock);
    if(isSleeping && !sleeping)
    {
        // The caller tells the system when it may sleep: done when we return
        wanted = false;
        removeMainPatches();
        remoteInputStatus = REMOTE_INPUT_OFF;
    }
    sleeping = isSleeping;
    removeTime = svcGetSystemTick(); // the read hook goes 1 s after waking up
    LightLock_Unlock(&lock);
    LightEvent_Signal(&event);
}

void remoteInputShutdown(void)
{
    LightLock_Lock(&lock);
    stopping = true; // nothing is installed any more from here on
    if(isActive())
        writeInput(neutralInput);
    remoteInputResult = changePatches(PATCHES_ALL, false);
    bool wait = everPatched;
    LightLock_Unlock(&lock);

    // hid or ir may just be running one of the hooks: let them return before
    // this memory is freed
    if(wait)
        svcSleepThread(50 * 1000 * 1000LL);
}
