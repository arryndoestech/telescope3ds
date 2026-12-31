// Part of remote_input.c, same license (GPL version 3 or later)
// SPDX-License-Identifier: GPL-3.0-or-later
// Remote control: the client's input is given to the console's input modules
// (hid: buttons, touch screen, circle pad; ir: C-stick, ZL, ZR).
#pragma once

#include <3ds/types.h>

typedef enum RemoteInputStatus {
    REMOTE_INPUT_OFF = 0,     // hid and ir are not patched
    REMOTE_INPUT_ACTIVE = 1,
    REMOTE_INPUT_BLOCKED = 2, // hid/ir cannot be patched, most likely because
                              // Rosalina's InputRedirection is switched on
} RemoteInputStatus;

extern volatile RemoteInputStatus remoteInputStatus;
extern volatile Result remoteInputResult; // of the last attempt to patch or restore hid and ir

Result remoteInputInit(s32 priority);
void remoteInputSet(const u32 in[5]);     // InputRedirection's format, see 0x35 in streamer.c
void remoteInputRelease(void);            // the client is gone
void remoteInputSetSleeping(bool sleeping);
void remoteInputShutdown(void);           // must be called before the process exits
