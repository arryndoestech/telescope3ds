// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

// What the two screens show; does not use the console's libraries
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { NOTE_INFO, NOTE_WARNING, NOTE_ERROR } NoteKind;

typedef struct
{
    NoteKind kind;
    char heading[64];
    char text[400];
} Note;

typedef enum { ACTION_NONE, ACTION_SERVER, ACTION_OPTION, ACTION_CLOSE } Action;

typedef struct
{
    bool running;
    bool ready;       // everything the server needs is there
    bool offerOption; // only Luma's option is missing, and the app can turn it on
    bool busy;
    char ip[16];      // empty without Wi-Fi
    Note note;
    Action pressed;   // the button under the pen
    uint32_t frame;   // 60 per second, also if fewer are drawn
} UiState;

void uiDrawTop(const UiState *state);
void uiDrawBottom(const UiState *state);
Action uiButtonAt(const UiState *state, int x, int y);
