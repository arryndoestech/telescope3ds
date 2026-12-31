// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "ui.h"

// 'first' is what the screens show at once, without a black picture before
bool screenInit(const UiState *first);
void screenFrameRate(float fps);
void screenExit(void);
void screenDraw(const UiState *state); // waits for the next frame
