// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>

// Finds the value (one character, '0' or '1') of "enable_external_firm_and_modules" in the
// text of Luma's config.ini. Returns its position, or -1 if it is not there exactly once.
long findModuleOption(const char *text, size_t size);
