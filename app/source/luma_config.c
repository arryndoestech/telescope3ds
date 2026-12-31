// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

#include <stdbool.h>
#include <string.h>
#include "luma_config.h"

static bool isBlank(char c)
{
    return c == ' ' || c == '\t' || c == '\r';
}

static bool startsWith(const char *text, size_t size, const char *word)
{
    size_t n = strlen(word);
    return size >= n && memcmp(text, word, n) == 0;
}

long findModuleOption(const char *text, size_t size)
{
    static const char name[] = "enable_external_firm_and_modules";
    long found = -1;
    bool boot = false;
    for(size_t pos = 0; pos < size;)
    {
        size_t end = pos;
        while(end < size && text[end] != '\n')
            end++;
        size_t i = pos;
        pos = end + 1;
        while(i < end && isBlank(text[i]))
            i++;
        if(i < end && text[i] == '[')
        {
            boot = startsWith(text + i, end - i, "[boot]");
            continue;
        }
        if(!boot || !startsWith(text + i, end - i, name))
            continue;
        i += sizeof(name) - 1;
        while(i < end && isBlank(text[i]))
            i++;
        if(i == end || text[i] != '=')
            continue; // another option that begins like this one
        i++;
        while(i < end && isBlank(text[i]))
            i++;
        if(found >= 0 || i == end || (text[i] != '0' && text[i] != '1') || (i + 1 < end && !isBlank(text[i + 1])))
            return -1;
        found = (long)i;
    }
    return found;
}
