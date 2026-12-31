// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

// The few drawing functions that ui.c needs
#pragma once

#include <stdint.h>

#define COLOR(r, g, b)  ((uint32_t)(r) | (uint32_t)(g) << 8 | (uint32_t)(b) << 16 | 0xFF000000u)

typedef enum { FONT_TEXT, FONT_BOLD } Font;
typedef enum { IMAGE_TELESCOPE, IMAGE_NAME, IMAGE_NAME_3DS } Image; // as in gfx/art.t3s

void drawRect(float x, float y, float w, float h, uint32_t top, uint32_t bottom);
void drawCircle(float x, float y, float radius, uint32_t color);
// tint 1: only the shape is left, in that color
void drawImage(Image image, float x, float y, float scale, uint32_t color, float tint);
// The stars of the logo at the start (512x512 pixels, centered), 'zoom' textures wide,
// moved by 'phase' textures
void drawStars(float width, float zoom, float left, float phase, float light);
void drawShift(float y); // everything that follows is drawn lower, until 0 is set again
void drawText(Font font, float size, float x, float baseline, uint32_t color, const char *text);
float textWidth(Font font, float size, const char *text);
