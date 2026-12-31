// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "draw.h"
#include "ui.h"

#define SKY_TOP     COLOR(10, 14, 32)
#define SKY_MIDDLE  COLOR(26, 34, 72)
#define SKY_BOTTOM  COLOR(38, 48, 98)
#define HILL_FAR    COLOR(24, 31, 66)
#define HILL        COLOR(13, 17, 38)
#define CARD        COLOR(20, 27, 58)
#define CARD_DARK   COLOR(11, 15, 35)
#define WHITE       COLOR(240, 243, 250)
#define GREY        COLOR(168, 182, 212)
#define BLUE        COLOR(70, 160, 250)
#define YELLOW      COLOR(255, 200, 80)
#define GREEN       COLOR(80, 210, 130)
#define RED         COLOR(240, 100, 105)

// Where the stars are at the end of the logo, in textures
#define STARS_NEAR  0.296f
#define STARS_FAR   0.148f

#define TEXT        13.43f // the sizes the fonts were made in are the sharpest
#define HEADING     15.93f
#define LINE        16

static void roundRect(float x, float y, float w, float h, float r, uint32_t color)
{
    drawRect(x + r, y, w - 2 * r, h, color, color);
    drawRect(x, y + r, r, h - 2 * r, color, color);
    drawRect(x + w - r, y + r, r, h - 2 * r, color, color);
    drawCircle(x + r, y + r, r, color);
    drawCircle(x + w - r, y + r, r, color);
    drawCircle(x + r, y + h - r, r, color);
    drawCircle(x + w - r, y + h - r, r, color);
}

static void centered(Font font, float size, float x, float baseline, uint32_t color, const char *text)
{
    drawText(font, size, floorf(x - textWidth(font, size, text) / 2 + 0.5f), baseline, color, text);
}

// Breaks lines between words, and words that are too long. Returns the next baseline.
static float paragraph(float x, float baseline, float width, uint32_t color, const char *text)
{
    char line[96];
    while(*text != 0)
    {
        size_t n = 0, space = 0;
        while(text[n] != 0 && text[n] != '\n' && n < sizeof(line) - 1)
        {
            line[n] = text[n];
            line[n + 1] = 0;
            if(textWidth(FONT_TEXT, TEXT, line) > width)
                break;
            if(text[n] == ' ')
                space = n;
            n++;
        }
        if(text[n] != 0 && text[n] != '\n' && text[n] != ' ' && space != 0)
            n = space;
        if(n == 0 && text[0] != '\n')
            n = 1;
        line[n] = 0;
        drawText(FONT_TEXT, TEXT, x, baseline, color, line);
        baseline += LINE;
        text += n;
        if(*text == ' ' || *text == '\n')
            text++;
    }
    return baseline;
}

static uint32_t mix(uint32_t a, uint32_t b, float t)
{
    uint32_t out = 0xFF000000u;
    for(int s = 0; s < 24; s += 8)
    {
        float from = (float)(a >> s & 0xFF), to = (float)(b >> s & 0xFF);
        out |= (uint32_t)(from + (to - from) * t) << s;
    }
    return out;
}

// ----------------------------------------------------------------------
// The start: the first picture is the last one of the logo that the HOME menu
// shows while the app is loaded (logo.bcma.lz), then everything moves to its place

static float ease(uint32_t frame, float from, float length) // 0 to 1
{
    float t = ((float)frame - from) / length;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return t * t * t * (t * (t * 6 - 15) + 10);
}

static float between(float a, float b, float t)
{
    return a + (b - a) * t;
}

static void sky(bool isTop, uint32_t frame)
{
    // The logo's sky: colors at these heights, as recorded from the console
    static const uint8_t heights[9] = { 0, 66, 84, 96, 108, 120, 132, 144, 240 };
    static const uint32_t logo[9] = { COLOR(5, 14, 29), COLOR(5, 14, 29), COLOR(10, 18, 37), COLOR(10, 20, 45), COLOR(17, 24, 61),
                                      COLOR(22, 29, 72), COLOR(27, 38, 83), COLOR(31, 41, 94), COLOR(35, 45, 94) };
    const float width = isTop ? 400 : 320, e = ease(frame, 0, 100);
    const uint32_t top = isTop ? SKY_TOP : SKY_MIDDLE, bottom = SKY_BOTTOM;
    uint32_t above = 0;
    for(int i = 0; i < 9; i++)
    {
        float y = (float)heights[i] / 240;
        uint32_t color = mix(isTop ? logo[i] : mix(COLOR(35, 45, 94), COLOR(22, 35, 87), y), mix(top, bottom, y), e);
        if(i != 0)
            drawRect(0, heights[i - 1], width, (float)(heights[i] - heights[i - 1]), above, color);
        above = color;
    }

    // Two layers of stars, which stand still at first and then drift slowly
    float t = (float)frame, moved = t < 120 ? t * t / 240 : t - 60;
    drawStars(width, 2.0f, 0.5f, (isTop ? 0 : 0.3125f) + STARS_NEAR + moved * 0.0005f, between(1, 0.75f, e));
    drawStars(width, 2.5f, 0.925f, STARS_FAR + moved * 0.0002f, between(1, 0.55f, e));

    // Others twinkle
    uint32_t seed = isTop ? 7 : 99;
    for(int i = 0; i < (isTop ? 50 : 14) && e > 0; i++)
    {
        seed = seed * 1664525u + 1013904223u;
        float x = (float)(seed >> 8 & 0x3FF) / 1024 * width, y = (float)(seed >> 20 & 0xFFF) / 4096 * 236 + 2;
        float light = e * (0.55f + 0.45f * sinf(t * (0.015f + 0.002f * (float)(i % 9)) + (float)i * 1.7f));
        uint32_t color = mix(mix(top, bottom, y / 240), i % 7 == 0 ? YELLOW : WHITE, light);
        if(i % 11 == 0)
        {
            drawRect(x - 2.5f, y - 0.5f, 5, 1, color, color);
            drawRect(x - 0.5f, y - 2.5f, 1, 5, color, color);
        }
        else
            drawCircle(x, y, i % 3 == 0 ? 1.2f : 0.8f, color);
    }
}

// Every few seconds, each time somewhere else
static void shootingStar(uint32_t frame)
{
    const uint32_t every = 420, length = 44;
    uint32_t t = frame % every, n = frame / every;
    if(n == 0 || t >= length)
        return;
    float x = 40 + (float)(n * 137 % 230), y = 12 + (float)(n * 53 % 50);
    for(int i = 14; i >= 0; i--) // the tail first, the head on top of it
    {
        float at = (float)t / 2 - (float)i * 0.45f;
        if(at < 0)
            continue;
        float py = y + at * 2.6f, light = (1 - (float)i / 15) * (1 - (float)t / (float)length);
        drawCircle(x + at * 6, py, 1.5f - 0.07f * (float)i, mix(mix(SKY_TOP, SKY_BOTTOM, py / 240), WHITE, light));
    }
}

void uiDrawTop(const UiState *state)
{
    const float e = ease(state->frame, 14, 80), up = ease(state->frame, 0, 72), hills = 60 * (1 - ease(state->frame, 0, 80));
    sky(true, state->frame);
    shootingStar(state->frame);
    drawCircle(90, 640 + hills, 430, HILL_FAR);
    drawCircle(230, 820 + hills, 602, HILL);
    drawImage(IMAGE_TELESCOPE, between(100.8f, 136, e), between(100, 100, e), between(0.3f, 1, e), WHITE, 0);
    float x = between(145.5f, 75, up), y = between(107, 42, up), scale = between(0.603f, 1, up);
    drawImage(IMAGE_NAME, x, y, scale, WHITE, 1);
    drawImage(IMAGE_NAME_3DS, x + 180.2f * scale, y, scale, mix(WHITE, BLUE, up), 1);
}

static void status(const UiState *state)
{
    const char *text = state->busy ? "Please wait" : state->running ? "Server running" : "Server stopped";
    uint32_t color = state->busy ? BLUE : state->running ? GREEN : YELLOW;
    float w = floorf(textWidth(FONT_TEXT, TEXT, text)) + 36, x = floorf(160 - w / 2);
    roundRect(x, 7, w, 24, 12, CARD_DARK);
    float glow = state->running || state->busy ? 0.5f + 0.5f * sinf((float)state->frame * 0.06f) : 0;
    drawCircle(x + 14, 19, 4 + 2 * glow, mix(CARD_DARK, color, 0.4f));
    drawCircle(x + 14, 19, 4, color);
    drawText(FONT_TEXT, TEXT, x + 24, 24, WHITE, text);
}

static void card(const UiState *state, float bottom)
{
    const float x = 26, y = 38, width = 272;
    bool showNote = state->busy || !state->running || state->note.kind != NOTE_INFO;
    uint32_t accent = !showNote ? GREEN : state->note.kind == NOTE_ERROR ? RED : state->note.kind == NOTE_WARNING ? YELLOW : BLUE;
    roundRect(12, y, 296, bottom - y, 8, CARD);
    drawRect(12, y + 9, 3, bottom - y - 18, accent, accent);
    if(showNote)
    {
        // The server may also have ended after the last note
        bool stopped = !state->busy && !state->running && state->note.kind == NOTE_INFO;
        drawText(FONT_BOLD, HEADING, x, 58, WHITE, stopped ? "The server is stopped" : state->note.heading);
        paragraph(x, 78, width, GREY, stopped ? "Press A to start it." : state->note.text);
        if(state->busy)
            for(int i = 0; i < 3; i++)
                drawCircle(148 + 12 * (float)i, bottom - 40, 3.5f, mix(CARD, BLUE, 0.6f + 0.4f * sinf((float)state->frame * 0.1f - (float)i)));
        return;
    }
    if(state->ip[0] != 0)
    {
        char option[32];
        drawText(FONT_BOLD, HEADING, x, 58, WHITE, "Start streaming.py on your PC");
        const char *hint = "Not found? Add";
        drawText(FONT_TEXT, TEXT, x, 82, GREY, hint);
        snprintf(option, sizeof(option), "--ip %s", state->ip);
        float left = x + floorf(textWidth(FONT_TEXT, TEXT, hint)) + 8;
        roundRect(left, 67, floorf(textWidth(FONT_TEXT, TEXT, option)) + 16, 21, 5, CARD_DARK);
        drawText(FONT_TEXT, TEXT, left + 8, 82, BLUE, option);
    }
    else
    {
        drawText(FONT_BOLD, HEADING, x, 58, WHITE, "Waiting for Wi-Fi...");
        drawText(FONT_TEXT, TEXT, x, 82, GREY, "Is Wi-Fi turned on?");
    }
    float next = paragraph(x, 108, width, GREY, "You can close this app, the server keeps running.");
    paragraph(x, next + 6, width, YELLOW, "Anyone on the same Wi-Fi can watch and control this console.");
}

// ----------------------------------------------------------------------
// Buttons

typedef struct
{
    Action action;
    int x, y, w;
    const char *key, *label;
    uint32_t color;
} Button;

#define BUTTON_H    42

static int buttons(const UiState *state, Button *b)
{
    const uint32_t start = COLOR(38, 112, 200), stop = COLOR(176, 58, 70), other = COLOR(58, 72, 126);
    int n = 0;
    if(state->busy)
        return 0;
    bool option = state->offerOption && !state->running;
    if(option)
        b[n++] = (Button){ ACTION_OPTION, 12, 139, 296, "X", "Turn on and restart", start };
    b[n++] = (Button){ ACTION_SERVER, 12, 189, 178, "A", state->running ? "Stop server" : state->ready ? "Start server" : "Try again",
                       state->running ? stop : option ? other : start };
    b[n++] = (Button){ ACTION_CLOSE, 198, 189, 110, "B", "Close", other };
    return n;
}

Action uiButtonAt(const UiState *state, int x, int y)
{
    Button b[3];
    int n = buttons(state, b);
    for(int i = 0; i < n; i++)
        if(x >= b[i].x && x < b[i].x + b[i].w && y >= b[i].y && y < b[i].y + BUTTON_H)
            return b[i].action;
    return ACTION_NONE;
}

void uiDrawBottom(const UiState *state)
{
    Button b[3];
    int n = buttons(state, b);
    const float menu = ease(state->frame, 30, 60);
    sky(false, state->frame);
    if(menu <= 0)
        return;
    drawShift(-40 * (1 - menu));
    status(state);
    drawShift(210 * (1 - menu));
    card(state, n == 3 ? 131 : n == 0 ? 231 : 181);
    for(int i = 0; i < n; i++)
    {
        const float r = 11, size = HEADING;
        bool pressed = state->pressed == b[i].action;
        float x = (float)b[i].x, y = (float)b[i].y, w = (float)b[i].w, middle = y + BUTTON_H / 2 + (pressed ? 2 : 0);
        roundRect(x, y + 3, w, BUTTON_H, 10, mix(b[i].color, COLOR(0, 0, 0), 0.45f));
        roundRect(x, y + (pressed ? 2 : 0), w, BUTTON_H, 10, pressed ? mix(b[i].color, COLOR(0, 0, 0), 0.15f) : b[i].color);
        x = floorf(x + (w - 2 * r - 8 - textWidth(FONT_BOLD, size, b[i].label)) / 2);
        drawCircle(x + r, middle, r, WHITE);
        centered(FONT_BOLD, 13, x + r, middle + 5, b[i].color, b[i].key);
        drawText(FONT_BOLD, size, x + 2 * r + 8, middle + 6, WHITE, b[i].label);
    }
    drawShift(0);
}
