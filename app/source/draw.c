// Copyright (c) 2026 arryndoestech
// SPDX-License-Identifier: GPL-3.0-or-later

#include <citro2d.h>
#include <math.h>
#include "art_t3x.h"
#include "draw.h"
#include "screen.h"
#include "stars_t3x.h"
#include "text_bcfnt.h"
#include "bold_bcfnt.h"

static C3D_RenderTarget *top, *bottom;
static C2D_SpriteSheet art, stars;
static C2D_Font fonts[2];
static const float fontSize[2] = { 13.43f, 15.93f }; // in pixels, as made by mkbcfnt
static C2D_TextBuf textBuf;

static void drawBoth(const UiState *state)
{
    C2D_TextBufClear(textBuf);
    C2D_TargetClear(top, COLOR(0, 0, 0));
    C2D_SceneBegin(top);
    C2D_SceneSize(240, 400, true); // the screens are mounted sideways; for drawFirst(), too
    uiDrawTop(state);
    C2D_TargetClear(bottom, COLOR(0, 0, 0));
    C2D_SceneBegin(bottom);
    C2D_SceneSize(240, 320, true);
    uiDrawBottom(state);
}

// The HOME menu turns the screens black when it hands over to us, which is
// during aptInit(). Its last picture is still there: show that until ours is
// ready. The screens are drawn from left to right, so even 2 ms of black are
// visible at the left; hence this thread, which does not wait for aptInit().
static volatile bool handedOver;

static void keepScreensOn(void *arg)
{
    (void)arg;
    Handle gsp;
    if(R_FAILED(srvGetServiceHandle(&gsp, "gsp::Gpu")))
        return;
    while(!handedOver)
    {
        u32 *cmd = getThreadCommandBuffer();
        cmd[0] = IPC_MakeHeader(0xB, 1, 0); // GSPGPU_SetLcdForceBlack, before gspInit
        cmd[1] = 0;
        svcSendSyncRequest(gsp);
        svcSleepThread(100 * 1000);
    }
    svcCloseHandle(gsp);
}

// Replaces the one of libctru, which does the same without the screens. Not
// after the Homebrew Launcher, whose memory with the last picture is ours now.
void __appInit(void)
{
    srvInit();
    Thread thread = envIsHomebrew() ? NULL : threadCreate(keepScreensOn, NULL, 0x1000, 0x2F, -2, false);
    aptInit();
    gspInit();
    handedOver = true;
    if(thread != NULL)
    {
        threadJoin(thread, U64_MAX);
        threadFree(thread);
        GSPGPU_SetLcdForceBlack(0);
    }
    hidInit(); // takes 0.1 s
    fsInit();
    archiveMountSdmc();
}

#define TRANSFER    (GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGB8))

// gfxInit() shows its buffers before anything was drawn, which is a black
// picture between the logo and the app. It allocates them (top, top, bottom,
// bottom) where these ones were a moment before, and does not clear them. If
// that ever changes, there only is the black picture again.
static void drawFirst(const UiState *state)
{
    static const size_t sizes[4] = { 576000, 576000, 230400, 230400 };
    void *buffers[4];
    bool ok = true;
    for(int i = 0; i < 4; i++)
    {
        buffers[i] = linearAlloc(sizes[i]);
        ok = ok && buffers[i] != NULL;
    }
    if(ok)
    {
        C3D_FrameBegin(0);
        drawBoth(state);
        C3D_FrameEnd(0);
        C3D_SyncDisplayTransfer((u32 *)top->frameBuf.colorBuf, GX_BUFFER_DIM(240, 400), buffers[0], GX_BUFFER_DIM(240, 400), TRANSFER);
        C3D_SyncDisplayTransfer((u32 *)bottom->frameBuf.colorBuf, GX_BUFFER_DIM(240, 320), buffers[2], GX_BUFFER_DIM(240, 320), TRANSFER);
    }
    for(int i = 0; i < 4; i++)
        linearFree(buffers[i]);
}

bool screenInit(const UiState *first)
{
    bool ok = C3D_Init(C3D_DEFAULT_CMDBUF_SIZE) && C2D_Init(C2D_DEFAULT_MAX_OBJECTS);
    if(ok)
    {
        C2D_Prepare();
        top = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH16);
        bottom = C3D_RenderTargetCreate(240, 320, GPU_RB_RGBA8, GPU_RB_DEPTH16);
        art = C2D_SpriteSheetLoadFromMem(art_t3x, art_t3x_size);
        stars = C2D_SpriteSheetLoadFromMem(stars_t3x, stars_t3x_size);
        fonts[FONT_TEXT] = C2D_FontLoadFromMem(text_bcfnt, text_bcfnt_size);
        fonts[FONT_BOLD] = C2D_FontLoadFromMem(bold_bcfnt, bold_bcfnt_size);
        textBuf = C2D_TextBufNew(2048);
        ok = top != NULL && bottom != NULL && art != NULL && stars != NULL && fonts[0] != NULL && fonts[1] != NULL && textBuf != NULL;
    }
    if(ok)
    {
        C2D_Image image = C2D_SpriteSheetGetImage(stars, 0);
        C3D_TexSetFilter(image.tex, GPU_LINEAR, GPU_LINEAR);
        C3D_TexSetWrap(image.tex, GPU_REPEAT, GPU_REPEAT);
        drawFirst(first);
    }
    gfxInitDefault();
    if(ok)
    {
        C3D_RenderTargetSetOutput(top, GFX_TOP, GFX_LEFT, TRANSFER);
        C3D_RenderTargetSetOutput(bottom, GFX_BOTTOM, GFX_LEFT, TRANSFER);
    }
    return ok;
}

void screenFrameRate(float fps)
{
    C3D_FrameRate(fps);
}

void screenExit(void)
{
    if(textBuf != NULL)
        C2D_TextBufDelete(textBuf);
    for(int i = 0; i < 2; i++)
        if(fonts[i] != NULL)
            C2D_FontFree(fonts[i]);
    if(art != NULL)
        C2D_SpriteSheetFree(art);
    if(stars != NULL)
        C2D_SpriteSheetFree(stars);
    C2D_Fini();
    C3D_Fini();
    gfxExit();
    gspExit(); // of __appInit()
}

void screenDraw(const UiState *state)
{
    C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
    drawBoth(state);
    C3D_FrameEnd(0);
}

void drawRect(float x, float y, float w, float h, uint32_t topColor, uint32_t bottomColor)
{
    C2D_DrawRectangle(x, y, 0.5f, w, h, topColor, topColor, bottomColor, bottomColor);
}

void drawCircle(float x, float y, float radius, uint32_t color)
{
    C2D_DrawCircleSolid(x, y, 0.5f, radius, color);
}

void drawImage(Image image, float x, float y, float scale, uint32_t color, float tint)
{
    C2D_ImageTint t;
    C2D_PlainImageTint(&t, color, tint);
    C2D_DrawImageAt(C2D_SpriteSheetGetImage(art, image), x, y, 0.5f, &t, scale, scale);
}

void drawStars(float width, float zoom, float left, float phase, float light)
{
    phase -= floorf(phase);
    // The texture repeats; its coordinates count from the bottom
    const Tex3DS_SubTexture part = { 512, 512, left, 1 - phase, left + zoom, 1 - phase - zoom };
    C2D_Image image = { C2D_SpriteSheetGetImage(stars, 0).tex, &part };
    C2D_ImageTint t;
    C2D_AlphaImageTint(&t, light);
    C2D_DrawImageAt(image, (width - 512) / 2, -186, 0.5f, &t, 1, 1);
}

void drawShift(float y)
{
    C2D_ViewReset();
    C2D_ViewTranslate(0, y);
}

static float textScale(Font font, float size) // citro2d: scale 1 is a cell of 30 pixels
{
    return size / fontSize[font] * (float)C2D_FontGetInfo(fonts[font])->tglp->cellHeight / 30.0f;
}

void drawText(Font font, float size, float x, float baseline, uint32_t color, const char *str)
{
    C2D_Text text;
    float scale = textScale(font, size);
    C2D_TextFontParse(&text, fonts[font], textBuf, str);
    C2D_TextOptimize(&text);
    C2D_DrawText(&text, C2D_AtBaseline | C2D_WithColor, x, baseline, 0.5f, scale, scale, color);
}

float textWidth(Font font, float size, const char *str)
{
    float width = 0;
    for(; *str != 0; str++) // our texts are ASCII, others are drawn as '?'
        width += (float)C2D_FontGetCharWidthInfo(fonts[font], C2D_FontGlyphIndexFromCodePoint(fonts[font], (u8)*str))->charWidth;
    return width * size / fontSize[font];
}
