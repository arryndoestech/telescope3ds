/*
*   This file is part of Luma3DS.
*   Copyright (C) 2016-2026 Aurora Wright, TuxSH
*   Copyright (c) 2026 arryndoestech
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

// Small, dependency-free baseline JPEG encoder for 3DS framebuffers.
//
// The 3DS stores its framebuffers rotated: each "column" of the physical
// screen (240 pixels) is contiguous in memory, columns are `stride` bytes
// apart. The encoder treats every column as one image row, so a top screen
// becomes a 240x400 JPEG (bottom: 240x320); the client rotates it back.
// Chroma is subsampled 4:2:0. Width and height must be multiples of 16.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

// GSP framebuffer formats
enum {
    JPEG_FMT_RGBA8  = 0,
    JPEG_FMT_BGR8   = 1,
    JPEG_FMT_RGB565 = 2,
    JPEG_FMT_RGB5A1 = 3,
    JPEG_FMT_RGBA4  = 4,
};

// Optional per-stage profiling (clock ticks, accumulated over all frames)
typedef struct JpegProfile {
    uint64_t convert, dct, quant, entropy;
    uint32_t frames, blocks;
} JpegProfile;

typedef struct JpegEncoder {
    int quality;
    uint32_t qmulY[64]; // 2^16 / (quantizer * AAN scaling), zigzag order
    uint32_t qmulC[64];
    uint8_t dqtY[64];   // quantization tables in zigzag order, for the DQT segment
    uint8_t dqtC[64];
    bool reference;          // use the plain C reference pipeline (no SIMD, no hash)
    uint64_t (*clock)(void); // non-NULL: profile into `profile`
    JpegProfile profile;
} JpegEncoder;

// quality: 1..100 (IJG scaling)
void jpegInit(JpegEncoder *enc, int quality);
// The same with its own quality for the color (chroma) channels
void jpegInitChroma(JpegEncoder *enc, int quality, int chromaQuality);

// Returns the encoded size, or 0 if `outCap` was too small. If `hash` is not
// NULL, it receives a hash of every pixel read (0 with the reference
// pipeline). The fast pipeline needs a word-aligned `fb` and `stride`.
//
// mcuList (optional): encode only these 16x16 MCUs (index = row * (width /
// 16) + column, ascending), packed in that order into an image `width`
// pixels wide and as many MCU rows tall as needed; the last row is padded
// with flat MCUs. The fast pipeline encodes such an image with full-
// resolution chroma (4:4:4), so that pasting its MCUs back needs no chroma
// from their neighbors. NULL encodes the whole image (4:2:0).
//
// mcuHashes (optional, fast pipeline): receives the jpegMcuHashes value of
// every MCU encoded, computed during the color conversion at almost no cost.
size_t jpegEncode(JpegEncoder *enc, uint8_t *out, size_t outCap,
                  const uint8_t *fb, uint32_t format, uint32_t stride,
                  uint32_t width, uint32_t height, uint32_t *hash,
                  const uint16_t *mcuList, uint32_t mcuCount, uint32_t *mcuHashes);

// One hash per 16x16 MCU (same indexing as mcuList), of every byte of its
// pixels: any change of a single pixel word changes it. Needs a word-aligned
// `fb` and `stride`.
void jpegMcuHashes(const uint8_t *fb, uint32_t format, uint32_t stride,
                   uint32_t width, uint32_t height, uint32_t *hashes);

uint32_t jpegBytesPerPixel(uint32_t format);
