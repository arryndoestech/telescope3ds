// The fast conversions of the 16-bit formats may differ from the scalar one by 1 (brightness) or 2 (color), for every
// color and with any neighbors; the hash must be the same.
//   cc -O2 -w -Imodule/include -o /tmp/t tests/host/convert16.c && /tmp/t
#include <stdio.h>
#include <stdlib.h>
#include "../../module/source/jpeg.c"
int main(void)
{
    static uint16_t img[16 * 16] __attribute__((aligned(4)));
    static int16_t ya[4][64] __attribute__((aligned(4))), yb[4][64] __attribute__((aligned(4))), c[4][64] __attribute__((aligned(4)));
    int mostY = 0, mostC = 0;
    double sumY = 0, sumC = 0;
    uint32_t bad = 0, runs = 0, seed = 1;
    const uint32_t formats[3] = { JPEG_FMT_RGB565, JPEG_FMT_RGB5A1, JPEG_FMT_RGBA4 };
    for(int f = 0; f < 3; f++)
    for(int pass = 0; pass < 24; pass++)
        for(uint32_t v = 0; v < 65536; v += 256, runs++)
        {
            for(uint32_t i = 0; i < 256; i++)
            {
                seed = seed * 1664525u + 1013904223u;
                img[i] = pass < 4 ? v + i : pass < 8 ? ((i >> (pass & 3)) & 1 ? 0xFFFF : v + i) : pass < 12 ? ((seed >> 20) & 1 ? 0xFFFF : 0) : seed >> 16;
            }
            uint32_t ha = 5, hb = 5;
            convertMcuScalar16(ya, c[0], c[1], (uint8_t *)img, formats[f], 32, 0, 0, &ha);
            convertMcu16(yb, c[2], c[3], (uint8_t *)img, formats[f], 32, 0, 0, &hb);
            bad += ha != hb;
            for(int i = 0; i < 256; i++)
            {
                int e = abs(ya[0][i] - yb[0][i]), g = i < 128 ? abs(c[i / 64][i % 64] - c[2 + i / 64][i % 64]) : 0;
                mostY = e > mostY ? e : mostY;
                mostC = g > mostC ? g : mostC;
                sumC += i < 128 ? c[2 + i / 64][i % 64] - c[i / 64][i % 64] : 0;
                sumY += yb[0][i] - ya[0][i];
            }
        }
    printf("%u blocks, %u hashes differ, most: brightness %d, color %d; on average %.3f, %.3f\n", runs, bad, mostY, mostC,
           sumY / runs / 256, sumC / runs / 128);
    return bad != 0 || mostY > 1 || mostC > 2;
}
