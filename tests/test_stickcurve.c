#include "stickcurve.h"

#include <stdio.h>
#include <unistd.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

int main(void)
{
    const char *path = "build/stickcurve.txt";
    const unsigned char n30[6] = { 0x25, 0x58, 0x64, 0xD8, 0x17, 0xE4 };     /* E4:17:D8:64:58:25 */
    const unsigned char xbox[6] = { 0xC6, 0xDB, 0x6B, 0x14, 0x7A, 0x98 };
    uint8_t x, y;
    FILE *f = fopen(path, "w");

    fprintf(f, "logout_on_pad_off=1\nstick_curve e4:17:d8:64:58:25 50\nstick_curve 00:11:22:33:44:55 300\n");
    fclose(f);
    printf("stick_curve: read by address, case blind, only for that pad\n");
    CHECK(stickcurve_load(path, n30) == 50);
    CHECK(stickcurve_load(path, xbox) == 0);
    CHECK(stickcurve_load("build/none.txt", n30) == 0);
    unlink(path);

    printf("stick_curve: centre and edges stay, the middle is finer\n");
    x = 128; y = 128; stickcurve_apply(50, &x, &y); CHECK(x == 128 && y == 128);
    x = 255; y = 128; stickcurve_apply(50, &x, &y); CHECK(x == 255 && y == 128);
    x = 0; y = 128; stickcurve_apply(50, &x, &y); CHECK(x == 0 && y == 128);
    x = 192; y = 128; stickcurve_apply(50, &x, &y); CHECK(x > 170 && x < 180);    /* half travel: about 3/8 */
    x = 192; y = 128; stickcurve_apply(0, &x, &y); CHECK(x == 192);                /* strength 0: untouched */
    x = 192; y = 64; stickcurve_apply(50, &x, &y); CHECK(x - 128 == 128 - y + 0 || x - 128 == 128 - y - 1 || x - 128 == 128 - y + 1);   /* direction kept */

    printf(g_fail ? "%d check(s) failed\n" : "all stick_curve checks passed\n", g_fail);
    return g_fail != 0;
}
