#include "stickcurve.h"

#include <stdio.h>
#include <string.h>

int stickcurve_load(const char *path, const unsigned char addr[6])
{
    char line[128], want[18];
    int v = 0;
    FILE *f = fopen(path, "r");

    if (!f) return 0;
    snprintf(want, sizeof want, "%02X:%02X:%02X:%02X:%02X:%02X",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
    while (fgets(line, sizeof line, f)) {
        char a[32];
        int s, k;
        if (sscanf(line, " stick_curve %31s %d", a, &s) != 2) continue;
        for (k = 0; a[k]; k++) if (a[k] >= 'a' && a[k] <= 'f') a[k] = (char)(a[k] - 32);
        if (strcmp(a, want) == 0) v = s < 0 ? 0 : s > 100 ? 100 : s;
    }
    fclose(f);
    return v;
}

static float root(float v)
{
    float r = v > 1.0f ? v : 1.0f;
    int i;

    if (v <= 0.0f) return 0.0f;
    for (i = 0; i < 20; i++) r = 0.5f * (r + v / r);
    return r;
}

static uint8_t to_byte(float v)
{
    int n = (int)(v >= 0.0f ? v + 0.5f : v - 0.5f) + 128;
    return (uint8_t)(n < 0 ? 0 : n > 255 ? 255 : n);
}

void stickcurve_apply(int strength, uint8_t *x, uint8_t *y)
{
    float dx = ((float)*x - 128.0f) / 127.0f, dy = ((float)*y - 128.0f) / 127.0f;
    float r = root(dx * dx + dy * dy), k = (float)strength / 100.0f, g;

    if (strength <= 0 || r <= 0.0f) return;
    if (r > 1.0f) r = 1.0f;
    g = k * r + (1.0f - k);             /* r' = r * g: straight at k 0, r squared at k 1 */
    *x = to_byte(dx * g * 127.0f);
    *y = to_byte(dy * g * 127.0f);
}
