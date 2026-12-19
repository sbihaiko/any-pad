#include "userwatch.h"

#include <stdio.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

int main(void)
{
    const int32_t a[4] = { 0x1000, -1, -1, -1 }, b[4] = { 0x2000, -1, -1, -1 };
    const int32_t none[4] = { -1, -1, -1, -1 }, both[4] = { 0x1000, 0x2000, 0, -1 };
    userwatch w = { 0 }, w2 = { 0 };
    int i;

    printf("user present\n");
    for (i = 0; i < 5; i++) CHECK(userwatch_step(&w, 0x1000, a, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, both, 4, 1) == 0);

    printf("absent for 1, 2, 3 checks\n");
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 1);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);    /* count started again */

    printf("user returns\n");
    memset(&w, 0, sizeof w);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, a, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);    /* debounce reset: still 2 */
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 1);

    printf("list error\n");
    memset(&w, 0, sizeof w);
    for (i = 0; i < 10; i++) CHECK(userwatch_step(&w, 0x1000, none, 4, 0) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 0) == 0);    /* an error breaks the run */
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 1);

    printf("never-bound pad\n");
    memset(&w, 0, sizeof w);
    for (i = 0; i < 10; i++) CHECK(userwatch_step(&w, -1, none, 4, 1) == 0);
    for (i = 0; i < 10; i++) CHECK(userwatch_step(&w, -1, b, 4, 1) == 0);

    printf("nobody signed in, pad bound\n");
    for (i = 0; i < 2; i++) CHECK(userwatch_step(&w, 0x1000, none, 4, 1) == 0);
    CHECK(userwatch_step(&w, 0x1000, none, 4, 1) == 1);

    printf("two pads, different users\n");
    memset(&w, 0, sizeof w);
    for (i = 0; i < 2; i++) {
        CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 0);
        CHECK(userwatch_step(&w2, 0x2000, b, 4, 1) == 0);
    }
    CHECK(userwatch_step(&w, 0x1000, b, 4, 1) == 1);
    CHECK(userwatch_step(&w2, 0x2000, b, 4, 1) == 0);

    printf("setting\n");
    {
        const char *p = "/tmp/anypad_uw_test.txt";
        FILE *f;
        CHECK(userwatch_setting_load("/nonexistent/x") == 0);
        f = fopen(p, "w"); fputs("# nothing here\nother=1\n", f); fclose(f);
        CHECK(userwatch_setting_load(p) == 0);
        f = fopen(p, "w"); fputs("# c\ndisconnect_on_logout=0\n", f); fclose(f);
        CHECK(userwatch_setting_load(p) == 0);
        f = fopen(p, "w"); fputs("disconnect_on_logout = 1\n", f); fclose(f);
        CHECK(userwatch_setting_load(p) == 1);
        f = fopen(p, "w"); fputs("disconnect_on_logout=1\nlogout_on_pad_off=1\n", f); fclose(f);
        CHECK(userwatch_flag(p, "logout_on_pad_off", 0) == 1);
        CHECK(userwatch_flag(p, "other_key", 0) == 0);
        CHECK(userwatch_flag(p, "other_key", 1) == 1);
        CHECK(userwatch_flag("/nonexistent/x", "logout_on_pad_off", 1) == 1);
        remove(p);
    }

    printf(g_fail ? "%d FAILED\n" : "all ok\n", g_fail);
    return g_fail != 0;
}
