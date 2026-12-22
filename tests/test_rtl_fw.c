/* The Realtek firmware loader: the file parser and the download, against a
 * simulated chip. Uses made-up firmware files, and also the real ones when they
 * are in build/firmware (or in the folder given as argument). */
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE         /* mkdtemp */
#endif
#include "rtl_fw.h"
#include "util.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

#define VERSION 0xDFC6D922u
#define FW_CAP  70000

static long g_now = 1000;
static long clock_hook(void) { return g_now; }
static char err[200];

/* ---- made-up files -------------------------------------------------------- */

static const unsigned char CONFIG[] = { 0x55, 0xAB, 0x23, 0x87, 5, 0, 0x3C, 0x00, 2, 0xAA, 0xBB };

/* Two patches, for ROM versions 0 and 1; the second has patch_len bytes. */
static int make_fw(unsigned char *f, int patch_len)
{
    /* Read from the end: an instruction to skip (5), then the project's (0). */
    static const unsigned char tail[] = { 0x0E, 0x01, 0x00, 0x77, 0x77, 0x01, 0x05, 0x51, 0x04, 0xFD, 0x77 };
    int i, n = 0x30 + 40;

    memset(f, 0, 0x30);
    memcpy(f, "Realtech", 8);
    put32(f + 8, VERSION);
    put16(f + 12, 2);
    put16(f + 14, 1);
    put16(f + 16, 2);
    put16(f + 18, 40);
    put16(f + 20, (unsigned)patch_len);
    put32(f + 22, 0x30);
    put32(f + 26, 0x30 + 40);
    memset(f + 0x30, 0x11, 40);
    for (i = 0; i < patch_len; i++) f[n + i] = (unsigned char)(i * 7 + (i >> 8));
    n += patch_len;
    memcpy(f + n, tail, sizeof tail);
    return n + (int)sizeof tail;
}

static char g_dir[] = "/tmp/anypad_rtl_XXXXXX";

static void path_of(char *out, size_t n, const char *name) { snprintf(out, n, "%s/%s", g_dir, name); }

static void put_file(const char *name, const unsigned char *p, int n)
{
    char path[200];
    FILE *f;

    path_of(path, sizeof path, name);
    if (!p) { remove(path); return; }
    f = fopen(path, "wb");
    if (!f) { CHECK(!"cannot write the test's file"); return; }
    fwrite(p, 1, (size_t)n, f);
    fclose(f);
}

/* ---- the simulated chip --------------------------------------------------- */

typedef struct {
    int patched, rom_version;
    unsigned running;               /* version reported when patched */
    unsigned reports;               /* version of the firmware sent to it */
    int manufacturer, rom_hci_rev, rom_lmp;
    int sticky;                     /* ignores the drop command */
    unsigned mute_op, fail_op, refuse_op, short_op, gone_op, nosend_op;
    int fault_at;                   /* the fault starts at this fragment */
    int noise, no_credits, answer_drop;
    int cmds, frags, drops, done, bad_order, sent_without_credit, starved;
    unsigned char image[80000];
    int image_len;
    unsigned char q[64][260];
    int qlen[64], head, count;
    int gone, acl;
} chip;

static void push(chip *c, const unsigned char *p, int n)
{
    int at = (c->head + c->count) % 64;

    if (c->count == 64) { CHECK(!"event queue full"); return; }
    memcpy(c->q[at], p, (size_t)n);
    c->qlen[at] = n;
    c->count++;
}

static void complete(chip *c, unsigned op, const unsigned char *rp, int n)
{
    unsigned char ev[260] = { 0x0E, (unsigned char)(3 + n), (unsigned char)!c->no_credits };

    put16(ev + 3, op);
    memcpy(ev + 5, rp, (size_t)n);
    push(c, ev, 5 + n);
    if (c->no_credits) c->starved = 1;
}

static int c_cmd(void *ctx, unsigned op, const void *params, int plen)
{
    static const unsigned char noise[][8] = {
        { 0xFF, 2, 0x34, 0x00 },                    /* vendor event */
        { 0x0E, 4, 1, 0x03, 0x0C, 0x00 },           /* another command's answer */
        { 0x0E, 1, 1 },                             /* too short for an opcode */
        { 0x3E, 0 },
    };
    static const int noise_len[] = { 4, 6, 3, 2 };
    chip *c = ctx;
    const unsigned char *p = params;
    unsigned char rp[16] = { 0 };
    int i, n = 0, fault = op != 0xFC20 || c->frags >= c->fault_at;

    c->cmds++;
    if (c->starved) c->sent_without_credit++;
    if (fault && op == c->nosend_op) return 0;
    if (fault && op == c->gone_op) { c->gone = 1; return 1; }
    if (c->noise) {
        unsigned char cut[4] = { 0x0E, 9, 1, 0 };   /* says more than it has */
        for (i = 0; i < 4; i++) push(c, noise[i], noise_len[i]);
        push(c, cut, 4);
        { unsigned char st[6] = { 0x0F, 4, 0, 1 }; put16(st + 4, op); push(c, st, 6); }
        c->acl = 3;
    }
    if (fault && op == c->mute_op) return 1;
    if (fault && op == c->refuse_op) {
        unsigned char st[6] = { 0x0F, 4, 0x01, 1 };
        put16(st + 4, op);
        push(c, st, 6);
        return 1;
    }
    switch (op) {
    case 0x1001:
        rp[1] = 0x0A;
        put16(rp + 2, c->patched ? c->running >> 16 : (unsigned)c->rom_hci_rev);
        rp[4] = 0x0A;
        put16(rp + 5, (unsigned)c->manufacturer);
        put16(rp + 7, c->patched ? c->running & 0xFFFF : (unsigned)c->rom_lmp);
        n = 9;
        break;
    case 0xFC6D:
        rp[1] = (unsigned char)c->rom_version;
        n = 2;
        break;
    case 0xFC66:
        c->drops++;
        if (!c->sticky) c->patched = 0;
        if (!c->answer_drop) return 1;
        n = 1;
        break;
    case 0xFC20: {
        int want = c->frags == 0 ? 0 : (c->frags - 1) % 127 + 1;    /* 0, 1..127, 1..127 */

        if (plen < 1 || plen > 253 || c->patched || c->done || (p[0] & 0x7F) != want) c->bad_order++;
        if (c->image_len + plen - 1 <= (int)sizeof c->image) {
            memcpy(c->image + c->image_len, p + 1, (size_t)(plen - 1));
            c->image_len += plen - 1;
        }
        c->frags++;
        if (p[0] & 0x80) { c->done = 1; c->patched = 1; c->running = c->reports; }
        else if (plen != 253) c->bad_order++;
        rp[1] = p[0];
        n = 2;
        break;
    }
    default:
        CHECK(!"unexpected command");
        return 1;
    }
    if (fault && op == c->fail_op) rp[0] = 0x0C;
    if (fault && op == c->short_op) n--;
    complete(c, op, rp, n);
    return 1;
}

static int c_pump(void *ctx, int ms)
{
    chip *c = ctx;

    CHECK(ms > 0);
    if (c->gone) return -1;
    if (c->starved) {                               /* credits come later, in a NOP */
        unsigned char nop[5] = { 0x0E, 3, 1, 0, 0 };
        push(c, nop, 5);
        c->starved = 0;
    }
    if (c->count) { g_now++; return 1; }
    g_now += ms;
    return 0;
}

static int c_event(void *ctx, unsigned char *out, int max)
{
    chip *c = ctx;
    int n;

    if (!c->count) return 0;
    n = c->qlen[c->head];
    CHECK(n <= max);
    memcpy(out, c->q[c->head], (size_t)n);
    c->head = (c->head + 1) % 64;
    c->count--;
    return n;
}

static int c_acl(void *ctx, unsigned char *out, int max)
{
    chip *c = ctx;

    if (c->acl <= 0) return 0;
    c->acl--;
    memset(out, 0, (size_t)(max < 8 ? max : 8));
    return 8;
}

static const hci_ops OPS = { .cmd = c_cmd, .pump = c_pump, .next_event = c_event, .next_acl = c_acl };

static chip C;

static void chip_reset(void)
{
    memset(&C, 0, sizeof C);
    C.rom_version = 1;
    C.reports = VERSION;
    C.manufacturer = 0x5D;
    C.rom_hci_rev = 0x0B;
    C.rom_lmp = 0x8761;
}

static int run(void)
{
    hci_t h = { &OPS, &C };
    int r;

    strcpy(err, "untouched");
    r = rtl_fw_load(&h, g_dir, err, sizeof err);
    CHECK(C.bad_order == 0);
    CHECK(C.sent_without_credit == 0);
    CHECK(r ? !err[0] : err[0] != 0);
    if (!r) printf("    %s\n", err);
    return r;
}

/* ---- the tests ------------------------------------------------------------ */

/* Exact-size copies, so that the sanitizer sees any read past the end. */
static int build(const unsigned char *fw, int n, const unsigned char *cfg, int cn, unsigned rom,
                 unsigned char *out, int max)
{
    unsigned char *a = malloc((size_t)n + !n), *b = cn ? malloc((size_t)cn) : NULL;
    int r;

    memcpy(a, fw, (size_t)n);
    if (b) memcpy(b, cfg, (size_t)cn);
    r = rtl_fw_build(a, n, b, cn, rom, out, max, err, sizeof err);
    free(a);
    free(b);
    return r;
}

static void test_parser(void)
{
    static unsigned char f[FW_CAP], g[FW_CAP], out[80000];
    int n = make_fw(f, 1000), i, r;
    uint32_t v = 0;
    unsigned seed = 1;

    printf("parser\n");
    CHECK(rtl_fw_version(f, n, &v, err, sizeof err) == 1 && v == VERSION);
    CHECK(build(f, n, NULL, 0, 1, out, sizeof out) == 1000);
    CHECK(!memcmp(out, f + 0x30 + 40, 996) && le16(out + 996) == 0xD922 && le16(out + 998) == 0xDFC6);
    CHECK(build(f, n, NULL, 0, 0, out, sizeof out) == 40 && out[0] == 0x11);
    CHECK(build(f, n, CONFIG, sizeof CONFIG, 1, out, sizeof out) == 1000 + (int)sizeof CONFIG);
    CHECK(!memcmp(out + 1000, CONFIG, sizeof CONFIG));
    CHECK(build(f, n, NULL, 0, 2, out, sizeof out) == 0);
    CHECK(build(f, n, CONFIG, sizeof CONFIG, 1, out, 1010) == 0);      /* no room */
    CHECK(rtl_fw_build(f, n, NULL, 0, 2, out, sizeof out, NULL, 0) == 0);

    printf("every truncation\n");
    for (i = 0; i < n; i++) CHECK(build(f, i, NULL, 0, 1, out, sizeof out) == 0);
    for (i = 1; i < (int)sizeof CONFIG; i++) CHECK(build(f, n, CONFIG, i, 1, out, sizeof out) == 0);

    printf("damaged fields\n");
#define DAMAGE(stmt) do { memcpy(g, f, (size_t)n); stmt; CHECK(build(g, n, NULL, 0, 1, out, sizeof out) == 0); } while (0)
    DAMAGE(g[0] = 'X');
    DAMAGE(memcpy(g, "RTBTCore", 8));
    DAMAGE(put16(g + 12, 0));
    DAMAGE(put16(g + 12, 0xFFFF));
    DAMAGE(put16(g + 20, 3));                       /* shorter than the version */
    DAMAGE(put16(g + 20, 0xFFFF));
    DAMAGE(put32(g + 26, 0));
    DAMAGE(put32(g + 26, 0xFFFFFFF0u));
    DAMAGE(put32(g + 26, 0x7FFFFFFFu));
    DAMAGE(put32(g + 26, (uint32_t)n));
    DAMAGE(g[n - 1] = 0);
    DAMAGE(g[n - 6] = 0);                           /* instruction of length 0 */
    DAMAGE(g[n - 6] = 0xFF);                        /* skips the project */
    DAMAGE(g[n - 5] = 0xFF);                        /* ends before the project */
    DAMAGE(g[n - 11] = 3);                          /* RTL8761A */
#undef DAMAGE

    printf("random damage\n");
    for (i = 0; i < 20000; i++) {
        int k;
        n = make_fw(g, 60);
        for (k = 0; k < 4; k++) {
            seed = seed * 1103515245u + 12345u;
            g[(seed >> 8) % (unsigned)(k & 1 ? n : 0x30)] = (unsigned char)(seed >> 24);
        }
        if (k && i % 2) memcpy(g, "Realtech", 8);
        r = build(g, n, NULL, 0, 1, out, sizeof out);
        CHECK(r >= 0 && r <= n);
    }
    {
        unsigned char c[sizeof CONFIG];
        memcpy(c, CONFIG, sizeof c); c[8] = 3;      /* the entry goes past the end */
        n = make_fw(g, 60);
        CHECK(build(g, n, c, sizeof c, 1, out, sizeof out) == 0);
        memcpy(c, CONFIG, sizeof c); c[8] = 1;      /* a stray byte after it */
        CHECK(build(g, n, c, sizeof c, 1, out, sizeof out) == 0);
        memcpy(c, CONFIG, sizeof c); c[0] = 0;
        CHECK(build(g, n, c, sizeof c, 1, out, sizeof out) == 0);
    }
}

static void test_download(void)
{
    static const int sizes[] = { 4, 100, 252, 504, 1000, 252 * 127, 252 * 128, 252 * 129 + 5, 65000 };
    static unsigned char f[FW_CAP], want[80000];
    size_t s;
    int cfg, len;

    printf("cold start, sizes around the fragments and the index wrap\n");
    for (s = 0; s < sizeof sizes / sizeof *sizes; s++) {
        for (cfg = 0; cfg < 2; cfg++) {
            int n = make_fw(f, sizes[s]);
            put_file(RTL_FW_FILE, f, n);
            put_file(RTL_CONFIG_FILE, cfg ? CONFIG : NULL, sizeof CONFIG);
            len = build(f, n, CONFIG, cfg ? (int)sizeof CONFIG : 0, 1, want, sizeof want);
            chip_reset();
            C.noise = s % 2;
            C.no_credits = s % 3 == 1;
            CHECK(run() == 1);
            CHECK(C.done && C.frags == len / 252 + 1);
            CHECK(C.image_len == len && !memcmp(C.image, want, (size_t)len));
            CHECK(C.drops == 0);
        }
    }
}

static void test_warm(void)
{
    static unsigned char f[FW_CAP];

    put_file(RTL_FW_FILE, f, make_fw(f, 1000));
    put_file(RTL_CONFIG_FILE, CONFIG, sizeof CONFIG);

    printf("warm start: same firmware\n");
    chip_reset(); C.patched = 1; C.running = VERSION;
    CHECK(run() == 1 && C.cmds == 1);

    printf("warm start after a cold one\n");
    chip_reset();
    CHECK(run() == 1);
    C.cmds = 0;
    CHECK(run() == 1 && C.cmds == 1);

    printf("warm start: another firmware is dropped\n");
    chip_reset(); C.patched = 1; C.running = 0x09A98A6B;
    CHECK(run() == 1 && C.drops == 1 && C.done);
    chip_reset(); C.patched = 1; C.running = 0x09A98A6B; C.answer_drop = 1; C.noise = 1;
    CHECK(run() == 1 && C.drops == 1 && C.done);
    chip_reset(); C.patched = 1; C.running = 0x09A98A6B; C.sticky = 1;
    CHECK(run() == 0 && C.drops == 1 && C.frags == 0);
    chip_reset(); C.patched = 1; C.running = 0x09A98A6B; C.gone_op = 0xFC66;
    CHECK(run() == 0 && C.frags == 0);

    printf("other chips get no vendor command\n");
    chip_reset(); C.rom_hci_rev = 0x0E;             /* RTL8761CU */
    CHECK(run() == 0 && C.cmds == 1);
    chip_reset(); C.rom_lmp = 0x8852;
    CHECK(run() == 0 && C.cmds == 1);
    chip_reset(); C.patched = 1; C.running = 0x12345678; C.manufacturer = 0x0A;
    CHECK(run() == 0 && C.cmds == 1);
}

static void test_faults(void)
{
    static const unsigned ops[] = { 0x1001, 0xFC6D, 0xFC20 };
    static unsigned char f[FW_CAP];
    int n = make_fw(f, 2000);
    size_t i;
    int kind;

    put_file(RTL_FW_FILE, f, n);
    put_file(RTL_CONFIG_FILE, CONFIG, sizeof CONFIG);
    printf("faults of the chip\n");
    for (i = 0; i < 3; i++) {
        for (kind = 0; kind < 6; kind++) {
            unsigned *p[] = { &C.mute_op, &C.fail_op, &C.refuse_op, &C.short_op, &C.gone_op, &C.nosend_op };
            long t = g_now;

            chip_reset();
            C.noise = kind == 0;
            C.fault_at = 4;
            *p[kind] = ops[i];
            CHECK(run() == 0);
            CHECK(!C.done);
            if (ops[i] == 0xFC20) CHECK(C.frags >= 4 && C.frags <= 5);
            if (kind == 0) CHECK(g_now - t >= 10000 && g_now - t < 11000);
            else CHECK(g_now - t < 1000);
        }
    }
    printf("the download changes nothing\n");
    chip_reset(); C.reports = 0x000B8761;
    CHECK(run() == 0 && C.done);
    chip_reset(); C.rom_version = 7;
    CHECK(run() == 0 && C.frags == 0);

    printf("faults of the files: the chip is left alone\n");
    chip_reset(); put_file(RTL_FW_FILE, f, n - 1);
    CHECK(run() == 0 && C.cmds == 0);
    chip_reset(); put_file(RTL_FW_FILE, f, 0);
    CHECK(run() == 0 && C.cmds == 0);
    chip_reset(); put_file(RTL_FW_FILE, NULL, 0);
    CHECK(run() == 0 && C.cmds == 0 && strstr(err, RTL_FW_FILE));
    chip_reset(); put_file(RTL_FW_FILE, f, n); put_file(RTL_CONFIG_FILE, CONFIG, 7);
    CHECK(run() == 0 && C.cmds == 0);
    {
        char *big = malloc(600 * 1024), path[200], longdir[700];
        hci_t h = { &OPS, &C };

        memset(big, 1, 600 * 1024);
        chip_reset(); put_file(RTL_FW_FILE, (unsigned char *)big, 600 * 1024);
        CHECK(run() == 0 && C.cmds == 0);
        free(big);
        put_file(RTL_FW_FILE, NULL, 0);
        path_of(path, sizeof path, RTL_FW_FILE);
        mkdir(path, 0700);                          /* a folder with the file's name */
        CHECK(run() == 0 && C.cmds == 0);
        rmdir(path);
        memset(longdir, 'x', sizeof longdir - 1);
        longdir[sizeof longdir - 1] = 0;
        CHECK(rtl_fw_load(&h, longdir, err, sizeof err) == 0);
        CHECK(rtl_fw_load(&h, NULL, err, sizeof err) == 0);
        CHECK(rtl_fw_load(NULL, g_dir, NULL, 0) == 0);
    }
}

static int slurp(const char *dir, const char *name, unsigned char *p, int max)
{
    char path[400];
    FILE *f;
    int n;

    snprintf(path, sizeof path, "%s/%s", dir, name);
    if (!(f = fopen(path, "rb"))) return 0;
    n = (int)fread(p, 1, (size_t)max, f);
    fclose(f);
    return n;
}

static void test_real(const char *dir)
{
    static unsigned char f[200000], cfg[4096], out[80000];
    int n = slurp(dir, RTL_FW_FILE, f, sizeof f), cn = slurp(dir, RTL_CONFIG_FILE, cfg, sizeof cfg), rom, len;
    uint32_t v = 0;

    if (!n) { printf("real firmware: SKIPPED, no %s/%s\n", dir, RTL_FW_FILE); return; }
    printf("real firmware: %d bytes, configuration %d\n", n, cn);
    CHECK(rtl_fw_version(f, n, &v, err, sizeof err) == 1);
    put_file(RTL_FW_FILE, f, n);
    put_file(RTL_CONFIG_FILE, cn ? cfg : NULL, cn);
    for (rom = 0; rom < 2; rom++) {
        len = build(f, n, cfg, cn, (unsigned)rom, out, sizeof out);
        CHECK(len > 4 + cn);
        printf("  version %08lx, ROM version %d: %d bytes\n", (unsigned long)v, rom, len);
        chip_reset(); C.rom_version = rom; C.reports = v;
        CHECK(run() == 1 && C.image_len == len && !memcmp(C.image, out, (size_t)len));
        CHECK(run() == 1 && C.frags == len / 252 + 1);      /* warm: nothing sent again */
    }
}

int main(int argc, char **argv)
{
    ph_clock_hook = clock_hook;
    if (!mkdtemp(g_dir)) { printf("FAIL no temporary folder\n"); return 1; }
    test_parser();
    test_download();
    test_warm();
    test_faults();
    test_real(argc > 1 ? argv[1] : "build/firmware");
    put_file(RTL_FW_FILE, NULL, 0);
    put_file(RTL_CONFIG_FILE, NULL, 0);
    rmdir(g_dir);

    printf(g_fail ? "%d FAILED\n" : "all ok\n", g_fail);
    return g_fail != 0;
}
