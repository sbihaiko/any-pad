/* The file format, the commands and their order follow the Linux driver,
 * drivers/bluetooth/btrtl.c (GPL-2.0-or-later):
 *   Bluetooth support for Realtek devices
 *   Copyright (C) 2015 Endless Mobile, Inc.
 *   Author: Daniel Drake <drake@endlessm.com>
 */
#include "rtl_fw.h"
#include "log.h"
#include "util.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define OP_READ_LOCAL_VERSION 0x1001
#define OP_RTL_DOWNLOAD       0xFC20
#define OP_RTL_DROP_FW        0xFC66
#define OP_RTL_ROM_VERSION    0xFC6D

#define CMD_TIMEOUT 10000       /* Linux's HCI_INIT_TIMEOUT */
#define DROP_WAIT   200         /* for the chip to go back to its ROM */
#define PUMP_SLICE  100

/* What the RTL8761B reports before it is patched. */
#define ROM_LMP_SUBVER 0x8761
#define ROM_HCI_REV    0x000B
#define ROM_HCI_VER    0x0A
#define REALTEK        0x005D   /* Bluetooth company identifier */

#define PROJECT_8761B  14
#define FRAG_LEN       252
#define HEADER_LEN     14       /* signature 8, version 4, number of patches 2 */
#define FW_MAX         (512 * 1024)
#define CONFIG_MAX     4096
#define CONFIG_HEADER  6        /* magic 4, length of the entries 2 */

static const unsigned char SIGNATURE[8] = { 'R', 'e', 'a', 'l', 't', 'e', 'c', 'h' };
static const unsigned char SIGNATURE_V2[8] = { 'R', 'T', 'B', 'T', 'C', 'o', 'r', 'e' };
static const unsigned char EXTENSION[4] = { 0x51, 0x04, 0xFD, 0x77 };
static const unsigned char CONFIG_MAGIC[4] = { 0x55, 0xAB, 0x23, 0x87 };

typedef struct {
    hci_t *hci;
    char *err;
    int errlen;
    int credits;                /* commands the chip can take now */
} loader;

typedef struct {
    unsigned hci_ver, hci_rev, manufacturer, lmp_subver;
} version_info;

static int fail(char *err, int errlen, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static int fail(char *err, int errlen, const char *fmt, ...)
{
    va_list ap;

    if (err && errlen > 0) {
        va_start(ap, fmt);
        vsnprintf(err, (size_t)errlen, fmt, ap);
        va_end(ap);
    }
    return 0;
}

static uint32_t le32(const unsigned char *p) { return (uint32_t)le16(p) | (uint32_t)le16(p + 2) << 16; }

/* ---- the files ------------------------------------------------------------ */

int rtl_fw_version(const unsigned char *fw, int fwlen, uint32_t *version, char *err, int errlen)
{
    int at, project = -1;

    if (fwlen >= 8 && !memcmp(fw, SIGNATURE_V2, 8))
        return fail(err, errlen, "firmware file has format 2, which the RTL8761BU does not use");
    if (fwlen < 8 || memcmp(fw, SIGNATURE, 8))
        return fail(err, errlen, "not a Realtek firmware file");
    if (fwlen < HEADER_LEN + 3 + (int)sizeof EXTENSION)
        return fail(err, errlen, "firmware file is too short (%d bytes)", fwlen);
    at = fwlen - (int)sizeof EXTENSION;
    if (memcmp(fw + at, EXTENSION, sizeof EXTENSION))
        return fail(err, errlen, "firmware file is cut short or damaged (no end mark)");

    /* The instructions before the end mark are read backwards: opcode, length,
     * data. Opcode 0 names the chip, 0xFF ends the list. */
    while (at >= HEADER_LEN + 3) {
        int opcode = fw[at - 1], length = fw[at - 2], data = fw[at - 3];

        at -= 3;
        if (opcode == 0xFF) break;
        if (length == 0) return fail(err, errlen, "firmware file has a malformed end section");
        if (opcode == 0 && length == 1) {
            project = data;
            break;
        }
        at -= length;
    }
    if (project < 0) return fail(err, errlen, "firmware file does not name its chip");
    if (project != PROJECT_8761B)
        return fail(err, errlen, "firmware file is for another chip (project %d, not %d)", project, PROJECT_8761B);
    *version = le32(fw + 8);
    return 1;
}

static int config_ok(const unsigned char *cfg, int len, char *err, int errlen)
{
    int at = CONFIG_HEADER;

    if (len < CONFIG_HEADER || memcmp(cfg, CONFIG_MAGIC, sizeof CONFIG_MAGIC))
        return fail(err, errlen, "not a Realtek configuration file");
    if ((int)le16(cfg + 4) != len - CONFIG_HEADER)
        return fail(err, errlen, "configuration file has the wrong length");
    while (at < len) {              /* entries: offset 2, length 1, data */
        if (len - at < 3 || cfg[at + 2] > len - at - 3)
            return fail(err, errlen, "configuration file has a malformed entry");
        at += 3 + cfg[at + 2];
    }
    return 1;
}

int rtl_fw_build(const unsigned char *fw, int fwlen, const unsigned char *cfg, int cfglen,
                 unsigned rom_version, unsigned char *out, int max, char *err, int errlen)
{
    const unsigned char *ids;
    uint32_t version, offset;
    int n, i, length, tables;

    if (!rtl_fw_version(fw, fwlen, &version, err, errlen)) return 0;
    if (cfglen > 0 && !config_ok(cfg, cfglen, err, errlen)) return 0;

    /* Three tables follow the header: chip ids (2 bytes each), patch lengths
     * (2) and patch offsets (4). */
    ids = fw + HEADER_LEN;
    n = (int)le16(fw + 12);
    tables = HEADER_LEN + 8 * n;
    if (fwlen < tables + 3 + (int)sizeof EXTENSION)
        return fail(err, errlen, "firmware file is too short for its %d patches", n);
    for (i = 0; i < n; i++)
        if (le16(ids + 2 * i) == rom_version + 1) break;
    if (i == n) return fail(err, errlen, "firmware file has no patch for ROM version %u", rom_version);

    length = (int)le16(ids + 2 * n + 2 * i);
    offset = le32(ids + 4 * n + 4 * i);
    if (length < 4 || offset < (uint32_t)tables || offset > (uint32_t)fwlen
        || length > fwlen - (int)offset)
        return fail(err, errlen, "firmware file has a patch outside its bounds");
    if (cfglen < 0) cfglen = 0;
    if (max < length || max - length < cfglen)
        return fail(err, errlen, "firmware is too large (%d bytes)", length);

    memcpy(out, fw + offset, (size_t)length - 4);
    memcpy(out + length - 4, fw + 8, 4);
    if (cfglen) memcpy(out + length, cfg, (size_t)cfglen);
    return length + cfglen;
}

/* Returns the file's length with its contents in *out (to be freed), -1 if it
 * cannot be opened, 0 with the reason in err if it cannot be used. */
static int read_file(const char *dir, const char *name, int max, unsigned char **out, char *err, int errlen)
{
    char path[512];
    unsigned char *p;
    FILE *f;
    size_t n;
    int k = snprintf(path, sizeof path, "%s/%s", dir, name), bad;

    *out = NULL;
    if (k < 0 || k >= (int)sizeof path) return fail(err, errlen, "path of %s is too long", name);
    if (!(f = fopen(path, "rb"))) {
        fail(err, errlen, "cannot open %s", path);
        return -1;
    }
    if (!(p = malloc((size_t)max + 1))) {
        fclose(f);
        return fail(err, errlen, "out of memory");
    }
    n = fread(p, 1, (size_t)max + 1, f);
    bad = ferror(f);
    fclose(f);
    if (bad || n == 0 || n > (size_t)max) {
        free(p);
        return fail(err, errlen, "%s %s", path, bad ? "cannot be read" : n ? "is too large" : "is empty");
    }
    *out = p;
    return (int)n;
}

/* ---- commands ------------------------------------------------------------- */

/* Takes the queued packets until the answer to opcode. Returns 1 with the event
 * in ev, 0 if it is not there yet. opcode 0 (no command has it) only drains. */
static int take_answer(loader *l, unsigned opcode, unsigned char *ev, int max, int *len)
{
    hci_t *h = l->hci;
    unsigned char acl[HCI_PKT_MAX];
    int n;

    while (h->ops->next_acl && h->ops->next_acl(h->ctx, acl, sizeof acl) > 0) ;
    while ((n = h->ops->next_event(h->ctx, ev, max)) > 0) {
        if (n < 2 || n < 2 + ev[1]) continue;           /* cut short */
        n = 2 + ev[1];
        if (ev[0] == 0x0E && n >= 5) {                  /* Command Complete */
            l->credits = ev[2];
            if (opcode && le16(ev + 3) == opcode) { *len = n; return 1; }
        } else if (ev[0] == 0x0F && n >= 6) {           /* Command Status */
            l->credits = ev[3];
            /* Status 0 only says that the command is under way. */
            if (opcode && le16(ev + 4) == opcode && ev[2]) { *len = n; return 1; }
        }
    }
    return 0;
}

/* Sends a command and waits for its Command Complete, which must carry exactly
 * want bytes, the first a status of 0. They are copied to rp. */
static int command(loader *l, unsigned opcode, const void *params, int plen, unsigned char *rp, int want)
{
    hci_t *h = l->hci;
    unsigned char ev[2 + 255];
    long deadline = now_ms() + CMD_TIMEOUT, left;
    int n = 0, sent = 0;

    for (;;) {
        if (take_answer(l, sent ? opcode : 0, ev, sizeof ev, &n)) break;
        if (!sent && l->credits > 0) {
            if (!h->ops->cmd(h->ctx, opcode, params, plen))
                return fail(l->err, l->errlen, "command %04x could not be sent", opcode);
            sent = 1;
        }
        left = deadline - now_ms();
        if (left <= 0) return fail(l->err, l->errlen, "no answer to command %04x", opcode);
        if (h->ops->pump(h->ctx, left < PUMP_SLICE ? (int)left : PUMP_SLICE) < 0)
            return fail(l->err, l->errlen, "the adapter went away during command %04x", opcode);
    }
    if (ev[0] == 0x0F) return fail(l->err, l->errlen, "command %04x refused (status %02x)", opcode, ev[2]);
    if (n > 5 && ev[5]) return fail(l->err, l->errlen, "command %04x failed (status %02x)", opcode, ev[5]);
    if (n - 5 != want)
        return fail(l->err, l->errlen, "answer to command %04x has %d bytes, not %d", opcode, n - 5, want);
    memcpy(rp, ev + 5, (size_t)want);
    return 1;
}

static int read_version(loader *l, version_info *v)
{
    unsigned char rp[9];

    if (!command(l, OP_READ_LOCAL_VERSION, NULL, 0, rp, sizeof rp)) return 0;
    v->hci_ver = rp[1];
    v->hci_rev = le16(rp + 2);
    v->manufacturer = le16(rp + 5);
    v->lmp_subver = le16(rp + 7);
    log_line("rtl: hci_ver %02x hci_rev %04x manufacturer %04x lmp_subver %04x",
             v->hci_ver, v->hci_rev, v->manufacturer, v->lmp_subver);
    return 1;
}

static uint32_t running(const version_info *v) { return (uint32_t)v->hci_rev << 16 | v->lmp_subver; }

static int is_rom(const version_info *v)
{
    return v->lmp_subver == ROM_LMP_SUBVER && v->hci_rev == ROM_HCI_REV && v->hci_ver == ROM_HCI_VER;
}

/* The LMP subversions of Realtek chips that run from their ROM. */
static int is_rom_subver(unsigned s)
{
    static const unsigned short k[] = { 0x1200, 0x8703, 0x8723, 0x8761, 0x8821, 0x8822, 0x8851, 0x8852, 0x8922 };
    size_t i;

    for (i = 0; i < sizeof k / sizeof *k; i++)
        if (k[i] == s) return 1;
    return 0;
}

/* Sends the chip back to its ROM. The chip may not answer this command, so the
 * wait is by time. */
static int drop_firmware(loader *l)
{
    hci_t *h = l->hci;
    unsigned char ev[2 + 255];
    long deadline = now_ms() + DROP_WAIT, left;
    int n;

    if (!h->ops->cmd(h->ctx, OP_RTL_DROP_FW, NULL, 0))
        return fail(l->err, l->errlen, "command %04x could not be sent", OP_RTL_DROP_FW);
    while ((left = deadline - now_ms()) > 0) {
        if (h->ops->pump(h->ctx, (int)left) < 0)
            return fail(l->err, l->errlen, "the adapter went away while it dropped its firmware");
        take_answer(l, 0, ev, sizeof ev, &n);
    }
    l->credits = 1;
    return 1;
}

/* Fragments are numbered 0..0x7F, then 1..0x7F again; bit 7 marks the last. As
 * in Linux, a length that is a multiple of FRAG_LEN ends on an empty one. */
static int download(loader *l, const unsigned char *data, int len)
{
    unsigned char p[1 + FRAG_LEN], rp[2];
    int count = len / FRAG_LEN + 1, index = 0, i;

    for (i = 0; i < count; i++) {
        int last = i == count - 1, n = last ? len % FRAG_LEN : FRAG_LEN;

        p[0] = (unsigned char)(index | (last ? 0x80 : 0));
        index = index == 0x7F ? 1 : index + 1;
        memcpy(p + 1, data + i * FRAG_LEN, (size_t)n);
        if (!command(l, OP_RTL_DOWNLOAD, p, 1 + n, rp, sizeof rp)) {
            log_line("rtl: download stopped at fragment %d of %d", i + 1, count);
            return 0;
        }
    }
    return 1;
}

static int load(loader *l, const unsigned char *fw, int fwlen, const unsigned char *cfg, int cfglen)
{
    unsigned char rp[2], *image;
    version_info v;
    uint32_t version;
    int max = 0xFFFF + CONFIG_MAX, len, ok;

    if (!rtl_fw_version(fw, fwlen, &version, l->err, l->errlen)) return 0;
    if (!read_version(l, &v)) return 0;
    if (!is_rom(&v)) {
        if (v.manufacturer != REALTEK || is_rom_subver(v.lmp_subver))
            return fail(l->err, l->errlen, "not an RTL8761BU (manufacturer %04x, hci_rev %04x, lmp_subver %04x)",
                        v.manufacturer, v.hci_rev, v.lmp_subver);
        if (running(&v) == version) {
            log_line("rtl: firmware %08lx is already loaded", (unsigned long)version);
            return 1;
        }
        log_line("rtl: the chip runs firmware %08lx, not %08lx: dropping it",
                 (unsigned long)running(&v), (unsigned long)version);
        if (!drop_firmware(l) || !read_version(l, &v)) return 0;
        if (!is_rom(&v))
            return fail(l->err, l->errlen, "the chip keeps firmware %08lx: unplug the adapter and plug it in again",
                        (unsigned long)running(&v));
    }

    if (!command(l, OP_RTL_ROM_VERSION, NULL, 0, rp, sizeof rp)) return 0;
    if (!(image = malloc((size_t)max))) return fail(l->err, l->errlen, "out of memory");
    len = rtl_fw_build(fw, fwlen, cfg, cfglen, rp[1], image, max, l->err, l->errlen);
    if (len > 0)
        log_line("rtl: ROM version %u, sending firmware %08lx (%d bytes, %d of configuration)",
                 rp[1], (unsigned long)version, len, cfglen);
    ok = len > 0 && download(l, image, len);
    free(image);
    if (!ok || !read_version(l, &v)) return 0;
    if (running(&v) != version)
        return fail(l->err, l->errlen, "the chip reports %08lx after the download, not %08lx",
                    (unsigned long)running(&v), (unsigned long)version);
    log_line("rtl: firmware %08lx loaded", (unsigned long)version);
    return 1;
}

int rtl_fw_load(hci_t *hci, const char *dir, char *err, int errlen)
{
    loader l = { hci, err, errlen, 1 };
    unsigned char *fw = NULL, *cfg = NULL;
    int fwlen, cfglen, ok = 0;

    fail(err, errlen, "%s", "");
    if (!hci || !hci->ops || !dir) return fail(err, errlen, "no adapter or no firmware folder");
    fwlen = read_file(dir, RTL_FW_FILE, FW_MAX, &fw, err, errlen);
    if (fwlen <= 0) return 0;
    cfglen = read_file(dir, RTL_CONFIG_FILE, CONFIG_MAX, &cfg, err, errlen);
    if (cfglen < 0) {
        log_line("rtl: no %s, going on without it", RTL_CONFIG_FILE);
        fail(err, errlen, "%s", "");
        cfglen = 0;
        ok = 1;
    } else if (cfglen > 0) {
        ok = config_ok(cfg, cfglen, err, errlen);
    }
    ok = ok && load(&l, fw, fwlen, cfg, cfglen);
    free(fw);
    free(cfg);
    return ok;
}
