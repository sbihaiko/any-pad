/* The endpoint picker against the PS5's real descriptor, and event reassembly. */
#include "../src/evstream.h"
#include "../src/usb_desc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static int load_fixture(const char *path, uint8_t *out, int max)
{
    char line[256];
    FILE *f = fopen(path, "r");
    int n = 0;

    if (!f) return -1;
    while (fgets(line, sizeof line, f)) {
        char *p = line;
        if (line[0] == '#') continue;
        while (*p) {
            unsigned v;
            while (*p == ' ' || *p == '\n') p++;
            if (!*p) break;
            if (sscanf(p, "%2x", &v) != 1) break;
            if (n < max) out[n++] = (uint8_t)v;
            p += 2;
        }
    }
    fclose(f);
    return n;
}

static void test_descriptor(void)
{
    uint8_t cfg[512];
    hci_function f[HCI_FUNCTIONS_MAX];
    int len = load_fixture("tests/fixtures/ps5_fw1001_config_descriptor.hex", cfg, sizeof cfg), n, i;

    printf("endpoints from the PS5 fat / firmware 10.01 descriptor\n");
    CHECK(len == 474);
    n = usb_find_hci_functions(cfg, len, f);
    CHECK(n == 2);                                  /* two HCI functions, voice interfaces skipped */
    if (n == 2) {
        /* function A: interface 0 */
        CHECK(f[0].iface == 0);
        CHECK(f[0].ep_events == 0x81 && f[0].mps_events == 16);     /* interrupt IN */
        CHECK(f[0].ep_acl_in == 0x82 && f[0].mps_acl_in == 512);    /* bulk IN */
        CHECK(f[0].ep_acl_out == 0x01 && f[0].mps_acl_out == 512);  /* first bulk OUT */
        CHECK(f[0].n_other == 2 && f[0].other[0] == 0x02 && f[0].other[1] == 0x8F);
        /* function B: interface 3 */
        CHECK(f[1].iface == 3);
        CHECK(f[1].ep_events == 0x8C && f[1].ep_acl_in == 0x8D && f[1].ep_acl_out == 0x0B);
    }

    printf("ACL out: the spare OUT numbered like the IN on the MediaTek chip, the first otherwise\n");
    if (n == 2) CHECK(usb_spare_acl_out(&f[0]) == 0x02);     /* 0x82 in -> 0x02, as AnyPad always used */
    {
        hci_function m;
        memset(&m, 0, sizeof m);
        m.ep_events = 0x81; m.ep_acl_in = 0x82; m.ep_acl_out = 0x02;     /* first OUT already pairs */
        m.n_other = 1; m.other[0] = 0x01;
        CHECK(usb_spare_acl_out(&m) == 0);
        m.ep_acl_out = 0x01; m.other[0] = 0x03;                          /* a spare that does not pair */
        CHECK(usb_spare_acl_out(&m) == 0);
        m.n_other = 0;                                                   /* no spare at all */
        CHECK(usb_spare_acl_out(&m) == 0);
        CHECK(usb_spare_acl_out(NULL) == 0);
    }

    printf("a truncated or malformed descriptor never reads past its end\n");
    for (i = 0; i <= len; i += 7) usb_find_hci_functions(cfg, i, f);
    cfg[30] = 0;                                    /* a zero-length descriptor: stop */
    CHECK(usb_find_hci_functions(cfg, len, f) <= HCI_FUNCTIONS_MAX);
    CHECK(usb_find_hci_functions(cfg, 0, f) == 0);
}

/* The usual layout of a full-speed adapter, as the UB500 has it: events and ACL
 * on interface 0, voice on interface 1 with six alternate settings. Built
 * here from that layout, not read from a device. */
static int adapter_descriptor(uint8_t *out)
{
    static const uint8_t head[] = {
        9, 2, 0, 0, 2, 1, 0, 0xE0, 250,
        9, 4, 0, 0, 3, 0xE0, 1, 1, 4,
        7, 5, 0x81, 3, 16, 0, 1,
        7, 5, 0x02, 2, 64, 0, 0,
        7, 5, 0x82, 2, 64, 0, 0,
    };
    static const uint8_t sizes[6] = { 0, 9, 17, 25, 33, 49 };
    int n = sizeof head, alt;

    memcpy(out, head, sizeof head);
    for (alt = 0; alt < 6; alt++) {
        const uint8_t v[] = { 9, 4, 1, (uint8_t)alt, 2, 0xE0, 1, 1, 4,
                              7, 5, 0x03, 1, sizes[alt], 0, 1, 7, 5, 0x83, 1, sizes[alt], 0, 1 };
        memcpy(out + n, v, sizeof v);
        n += (int)sizeof v;
    }
    out[2] = (uint8_t)n;
    return n;
}

static void test_adapter(void)
{
    uint8_t cfg[512];
    hci_function f[HCI_FUNCTIONS_MAX];
    int len = adapter_descriptor(cfg);

    printf("endpoints of an adapter: interface 0, the voice interface is not taken\n");
    CHECK(len == 177);
    CHECK(usb_find_hci_functions(cfg, len, f) == 1);
    CHECK(f[0].iface == 0);
    CHECK(f[0].ep_events == 0x81 && f[0].mps_events == 16);
    CHECK(f[0].ep_acl_in == 0x82 && f[0].mps_acl_in == 64);
    CHECK(f[0].ep_acl_out == 0x02 && f[0].mps_acl_out == 64);
    CHECK(f[0].n_other == 0);
    CHECK(usb_spare_acl_out(&f[0]) == 0);
}

typedef struct { uint8_t ev[8][300]; int len[8]; int n; } sink;

static void emit(void *ctx, const uint8_t *e, int len)
{
    sink *s = ctx;
    if (s->n < 8) {
        memcpy(s->ev[s->n], e, (size_t)len);
        s->len[s->n++] = len;
    }
}

static void test_evstream(void)
{
    evstream es;
    sink s;
    uint8_t big[257], two[40];
    int i;

    printf("event reassembly\n");
    evstream_init(&es);
    memset(&s, 0, sizeof s);

    /* one short event in one piece */
    {
        static const uint8_t cc[] = { 0x0E, 0x0B, 0x01, 0x05, 0x10, 0x00, 0xFD, 0x03, 0xF0, 0x08, 0x00, 0x08, 0x00 };
        evstream_feed(&es, cc, 13, 1000, emit, &s);
        CHECK(s.n == 1 && s.len[0] == 13 && memcmp(s.ev[0], cc, 13) == 0);
    }

    /* a 255+2 byte event in 16-byte pieces */
    s.n = 0;
    big[0] = 0x2F;
    big[1] = 255;
    for (i = 2; i < 257; i++) big[i] = (uint8_t)i;
    for (i = 0; i < 257; i += 16) evstream_feed(&es, big + i, 257 - i < 16 ? 257 - i : 16, 2000 + i, emit, &s);
    CHECK(s.n == 1 && s.len[0] == 257 && memcmp(s.ev[0], big, 257) == 0);

    /* two events in one piece, and one split across two */
    s.n = 0;
    memset(two, 0, sizeof two);
    two[0] = 0x0F; two[1] = 4;                      /* command status: 6 bytes */
    two[8] = 0x13; two[9] = 5;                      /* number of completed packets: 7 bytes */
    two[6] = 0x0E; two[7] = 0;                      /* a bare 2-byte event between */
    evstream_feed(&es, two, 8, 3000, emit, &s);
    CHECK(s.n == 2 && s.len[0] == 6 && s.len[1] == 2);
    evstream_feed(&es, two + 8, 3, 3001, emit, &s);
    CHECK(s.n == 2);                                /* half an event waits */
    evstream_feed(&es, two + 11, 4, 3002, emit, &s);
    CHECK(s.n == 3 && s.len[2] == 7);

    /* a lost piece: the half event is given up on, the next one is fine */
    s.n = 0;
    evstream_feed(&es, big, 16, 4000, emit, &s);    /* the start of a long event */
    CHECK(s.n == 0);
    {
        static const uint8_t cs[] = { 0x0F, 0x04, 0x00, 0x01, 0x05, 0x04 };
        evstream_feed(&es, cs, 6, 4500, emit, &s);  /* 500 ms later: the old one is dropped */
        CHECK(es.dropped == 1);
        CHECK(s.n == 1 && s.len[0] == 6 && memcmp(s.ev[0], cs, 6) == 0);
    }

    /* noise cannot overrun the buffer */
    for (i = 0; i < 1000; i++) {
        uint8_t junk[16];
        memset(junk, 0xFF, sizeof junk);
        evstream_feed(&es, junk, 16, 5000 + i, emit, &s);
    }
    CHECK(es.len < (int)sizeof es.buf);
}

typedef struct { int n, len[8]; uint8_t first[8], last[8]; } acl_sink;

static void acl_emit(void *ctx, const uint8_t *p, int len)
{
    acl_sink *s = ctx;
    if (s->n < 8) {
        s->len[s->n] = len;
        s->first[s->n] = p[4];
        s->last[s->n++] = p[len - 1];
    }
}

static int acl_packet(uint8_t *out, int payload, uint8_t first, uint8_t last)
{
    memset(out, 0, (size_t)(4 + payload));
    out[0] = 0x01;
    out[1] = 0x20;
    out[2] = (uint8_t)payload;
    out[3] = (uint8_t)(payload >> 8);
    out[4] = first;
    out[3 + payload] = last;
    return 4 + payload;
}

static void test_aclstream(void)
{
    static aclstream as;
    acl_sink s;
    uint8_t b[2048];
    int n, i;

    printf("ACL packets from bulk reads\n");
    memset(&s, 0, sizeof s);
    n = acl_packet(b, 60, 1, 2);                    /* 64 bytes: no short packet ends it ... */
    n += acl_packet(b + n, 20, 3, 4);               /* ... so the next one is in the same read */
    aclstream_feed(&as, b, n, 1, acl_emit, &s);
    CHECK(s.n == 2 && s.len[0] == 64 && s.len[1] == 24);
    CHECK(s.first[1] == 3 && s.last[1] == 4);

    memset(&s, 0, sizeof s);
    n = acl_packet(b, 1021, 5, 6);                  /* 1025 bytes: longer than one read */
    aclstream_feed(&as, b, 1024, 0, acl_emit, &s);
    CHECK(s.n == 0);
    aclstream_feed(&as, b + 1024, n - 1024, 1, acl_emit, &s);
    CHECK(s.n == 1 && s.len[0] == 1025 && s.first[0] == 5 && s.last[0] == 6);

    memset(&s, 0, sizeof s);                        /* every split, the header included */
    n = acl_packet(b, 12, 7, 8);
    for (i = 1; i < n; i++) {
        s.n = 0;
        aclstream_feed(&as, b, i, 0, acl_emit, &s);
        CHECK(s.n == 0);
        aclstream_feed(&as, b + i, n - i, 1, acl_emit, &s);
        CHECK(s.n == 1 && s.len[0] == 16 && s.first[0] == 7 && s.last[0] == 8);
    }
    CHECK(as.dropped == 0);

    s.n = 0;                                        /* cut short: dropped, the next one is fine */
    aclstream_feed(&as, b, 10, 1, acl_emit, &s);
    CHECK(s.n == 0 && as.dropped == 1 && as.len == 0);
    aclstream_feed(&as, b, n, 1, acl_emit, &s);
    CHECK(s.n == 1 && s.len[0] == 16);

    s.n = 0;                                        /* an empty packet, then noise */
    memset(b, 0, 4);
    aclstream_feed(&as, b, 4, 1, acl_emit, &s);
    CHECK(as.len == 0);
    memset(b, 0xFF, sizeof b);
    for (i = 0; i < 100; i++) aclstream_feed(&as, b, 1024, 0, acl_emit, &s);
    CHECK(as.len <= ACLSTREAM_MAX);
}

int main(void)
{
    test_descriptor();
    test_adapter();
    test_aclstream();
    test_evstream();
    printf(g_fail ? "%d check(s) failed\n" : "all usb checks passed\n", g_fail);
    return g_fail != 0;
}
