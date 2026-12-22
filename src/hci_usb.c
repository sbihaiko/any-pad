#include "bt_pick.h"
#include "evstream.h"
#include "hci_usb.h"
#include "log.h"
#include "usb_desc.h"
#include "util.h"

#include <sys/ioctl.h>
#include <sys/types.h>

#include <dev/usb/usb.h>
#include <dev/usb/usb_ioctl.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/* Where to look: /dev/ugen<bus>.<address>. The address changes each time the
 * adapter is plugged in. Address 1 is each bus's root hub. */
#define N_BUS       8
#define N_ADDR      128
#define BUSY_TRIES  4       /* looks at a node another program has open ... */
#define BUSY_WAIT   100     /* ... and ms between them */

/* Reads kept pending. Nobody else reads the adapter, and it holds a packet
 * until a read asks for it, so these only have to cover the time between two
 * pumps. */
#define N_EVENT_RD  8
#define N_ACL_RD    8
#define XFER_BUF    HCI_PKT_MAX
/* A whole number of USB packets (64 bytes at full speed, 512 at high speed):
 * a read that ends inside a packet fails. */
#define ACL_READ    1024

#define X_ACL_OUT   (N_EVENT_RD + N_ACL_RD)
#define N_XFER      (X_ACL_OUT + 1)

#define ST_STALLED  22      /* USB_ERR_STALLED */

#define RING        64

typedef struct {
    unsigned char pkt[RING][HCI_PKT_MAX];
    int len[RING];
    int head, count;
} ring;

typedef struct {
    int fd;
    struct usb_fs_endpoint ep[N_XFER];
    void *bufp[N_XFER][1];
    uint32_t lenp[N_XFER][1];
    unsigned char buf[N_XFER][XFER_BUF];
    unsigned char busy[N_XFER];
    int n_event, n_acl;             /* reads actually opened */
    long t_topup;                   /* when the missing reads were last tried again */
    int dead;                       /* the device went away */
    ring events, acl;

    /* The HCI function in use and its endpoints. */
    int iface;                      /* its interface number: where commands go */
    uint8_t ep_events, ep_acl_in, ep_acl_out;
    int out_done_logged;
    int ev_read_len;                /* one packet of the events endpoint */
    int n_functions;                /* how many the adapter has, for the log */
    evstream es;
    aclstream as;

    char node[24];                  /* the device node in use */

    /* What was seen, for diag(). */
    struct usb_device_descriptor dd;
    int dd_ok;
    unsigned reads_done, reads_empty, status_hist[48];
    unsigned events_seen, acl_seen;
    unsigned char sample[12][24];
    int sample_len[12], n_sample;
    unsigned char last_cmd[40];
    int last_cmd_len;
    int first_idx, first_len, first_frames;     /* the first read to finish */
    unsigned char first_bytes[16];
} usb_ctx;

static usb_ctx g_ctx;

/* ---- packet rings -------------------------------------------------------- */

static void ring_put(ring *r, const unsigned char *p, int n)
{
    if (n > HCI_PKT_MAX) n = HCI_PKT_MAX;
    if (r->count == RING) {             /* full: the oldest goes */
        r->head = (r->head + 1) % RING;
        r->count--;
    }
    {
        int slot = (r->head + r->count) % RING;
        memcpy(r->pkt[slot], p, (size_t)n);
        r->len[slot] = n;
        r->count++;
    }
}

static int ring_get(ring *r, unsigned char *out, int max)
{
    int n;

    if (!r->count) return 0;
    n = r->len[r->head] < max ? r->len[r->head] : max;
    memcpy(out, r->pkt[r->head], (size_t)n);
    r->head = (r->head + 1) % RING;
    r->count--;
    return n;
}

/* ---- transfers ----------------------------------------------------------- */

static int xfer_open_quiet(usb_ctx *c, int index, int ep_addr, int size)
{
    struct usb_fs_open op;

    memset(&op, 0, sizeof op);
    op.ep_index = (uint8_t)index;
    op.ep_no = (uint8_t)ep_addr;
    op.max_bufsize = (uint32_t)size;
    op.max_frames = 1;
    return ioctl(c->fd, USB_FS_OPEN, &op) == 0;
}

static int xfer_open(usb_ctx *c, int index, int ep_addr, int size)
{
    struct usb_fs_open op;

    memset(&op, 0, sizeof op);
    op.ep_index = (uint8_t)index;
    op.ep_no = (uint8_t)ep_addr;
    op.max_bufsize = (uint32_t)size;
    op.max_frames = 1;
    if (ioctl(c->fd, USB_FS_OPEN, &op) != 0) {
        log_line("usb: open endpoint %#x as transfer %d: errno %d", ep_addr, index, errno);
        return 0;
    }
    return 1;
}

static int xfer_start(usb_ctx *c, int index, int length)
{
    struct usb_fs_start st;

    c->lenp[index][0] = (uint32_t)length;
    c->ep[index].nFrames = 1;
    c->ep[index].aFrames = 0;
    c->ep[index].status = 0;
    memset(&st, 0, sizeof st);
    st.ep_index = (uint8_t)index;
    if (ioctl(c->fd, USB_FS_START, &st) != 0) {
        log_line("usb: start transfer %d: errno %d", index, errno);
        if (errno == ENXIO || errno == ENODEV || errno == EIO || errno == EBADF) c->dead = 1;
        return 0;
    }
    c->busy[index] = 1;
    return 1;
}

static void event_done(void *ctx, const uint8_t *ev, int len)
{
    usb_ctx *c = ctx;

    c->events_seen++;
    if (c->n_sample < 12) {
        int k = len < 24 ? len : 24;
        memcpy(c->sample[c->n_sample], ev, (size_t)k);
        c->sample_len[c->n_sample++] = k;
    }
    ring_put(&c->events, ev, len);
}

static void acl_done(void *ctx, const uint8_t *pkt, int len)
{
    usb_ctx *c = ctx;

    c->acl_seen++;
    ring_put(&c->acl, pkt, len);
}

static void split_read(usb_ctx *c, int index)
{
    const unsigned char *p = c->buf[index];
    int n = (int)c->lenp[index][0];

    if (index >= N_EVENT_RD) {
        aclstream_feed(&c->as, p, n, n < ACL_READ, acl_done, c);
        return;
    }
    /* A piece of the event stream. No piece goes to another reader, so a half
     * event is not timed out (the clock stays at 0): its rest may be read late
     * only because AnyPad was busy. A short USB packet ends an event, so a
     * half one left after it is dropped. */
    evstream_feed(&c->es, p, n, 0, event_done, c);
    if (n < c->ev_read_len && c->es.len) {
        c->es.len = 0;
        c->es.dropped++;
    }
}

static int gone(int err)
{
    return err == ENXIO || err == ENODEV || err == EBADF;
}

/* Collects the finished transfers. Returns 1 if any read brought data. */
static int reap(usb_ctx *c)
{
    struct usb_fs_complete done;
    int any = 0;

    for (;;) {
        int i;

        memset(&done, 0, sizeof done);
        if (ioctl(c->fd, USB_FS_COMPLETE, &done) != 0) {
            /* EBUSY: nothing finished. With every read pending, this is the
             * only call that tells the adapter was unplugged. */
            if (gone(errno)) c->dead = 1;
            break;
        }
        i = done.ep_index;
        if (i >= N_XFER) continue;
        c->busy[i] = 0;
        if (c->ep[i].status == ST_STALLED) c->ep[i].flags |= USB_FS_FLAG_CLEAR_STALL;
        else c->ep[i].flags &= (uint16_t)~USB_FS_FLAG_CLEAR_STALL;
        if (i == X_ACL_OUT) {
            if (c->ep[i].status)
                log_line("usb: ACL out status %u", (unsigned)c->ep[i].status);
            else if (!c->out_done_logged) {
                c->out_done_logged = 1;
                log_line("usb: first ACL packet written on endpoint %#x", c->ep_acl_out);
            }
            continue;
        }
        if (c->reads_done == 0) {
            int n = (int)c->lenp[i][0];
            c->first_idx = i;
            c->first_len = n;
            c->first_frames = c->ep[i].aFrames;
            memcpy(c->first_bytes, c->buf[i], n < 16 ? (size_t)n : 16);
        }
        c->reads_done++;
        {
            unsigned st = (unsigned)c->ep[i].status;
            c->status_hist[st < 47 ? st : 47]++;
        }
        if (c->ep[i].status == 0 && c->ep[i].aFrames) {
            split_read(c, i);
            any = 1;
            continue;
        }
        if (c->reads_empty++ == 0)
            log_line("usb: a read of %s failed, status %u", i < N_EVENT_RD ? "events" : "ACL",
                     (unsigned)c->ep[i].status);
        if (i < N_EVENT_RD) c->es.len = 0;      /* the rest of a half packet is lost with it */
        else c->as.len = 0;
    }
    return any;
}

/* If the kernel gave fewer reads than wanted, the missing ones are asked for
 * again every few seconds. */
static void topup_reads(usb_ctx *c)
{
    long now = now_ms();
    int before_e = c->n_event, before_a = c->n_acl;

    if (c->n_event >= N_EVENT_RD && c->n_acl >= N_ACL_RD) return;
    if (now - c->t_topup < 5000) return;
    c->t_topup = now;
    while (c->n_event < N_EVENT_RD && xfer_open_quiet(c, c->n_event, c->ep_events, XFER_BUF)) c->n_event++;
    while (c->n_acl < N_ACL_RD && xfer_open_quiet(c, N_EVENT_RD + c->n_acl, c->ep_acl_in, ACL_READ)) c->n_acl++;
    if (c->n_event != before_e || c->n_acl != before_a)
        log_line("usb: more reads opened: %d event and %d ACL (wanted %d and %d)", c->n_event, c->n_acl,
                 N_EVENT_RD, N_ACL_RD);
}

static int op_missing_reads(void *ctx)
{
    usb_ctx *c = ctx;

    return (N_EVENT_RD - c->n_event) + (N_ACL_RD - c->n_acl);
}

static void keep_reads_pending(usb_ctx *c)
{
    int i;

    topup_reads(c);
    /* One USB packet per event read: an event whose length is a multiple of
     * the packet size does not end on a short packet, and a longer read would
     * hold it back until the next event. */
    for (i = 0; i < c->n_event; i++)
        if (!c->busy[i]) xfer_start(c, i, c->ev_read_len);
    for (i = 0; i < c->n_acl; i++)
        if (!c->busy[N_EVENT_RD + i]) xfer_start(c, N_EVENT_RD + i, ACL_READ);
}

/* ---- hci_ops ------------------------------------------------------------- */

static int op_cmd(void *ctx, unsigned opcode, const void *params, int plen)
{
    usb_ctx *c = ctx;
    struct usb_ctl_request req;
    unsigned char pkt[3 + 255];

    if (plen < 0 || plen > 255) return 0;
    put16(pkt, opcode);
    pkt[2] = (unsigned char)plen;
    if (plen) memcpy(pkt + 3, params, (size_t)plen);
    c->last_cmd_len = 3 + plen < (int)sizeof c->last_cmd ? 3 + plen : (int)sizeof c->last_cmd;
    memcpy(c->last_cmd, pkt, (size_t)c->last_cmd_len);

    memset(&req, 0, sizeof req);
    req.ucr_data = pkt;
    req.ucr_request.bmRequestType = UT_WRITE_CLASS_DEVICE;
    req.ucr_request.bRequest = 0;
    USETW(req.ucr_request.wValue, 0);
    USETW(req.ucr_request.wIndex, c->iface);
    USETW(req.ucr_request.wLength, 3 + plen);
    if (ioctl(c->fd, USB_DO_REQUEST, &req) != 0) {
        log_line("usb: command %#06x: errno %d", opcode, errno);
        if (errno == ENXIO || errno == ENODEV || errno == EIO || errno == EBADF) c->dead = 1;
        return 0;
    }
    return 1;
}

static int op_acl_send(void *ctx, const unsigned char *pkt, int len)
{
    usb_ctx *c = ctx;
    long deadline = now_ms() + 500;

    if (len < 4 || len > XFER_BUF) return 0;
    while (c->busy[X_ACL_OUT]) {
        reap(c);
        if (!c->busy[X_ACL_OUT]) break;
        if (c->dead) return 0;
        if (now_ms() >= deadline) {
            log_line("usb: ACL out still busy");
            return 0;
        }
        usleep(500);
    }
    memcpy(c->buf[X_ACL_OUT], pkt, (size_t)len);
    return xfer_start(c, X_ACL_OUT, len);
}

static int op_pump(void *ctx, int timeout_ms)
{
    usb_ctx *c = ctx;
    long deadline = now_ms() + timeout_ms;

    for (;;) {
        int any;

        if (c->dead) return -1;
        keep_reads_pending(c);
        any = reap(c);
        if (c->events.count || c->acl.count) return 1;
        if (now_ms() >= deadline) return c->dead ? -1 : 0;
        if (!any) usleep(1000);
    }
}

static int op_next_event(void *ctx, unsigned char *out, int max)
{
    return ring_get(&((usb_ctx *)ctx)->events, out, max);
}

static int op_next_acl(void *ctx, unsigned char *out, int max)
{
    return ring_get(&((usb_ctx *)ctx)->acl, out, max);
}

static void op_close(void *ctx)
{
    usb_ctx *c = ctx;
    struct usb_fs_uninit un;

    if (c->fd < 0) return;
    {
        /* Stop every pending transfer first, so that releasing them cannot
         * wait on reads that would only finish with more traffic. */
        struct usb_fs_stop st;
        int i;
        for (i = 0; i < N_XFER; i++) {
            if (!c->busy[i]) continue;
            memset(&st, 0, sizeof st);
            st.ep_index = (uint8_t)i;
            ioctl(c->fd, USB_FS_STOP, &st);
            c->busy[i] = 0;
        }
    }
    memset(&un, 0, sizeof un);
    ioctl(c->fd, USB_FS_UNINIT, &un);
    close(c->fd);
    c->fd = -1;
}

/* Why the controller may not be answering: what the device is, whether
 * anything at all came in, in which state the transfers finished, and the
 * first events. */
static void op_diag(void *ctx)
{
    usb_ctx *c = ctx;
    char hex[3 * 24 + 1];
    unsigned i;
    int k, j;

    if (c->dd_ok)
        log_line("diag: device %04x:%04x class %02x/%02x/%02x, USB %04x, %d endpoint-0 bytes",
                 UGETW(c->dd.idVendor), UGETW(c->dd.idProduct), c->dd.bDeviceClass,
                 c->dd.bDeviceSubClass, c->dd.bDeviceProtocol, UGETW(c->dd.bcdUSB),
                 c->dd.bMaxPacketSize);
    else
        log_line("diag: the device descriptor could not be read");
    log_line("diag: %u reads finished (%u empty or failed); %u events and %u ACL packets seen",
             c->reads_done, c->reads_empty, c->events_seen, c->acl_seen);
    log_line("diag: %u broken events and %u broken ACL pieces dropped", c->es.dropped, c->as.dropped);
    if (c->reads_done) {
        for (k = 0; k < c->first_len && k < 16; k++) snprintf(hex + 3 * k, 4, "%02x ", c->first_bytes[k]);
        if (c->first_len <= 0) hex[0] = '\0';
        log_line("diag: the first read to finish was transfer %d (%s), %d bytes in %d frame(s): %s",
                 c->first_idx, c->first_idx < N_EVENT_RD ? "events" : "ACL in",
                 c->first_len, c->first_frames, hex);
        log_line("diag: using interface %d: events %#x, ACL in %#x, ACL out %#x (%d HCI function(s) in the adapter)",
                 c->iface, c->ep_events, c->ep_acl_in, c->ep_acl_out, c->n_functions);
    }
    for (i = 0; i < 48; i++)
        if (c->status_hist[i]) log_line("diag: %u reads ended with USB status %u", c->status_hist[i], i);
    for (j = 0; j < c->n_sample; j++) {
        for (k = 0; k < c->sample_len[j]; k++) snprintf(hex + 3 * k, 4, "%02x ", c->sample[j][k]);
        log_line("diag: event %d: %s", j + 1, hex);
    }
    for (k = 0; k < c->last_cmd_len && k < 24; k++) snprintf(hex + 3 * k, 4, "%02x ", c->last_cmd[k]);
    if (c->last_cmd_len) log_line("diag: last command sent: %s", hex);

    /* Read-only questions about the device: what it calls itself, its whole
     * configuration (every interface and endpoint), and which kernel driver
     * has each interface. */
    {
        struct usb_device_info di;
        struct usb_gen_descriptor gd;
        unsigned char cfg[512];
        char name[64];

        memset(&di, 0, sizeof di);
        if (ioctl(c->fd, USB_GET_DEVICEINFO, &di) == 0)
            log_line("diag: \"%.40s\" by \"%.40s\", bus %u address %u, config %u, speed %u, power %u mA, suspended %u",
                     di.udi_product, di.udi_vendor, di.udi_bus, di.udi_addr, di.udi_config_no,
                     di.udi_speed, di.udi_power, di.udi_suspended);

        memset(&gd, 0, sizeof gd);
        gd.ugd_data = cfg;
        gd.ugd_maxlen = sizeof cfg;
        gd.ugd_config_index = 0xFF;                 /* the current configuration */
        if (ioctl(c->fd, USB_GET_FULL_DESC, &gd) == 0) {
            int total = gd.ugd_actlen < (int)sizeof cfg ? gd.ugd_actlen : (int)sizeof cfg;
            log_line("diag: configuration descriptor, %d bytes", total);
            for (j = 0; j < total; j += 24) {
                char line[3 * 24 + 1];
                int m = total - j < 24 ? total - j : 24;
                for (k = 0; k < m; k++) snprintf(line + 3 * k, 4, "%02x ", cfg[j + k]);
                log_line("diag: cfg[%03d] %s", j, line);
            }
        } else {
            log_line("diag: the configuration descriptor could not be read (errno %d)", errno);
        }

        for (j = 0; j < 6; j++) {
            memset(&gd, 0, sizeof gd);
            memset(name, 0, sizeof name);
            gd.ugd_data = name;
            gd.ugd_maxlen = sizeof name - 1;
            gd.ugd_iface_index = (uint8_t)j;
            if (ioctl(c->fd, USB_GET_IFACE_DRIVER, &gd) == 0)
                log_line("diag: interface %d is held by driver \"%.40s\"", j, name);
        }
    }
}

/* The HCI function and endpoints to use, from the adapter's own descriptor:
 * the first function in descriptor order. An adapter has one, on interface 0;
 * interface 1 carries voice and is no HCI function. */
static int choose_endpoints(usb_ctx *c)
{
    struct usb_gen_descriptor gd;
    unsigned char cfg[512];
    hci_function f[HCI_FUNCTIONS_MAX];
    int n = 0, i;

    memset(&gd, 0, sizeof gd);
    gd.ugd_data = cfg;
    gd.ugd_maxlen = sizeof cfg;
    gd.ugd_config_index = 0xFF;                 /* the current configuration */
    if (ioctl(c->fd, USB_GET_FULL_DESC, &gd) == 0)
        n = usb_find_hci_functions(cfg, gd.ugd_actlen < (int)sizeof cfg ? gd.ugd_actlen : (int)sizeof cfg, f);
    c->n_functions = n;
    if (n > 0) {
        for (i = 0; i < n; i++)
            log_line("usb: HCI function %d: interface %d, events %#x (%u bytes), ACL in %#x, ACL out %#x",
                     i, f[i].iface, f[i].ep_events, f[i].mps_events, f[i].ep_acl_in, f[i].ep_acl_out);
        c->iface = f[0].iface;
        c->ep_events = f[0].ep_events;
        c->ep_acl_in = f[0].ep_acl_in;
        c->ep_acl_out = f[0].ep_acl_out;
        if (usb_spare_acl_out(&f[0])) c->ep_acl_out = usb_spare_acl_out(&f[0]);
        c->ev_read_len = f[0].mps_events >= 8 && f[0].mps_events <= 64 ? f[0].mps_events : 16;
        return n;
    }
    return 0;
}

/* If a kernel driver has the interface, makes it let go: its reads would take
 * packets from ours. Returns 0 if it does not. */
static int free_interface(usb_ctx *c)
{
    struct usb_gen_descriptor gd;
    char name[64];
    int n = c->iface;

    if (ioctl(c->fd, USB_IFACE_DRIVER_ACTIVE, &n) != 0) return 1;       /* no driver */
    memset(&gd, 0, sizeof gd);
    memset(name, 0, sizeof name);
    gd.ugd_data = name;
    gd.ugd_maxlen = sizeof name - 1;
    gd.ugd_iface_index = (uint8_t)c->iface;
    if (ioctl(c->fd, USB_GET_IFACE_DRIVER, &gd) != 0) snprintf(name, sizeof name, "?");
    n = c->iface;
    if (ioctl(c->fd, USB_IFACE_DRIVER_DETACH, &n) != 0) {
        log_line("usb: %s: driver \"%.40s\" does not let go of interface %d: errno %d", c->node, name, c->iface, errno);
        return 0;
    }
    log_line("usb: %s: driver \"%.40s\" detached from interface %d", c->node, name, c->iface);
    return 1;
}

/* ---- finding the adapter -------------------------------------------------- */

/* Looks at one node: opens it, reads the device descriptor and, unless it is
 * the adapter, closes it at once. Nothing is read from the device itself (the
 * kernel keeps the descriptor). Returns 1 with the node left open if it is the
 * adapter, 0 if not, -1 if another program has it open. */
static int look_at(usb_ctx *c, unsigned bus, unsigned addr)
{
    unsigned vid, pid;
    int kind, err;

    snprintf(c->node, sizeof c->node, "/dev/ugen%u.%u", bus, addr);
    c->fd = open(c->node, O_RDWR);
    if (c->fd < 0) {
        err = errno;
        if (err == EBUSY) return -1;
        if (err != ENOENT && err != ENXIO) log_line("usb: open %s: errno %d", c->node, err);
        return 0;
    }
    c->dd_ok = ioctl(c->fd, USB_GET_DEVICE_DESC, &c->dd) == 0;
    err = errno;
    vid = c->dd_ok ? UGETW(c->dd.idVendor) : 0;
    pid = c->dd_ok ? UGETW(c->dd.idProduct) : 0;
    kind = bt_pick_classify(vid, pid);
    if (kind == BT_PICK_ADAPTER) {
        log_line("usb: %s is %04x:%04x, a Bluetooth adapter", c->node, vid, pid);
        return 1;
    }
    close(c->fd);
    c->fd = -1;
    if (!c->dd_ok) log_line("usb: %s: device descriptor: errno %d", c->node, err);
    else log_line("usb: %s is %04x:%04x, %s", c->node, vid, pid,
                  kind == BT_PICK_INTERNAL ? "the console's own Bluetooth: not used" : "not an adapter: left alone");
    c->dd_ok = 0;
    return 0;
}

/* Finds the adapter and leaves its node open. A node opens only once, so one
 * that is busy may be a pad another payload reads, or the adapter while that
 * payload checks what it is: those are looked at again for a moment. */
static int find_adapter(usb_ctx *c)
{
    static unsigned char look[N_BUS][N_ADDR];
    unsigned bus, addr;
    int try, busy = 0;

    memset(look, 1, sizeof look);
    for (try = 0; try < BUSY_TRIES; try++) {
        if (try) usleep(BUSY_WAIT * 1000);
        busy = 0;
        for (bus = 0; bus < N_BUS; bus++)
            for (addr = 2; addr < N_ADDR; addr++) {
                int r;

                if (!look[bus][addr] || bt_pick_node_reserved(bus, addr)) continue;
                r = look_at(c, bus, addr);
                if (r > 0) return 1;
                look[bus][addr] = r < 0;
                busy += r < 0;
            }
        if (!busy) break;
    }
    for (bus = 0; busy && bus < N_BUS; bus++)
        for (addr = 2; addr < N_ADDR; addr++)
            if (look[bus][addr] && !bt_pick_node_reserved(bus, addr))
                log_line("usb: /dev/ugen%u.%u is in use by another program", bus, addr);
    log_line("usb: no Bluetooth adapter found; the console's own Bluetooth is never used");
    return 0;
}

static unsigned g_vid, g_pid;           /* the adapter opened last, 0 before */
static int g_missing;
static char g_chip_name[40];

int hci_usb_chip_vendor(void) { return (int)g_vid; }
const char *hci_usb_chip_name(void) { return g_chip_name; }
int hci_usb_missing(void) { return g_missing; }
int hci_usb_dedicated(void) { return bt_pick_classify(g_vid, g_pid) == BT_PICK_ADAPTER; }
int hci_usb_needs_rtl_fw(void) { return bt_pick_is_realtek(g_vid, g_pid); }

static int op_chip_vendor(void *ctx) { (void)ctx; return hci_usb_chip_vendor(); }
static int op_dedicated(void *ctx) { (void)ctx; return hci_usb_dedicated(); }

/* The operations that leave events to the system (yield, event_reads,
 * event_len, yield_acl) are absent: nobody else reads the adapter, and an
 * event not read by AnyPad would be an event it misses. */
static const hci_ops k_usb_ops = {
    .cmd = op_cmd,
    .acl_send = op_acl_send,
    .pump = op_pump,
    .next_event = op_next_event,
    .next_acl = op_next_acl,
    .close = op_close,
    .diag = op_diag,
    .missing_reads = op_missing_reads,
    .chip_vendor = op_chip_vendor,
    .dedicated = op_dedicated,
};

int hci_usb_open(hci_t *out)
{
    usb_ctx *c = &g_ctx;
    struct usb_fs_init init;
    int i;

    memset(c, 0, sizeof *c);
    c->fd = -1;
    g_vid = g_pid = 0;
    g_chip_name[0] = '\0';
    g_missing = !find_adapter(c);
    if (g_missing) return 0;

    if (choose_endpoints(c) <= 0) {
        log_line("usb: %s: no HCI function in its descriptor", c->node);
        op_close(c);
        return 0;
    }
    if (!free_interface(c)) {
        op_close(c);
        return 0;
    }
    evstream_init(&c->es);

    for (i = 0; i < N_XFER; i++) {
        c->bufp[i][0] = c->buf[i];
        c->lenp[i][0] = XFER_BUF;
        c->ep[i].ppBuffer = c->bufp[i];
        c->ep[i].pLength = c->lenp[i];
        c->ep[i].nFrames = 1;
        c->ep[i].flags = USB_FS_FLAG_SINGLE_SHORT_OK;
    }
    /* A bulk OUT transfer that is a multiple of the packet size must end
     * with a zero-length packet. */
    c->ep[X_ACL_OUT].flags = USB_FS_FLAG_FORCE_SHORT;

    memset(&init, 0, sizeof init);
    init.pEndpoints = c->ep;
    init.ep_index_max = N_XFER;
    if (ioctl(c->fd, USB_FS_INIT, &init) != 0) {
        log_line("usb: init: errno %d", errno);
        op_close(c);
        return 0;
    }

    /* The OUT transfer first: if the kernel's budget runs out, it must not
     * be the one left without a transfer. */
    if (!xfer_open(c, X_ACL_OUT, c->ep_acl_out, XFER_BUF)) {
        op_close(c);
        return 0;
    }
    for (c->n_event = 0; c->n_event < N_EVENT_RD; c->n_event++)
        if (!xfer_open(c, c->n_event, c->ep_events, XFER_BUF)) break;
    for (c->n_acl = 0; c->n_acl < N_ACL_RD; c->n_acl++)
        if (!xfer_open(c, N_EVENT_RD + c->n_acl, c->ep_acl_in, ACL_READ)) break;
    if (!c->n_event || !c->n_acl) {
        op_close(c);
        return 0;
    }

    g_vid = UGETW(c->dd.idVendor);
    g_pid = UGETW(c->dd.idProduct);
    snprintf(g_chip_name, sizeof g_chip_name, "%s (%04x:%04x)", bt_pick_is_realtek(g_vid, g_pid) ? "Realtek" : "USB",
             g_vid, g_pid);
    log_line("usb: %s open, for AnyPad alone: %d event reads of %d bytes, %d ACL reads of %d", c->node,
             c->n_event, c->ev_read_len, c->n_acl, ACL_READ);
    out->ops = &k_usb_ops;
    out->ctx = c;
    return 1;
}
