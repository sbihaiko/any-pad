/* The payload's main loop (ps5_main.c, compiled here as it is) with stand-ins
 * for the console, the USB adapter, its firmware loader and the web page. The
 * host is the real one, on a simulated dedicated controller. The page's
 * stand-in is called on every turn of the loop, and plays the user. */
#include "sim.h"

#include <sys/syscall.h>
#include <stdarg.h>
#include <unistd.h>

long fake_sleep(long us);

#define STATE_DIR "build/anypad"
#define main anypad_main
#define syscall(...) ((void)0)
#define usleep(us) fake_sleep(us)
#include "../src/ps5_main.c"
#undef main
#undef usleep

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

static long g_slept;                    /* us that passed outside the simulator */
static long clock_ms(void) { return sim_now() + g_slept / 1000; }
long fake_sleep(long us) { g_slept += us; return 0; }

/* ---- the adapter and its firmware ----------------------------------------- */

static sim_t *g_sim;
static const hci_ops *g_sim_ops;
static hci_ops g_ops;
static int g_plugged, g_fw_good = 1;
static int g_opens, g_found, g_closes, g_loads, g_missing_now, g_resets_at_load;

static int a_cmd(void *c, unsigned op, const void *p, int n) { return g_plugged ? g_sim_ops->cmd(c, op, p, n) : 0; }
static int a_acl(void *c, const unsigned char *p, int n) { return g_plugged ? g_sim_ops->acl_send(c, p, n) : 0; }
static int a_pump(void *c, int ms) { return g_plugged ? g_sim_ops->pump(c, ms) : -1; }
static void a_close(void *c) { (void)c; g_closes++; }

int hci_usb_open(hci_t *out)
{
    g_opens++;
    g_missing_now = !g_plugged;
    if (!g_plugged) return 0;
    g_found++;
    *out = sim_hci(g_sim);
    g_sim_ops = out->ops;
    g_ops = *out->ops;
    g_ops.cmd = a_cmd;
    g_ops.acl_send = a_acl;
    g_ops.pump = a_pump;
    g_ops.close = a_close;
    out->ops = &g_ops;
    return 1;
}

int hci_usb_missing(void) { return g_missing_now; }
int hci_usb_needs_rtl_fw(void) { return 1; }
const char *hci_usb_chip_name(void) { return "test"; }

static int g_pages;                     /* times the page was served */
int rtl_fw_load(hci_t *hci, const char *dir, char *err, int errlen)
{
    int before = g_pages;

    g_loads++;
    CHECK(strcmp(dir, "build/anypad/firmware") == 0);
    CHECK(g_host == NULL);              /* before the host starts */
    hci->ops->pump(hci->ctx, 1);
    CHECK(g_pages > before);            /* the page is served meanwhile */
    g_resets_at_load = sim_resets(g_sim);
    if (!g_fw_good) { snprintf(err, (size_t)errlen, "no answer to command 1001"); return 0; }
    return 1;
}

/* ---- the console ----------------------------------------------------------- */

static int g_raises, g_restores;
static int g_pads, g_adds, g_signouts;  /* virtual pads now, and ever added; users signed out */
int  vpad_init(void) { return 1; }
int  vpad_add(int s) { (void)s; g_pads++; g_adds++; return 1; }
void vpad_poll(long n) { (void)n; }
void vpad_update(int s, const pad_state *st) { (void)s; (void)st; }
int  vpad_press_ps(int s, int ms) { (void)s; (void)ms; return 1; }
void vpad_remove(int s) { (void)s; g_pads--; }
int  vpad_login_list(int32_t l[4]) { memset(l, 0, 16); return 1; }
int32_t vpad_slot_user(int s) { (void)s; return -1; }
void vpad_user_gone(int32_t u) { (void)u; }
void vpad_users_poll(void) { }
int  vpad_foreground_user(int32_t *u) { *u = -1; return 0; }
void vpad_user_name(int32_t u, char *o, size_t m) { (void)u; if (m) o[0] = 0; }
void vpad_owner_left(int s) { (void)s; g_signouts++; }
int  vpad_creds_restore(void) { g_restores++; return 1; }
int  vpad_creds_raise(void) { g_raises++; return 1; }
int  power_state(void) { return POWER_WORKING; }
int  apps_install_launcher(void) { return 0; }
int  apps_remove_launcher(void) { return 0; }
void sysinfo_log(void) { }
int  ui_console_language(void) { return 1; }
int  ui_language_is_spanish(int c) { (void)c; return 0; }
const char *ui_language_tag(int c) { (void)c; return "en"; }

static char g_note[600];                /* the last notification */
void notify(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_note, sizeof g_note, fmt, ap);
    va_end(ap);
}

/* ---- the user, through the page -------------------------------------------- */

struct web { web_cfg cfg; int open; };
static struct web g_page;
static int g_step;
static long g_t;                        /* when the step started */
static int g_o, g_l;                    /* opens and loads by then */

static void next_step(void)
{
    g_step++;
    g_t = clock_ms();
    g_o = g_opens;
    g_l = g_loads;
}

static void press_retry(void) { *g_page.cfg.retry = 1; }

static void touch(const char *path)
{
    FILE *f = fopen(path, "w");
    if (f) fclose(f);
}

/* The pad's link is gone without a word, and it calls. */
static void pad_back(void)
{
    sim_vanish(g_sim);
    sim_power_on(g_sim);
}

static void user(void)
{
    int st = *g_page.cfg.bt_state;
    const char *why = g_page.cfg.bt_reason;
    long in = clock_ms() - g_t;

    switch (g_step) {
    case 0:
        if (st != WEB_BT_FAILED) break;
        printf("no adapter: %d tries, then the reason\n", g_opens);
        CHECK(g_opens == OPEN_TRIES && g_found == 0 && g_loads == 0 && g_closes == 0);
        CHECK(in >= 4 * BT_TRY_WAIT);
        CHECK(strstr(why, "was not found") && strstr(why, "never used"));
        CHECK(strstr(g_note, "no USB Bluetooth adapter") != NULL);
        CHECK(g_restores == 1);
        g_plugged = 1;
        press_retry();
        next_step();
        break;
    case 1:
        if (g_opens == g_o || st != WEB_BT_FAILED) break;
        printf("adapter without its firmware file: said at once, the adapter let go\n");
        CHECK(g_opens == g_o + 1 && g_loads == 0 && g_closes == 1);
        CHECK(strstr(why, RTL_FW_FILE) && strstr(why, FW_DIR));
        CHECK(strstr(g_note, "firmware is missing") != NULL);
        touch(FW_DIR "/" RTL_FW_FILE);
        g_fw_good = 0;
        press_retry();
        next_step();
        break;
    case 2:
        if (g_opens == g_o || st != WEB_BT_FAILED) break;
        printf("the firmware does not load: tried again, then the loader's reason\n");
        CHECK(g_loads == g_l + OPEN_TRIES && g_closes == g_found);
        CHECK(strstr(why, "no answer to command 1001") != NULL);
        CHECK(sim_resets(g_sim) == 0);          /* the host never started */
        g_fw_good = 1;
        press_retry();
        next_step();
        break;
    case 3:
        if (st != WEB_BT_OK) break;
        printf("the firmware loads, then the host resets the controller\n");
        CHECK(g_loads == g_l + 1 && g_resets_at_load == 0 && sim_resets(g_sim) == 1);
        CHECK(g_host != NULL);
        touch(PAIR_FLAG);
        next_step();
        break;
    case 4:
        if (!g_pads && in < 20000) break;
        printf("a pad switched off signs its user out\n");
        CHECK(g_pads == 1 && g_signouts == 0);
        sim_disconnect(g_sim);
        next_step();
        break;
    case 5:
        if (in < 1000) break;
        CHECK(g_pads == 0 && g_signouts == 1);
        pad_back();
        next_step();
        break;
    case 6:
        if (!g_pads && in < 20000) break;
        printf("a pad that calls again over a dead link does not\n");
        CHECK(g_pads == 1 && g_adds == 2);
        pad_back();
        next_step();
        break;
    case 7:
        if (in < 20000) break;
        CHECK(g_pads == 1 && g_adds == 3 && g_signouts == 1);
        next_step();
        break;
    case 8:
        if (in < T_BT_STABLE + 1000) break;
        CHECK(st == WEB_BT_OK && g_pads == 1);
        printf("unplugged after a while, plugged in again: it comes back by itself\n");
        g_plugged = 0;
        next_step();
        break;
    case 9:
        if (in < 5000) break;
        CHECK(st == WEB_BT_TRYING && g_host == NULL && g_closes == g_found);
        CHECK(g_pads == 0 && g_signouts == 1);          /* the pad is let go, its user stays */
        g_plugged = 1;
        next_step();
        break;
    case 10:
        if (st == WEB_BT_FAILED) CHECK(!"gave up on the adapter");
        if (st == WEB_BT_TRYING && in < 20000) break;
        CHECK(st == WEB_BT_OK && g_host && g_loads == g_l + 1 && g_opens > g_o);
        printf("lost again at once: waits for Retry\n");
        g_plugged = 0;
        next_step();
        break;
    case 11:
        if (in < 30000) break;
        CHECK(st == WEB_BT_FAILED && g_host == NULL && g_opens == g_o);
        CHECK(strstr(why, "was lost") != NULL);
        g_plugged = 1;
        press_retry();
        next_step();
        break;
    case 12:
        if (st != WEB_BT_OK && in < 20000) break;
        CHECK(st == WEB_BT_OK && g_host);
        pad_back();
        next_step();
        break;
    case 13:
        if (!g_pads && in < 20000) break;
        printf("stop from the menu, with a pad connected\n");
        CHECK(g_pads == 1);
        *g_page.cfg.stop = 1;
        next_step();
        break;
    }
}

web_t *web_start(const web_cfg *cfg, int port)
{
    (void)port;
    g_page.cfg = *cfg;
    g_page.open = 1;
    return &g_page;
}

void web_poll(web_t *w)
{
    static int busy;

    if (!w || busy) return;
    CHECK(w->open);                     /* not after web_stop() */
    busy = 1;
    g_pages++;
    if (clock_ms() > g_t + 200000) {
        printf("  FAIL step %d does not end\n", g_step);
        exit(1);
    }
    user();
    busy = 0;
}

int  web_alive(const web_t *w, int port) { (void)w; (void)port; return 1; }
void web_stop(web_t *w) { if (w) w->open = 0; }

int main(void)
{
    static const unsigned char adapter[6] = { 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    sim_pad pad;
    int r;

    memset(&pad, 0, sizeof pad);
    pad.mode = SIM_WAIT_PAIRING;
    pad.addr[0] = 1;
    pad.cod = 0x002508;
    pad.vid = 0x054C;
    pad.pid = 0x05C4;
    pad.report[0] = 0x11;                       /* a DualShock 4's full report */
    pad.report[1] = 0xC0;
    pad.report_len = 78;
    pad.needs_output = 1;
    g_sim = sim_new(&pad);
    sim_dedicated(g_sim, adapter);
    ph_clock_hook = clock_ms;
    g_t = clock_ms();
    mkdir("build", 0755);
    unlink(FW_DIR "/" RTL_FW_FILE);
    unlink(DB_PATH);

    r = anypad_main();
    alarm(0);
    CHECK(r == 0 && g_step == 14);
    CHECK(g_pads == 0 && g_signouts == 1);      /* stopping signs nobody out */
    CHECK(g_closes == g_found && g_host == NULL);
    CHECK(sim_resets(g_sim) == 4);              /* three starts, and the goodbye */
    sim_free(g_sim);
    printf(g_fail ? "%d check(s) failed\n" : "all main loop checks passed\n", g_fail);
    return g_fail != 0;
}
