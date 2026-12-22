/* AnyPad PS5 -- Bluetooth game controllers on the PlayStation 5.
 *
 * Pads from other consoles and brands connect to a USB Bluetooth adapter of
 * their own, and appear to games as DualSense controllers. The console's own
 * Bluetooth chip, which the DualSense uses, is never touched.
 *
 *   hci_usb.c   finds and opens the adapter (bt_pick.c: which devices are one)
 *   rtl_fw.c    loads the adapter's firmware, from /data/anypad/firmware
 *   host.c      pairing, reconnection, L2CAP, SDP and HID (Classic)
 *   le.c        the same over Bluetooth LE
 *   profiles.c  each controller's reports
 *   ps5_vpad.c  the virtual DualSense each pad drives
 *   web.c       the menu: a page on port 8095
 *   (no console hotkey: a plain payload cannot read the DualSense; the menu opens from the media row)
 *
 * ALPHA: see PRUEBAS.md for what has been tried on a console.
 *
 * Stability comes first. It only touches what it created: its own Bluetooth
 * links, its own virtual pads, its own files under /data/anypad. When
 * something it depends on fails, it says so (log, notification, the menu)
 * and stays out of the way instead of retrying forever.
 *
 * The menu is started first, before anything that can fail, so that it is
 * there to explain a failure. It is a web page: from a phone or a PC at the
 * address the start-up notification gives, or on the console itself by
 * holding a button combination on the DualSense (L2 + R2 + OPTIONS for 1.5
 * seconds unless /data/anypad/config.ini says otherwise).
 *
 * Stopping: the menu's button, or create /data/anypad/stop. It disconnects
 * its pads, removes its virtual pads, puts back the controller setting it
 * changed, and exits. It does the same by itself when the console starts
 * going to rest mode (read from SceSystemStateMgrInfo), so nothing of it is left half-way across a sleep.
 * Pairing: the menu's button, or create /data/anypad/pair.
 */
#include "config.h"
#include "hci_usb.h"
#include "host.h"
#include "lock.h"
#include "log.h"
#include "netinfo.h"
#include "ps5_power.h"
#include "ps5_ui.h"
#include "ps5_apps.h"
#include "ps5_sysinfo.h"
#include "ps5_vpad.h"
#include "rtl_fw.h"
#include "userwatch.h"
#include "stickcurve.h"
#include "util.h"
#include "version.h"
#include "web.h"

#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/time.h>

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifndef STATE_DIR                                /* the tests use another */
#define STATE_DIR    "/data/anypad"
#endif
#define LOG_PATH     STATE_DIR "/anypad.log"
#define DB_PATH      STATE_DIR "/pads.db"
#define LOCK_PATH    STATE_DIR "/anypad.lock"
#define CONFIG_PATH  STATE_DIR "/config.ini"
#define PSCOMBO_PATH STATE_DIR "/ps_combos.txt"   /* «Configure PS»: kept, per model */
#define PAIR_FLAG    STATE_DIR "/pair"
#define STOP_FLAG    STATE_DIR "/stop"
#define NO_ICON_FLAG STATE_DIR "/no_icon"          /* do not put AnyPad in the media row */
#define RM_ICON_FLAG STATE_DIR "/remove_icon"      /* take it out, once */
#define FW_DIR       STATE_DIR "/firmware"         /* the adapter's firmware, copied here by the user */
#define PAIR_SECONDS 60

#define OPEN_TRIES      5       /* opening Bluetooth: 5 tries, 3 s apart */
#define BT_TRY_WAIT     3000
#define T_BT_STABLE     60000   /* up for this long: looked for again by itself when lost */
#define RAISED_TRIES    2       /* ... the first two with raised credentials */

/* Findable in the binary: strings AnyPad-PS5-*.elf | grep anypad-version */
/* The commit the ELF was built from, written by tools/build-elf-docker.sh. */
#if defined(__has_include)
#if __has_include("build_id.h")
#include "build_id.h"
#endif
#endif
#ifndef ANYPAD_BUILD_ID
#define ANYPAD_BUILD_ID "unknown"
#endif

static const char g_version_tag[] __attribute__((used)) = "anypad-version " ANYPAD_VERSION;

static volatile sig_atomic_t g_stop;
static volatile int g_web_stop;         /* the menu's stop button */
static volatile int g_retry;            /* the menu's retry button */
static volatile int g_bt_state = WEB_BT_TRYING;
static char g_bt_reason[WEB_REASON_MAX];

static host_t *g_host;                  /* NULL until Bluetooth is up */
static web_t *g_web;
static int g_vpad_ok;                   /* virtual pads are possible */
static int g_bt_attempt;                /* Bluetooth tries made in this round */
static long g_bt_next;                  /* when the next one is due */
static int g_bt_plain_creds;            /* the raised credentials were given up in this round */
static long g_bt_up_at;                 /* when it was opened */

/* Stopping must never hang: while this process lives it holds the adapter and
 * the page's port, and AnyPad cannot be started again. If the goodbye takes
 * too long, leave at once; the kernel frees the transfers. */
#define T_STOP_MAX_S 10
static int g_keep_pairs = 1;            /* keep_pairs: paired pads are kept between runs */
static void on_stop_timeout(int sig)
{
    (void)sig;
    if (!g_keep_pairs) unlink(DB_PATH); /* nothing of this session is kept */
    _exit(0);
}

/* The console's language decides the texts: Spanish, or English for any other. */
static int g_spanish = 1;
static int g_lang_code = 3;         /* the console's language: the menu page follows it */
#define TR(es, en) (g_spanish ? (es) : (en))

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

/* ---- virtual pads follow the controllers ---------------------------------- */

/* «Configure PS»: each slot's model, to find its combination. While the
 * user picks a new one on the menu, the old one is not applied. */
static struct { uint16_t vid, pid; long capture_until; int curve; } g_pad_id[HOST_MAX_PADS];

static void on_connect(void *ud, int slot, const pad_info *info)
{
    (void)ud;
    if (slot >= 0 && slot < HOST_MAX_PADS) {
        g_pad_id[slot].vid = info->vid;
        g_pad_id[slot].pid = info->pid;
        g_pad_id[slot].capture_until = 0;
        g_pad_id[slot].curve = stickcurve_load(STATE_DIR "/settings.txt", info->addr);
        if (g_pad_id[slot].curve)
            log_line("slot %d: stick curve %d for this pad (settings)", slot, g_pad_id[slot].curve);
    }
    if (vpad_add(slot)) notify(TR("AnyPad PS5: %s conectado", "AnyPad PS5: %s connected"), info->profile);
    else notify(TR("AnyPad PS5: %s conectado, pero sin mando virtual (ver el log)", "AnyPad PS5: %s connected, but no virtual controller (see the log)"), info->profile);
}

static void on_state(void *ud, int slot, const pad_state *st)
{
    uint32_t combo = 0;

    (void)ud;
    if (slot >= 0 && slot < HOST_MAX_PADS && now_ms() >= g_pad_id[slot].capture_until)
        combo = pscombo_get(g_pad_id[slot].vid, g_pad_id[slot].pid);
    if ((combo && (st->buttons & combo) == combo) || (slot >= 0 && slot < HOST_MAX_PADS && g_pad_id[slot].curve)) {
        pad_state c = *st;
        if (combo && (st->buttons & combo) == combo) c.buttons = pscombo_apply(combo, c.buttons);
        if (g_pad_id[slot].curve) {
            stickcurve_apply(g_pad_id[slot].curve, &c.lx, &c.ly);
            stickcurve_apply(g_pad_id[slot].curve, &c.rx, &c.ry);
        }
        vpad_update(slot, &c);
        return;
    }
    vpad_update(slot, st);
}

static void web_pad_user(int slot, char *out, size_t max)
{
    char nm[40];
    int32_t u = vpad_slot_user(slot);

    out[0] = 0;
    if (u == -1) return;
    vpad_user_name(u, nm, sizeof nm);
    snprintf(out, max, "%s (%x)", nm[0] ? nm : "?", (unsigned)u);
}

/* The signed-in users, to show who a pad can belong to. */
static void web_users_json(char *out, size_t max)
{
    int32_t login[4], fore = -1;
    size_t n = 0;
    int i, first = 1;

    out[0] = 0;
    if (!vpad_login_list(login)) return;
    vpad_foreground_user(&fore);
    n += (size_t)snprintf(out + n, max - n, "[");
    for (i = 0; i < 4 && n + 90 < max; i++) {
        char nm[40];
        if (login[i] == -1 || login[i] == 0) continue;
        vpad_user_name(login[i], nm, sizeof nm);
        n += (size_t)snprintf(out + n, max - n, "%s{\"id\":\"%x\",\"name\":\"%s\",\"foreground\":%s}",
                              first ? "" : ",", (unsigned)login[i], nm, login[i] == fore ? "true" : "false");
        first = 0;
    }
    snprintf(out + n, max - n, "]");
}

static void web_ps_combo_get(int slot, char *out, size_t max)
{
    out[0] = 0;
    if (slot < 0 || slot >= HOST_MAX_PADS) return;
    config_combo_keys(pscombo_get(g_pad_id[slot].vid, g_pad_id[slot].pid), out, max);
}

static int web_ps_combo_set(int slot, const char *text)
{
    uint32_t mask = 0;
    char shown[100];

    if (slot < 0 || slot >= HOST_MAX_PADS || !g_pad_id[slot].vid) return 0;
    if (strcmp(text, "capture") == 0) {
        g_pad_id[slot].capture_until = now_ms() + 60000;
        return 1;
    }
    if (strcmp(text, "none") != 0 && !config_parse_keys(text, &mask)) return 0;
    if (!pscombo_set(PSCOMBO_PATH, g_pad_id[slot].vid, g_pad_id[slot].pid, mask)) return 0;
    g_pad_id[slot].capture_until = 0;
    config_combo_text(mask, shown, sizeof shown);
    log_line("slot %d: PS combination for %04x:%04x %s%s", slot, g_pad_id[slot].vid, g_pad_id[slot].pid,
             mask ? "set to " : "removed", mask ? shown : "");
    return 1;
}

/* The menu's PS button: the same as holding PS on that pad. */
#define PS_HOLD_MS 700
static int web_press_ps(int slot)
{
    return g_vpad_ok && vpad_press_ps(slot, PS_HOLD_MS);
}

static int g_logout_on_pad_off;
static int g_closing;                   /* AnyPad itself drops the pads: nobody switched one off */

static void on_disconnect(void *ud, int slot)
{
    (void)ud;
    /* A pad that is calling again was not switched off: its user stays. */
    if (g_logout_on_pad_off && !g_closing && !host_pad_returning(g_host)) vpad_owner_left(slot);
    vpad_remove(slot);
    notify(TR("AnyPad PS5: mando %d desconectado", "AnyPad PS5: controller %d disconnected"), slot + 1);
}

/* ---- Bluetooth, one try at a time ------------------------------------------ */

/* The host calls this whenever it waits for the chip, so the menu answers
 * even while a Bluetooth try is in progress (it used to freeze for ~5 s each
 * time, and the browser's pile-up of connections got "busy"). */
static void on_idle(void *ud)
{
    (void)ud;
    web_poll(g_web);
}

static void bt_begin(void)
{
    g_bt_attempt = 0;
    g_bt_next = 0;
    g_bt_plain_creds = 0;
    g_bt_reason[0] = '\0';
    g_bt_state = WEB_BT_TRYING;
    if (g_vpad_ok) vpad_creds_raise();
}

/* How one try to open the Bluetooth ended. */
enum { BT_READY, BT_NO_ADAPTER, BT_NOT_USABLE, BT_NO_FIRMWARE, BT_FIRMWARE_FAILED, BT_SILENT };

/* The firmware load waits for the chip up to 10 s per command, and has no idle
 * hook as the host does: the menu is served from the transport's pump. */
static const hci_ops *g_fw_ops;
static int fw_pump(void *ctx, int timeout_ms)
{
    web_poll(g_web);
    return g_fw_ops->pump(ctx, timeout_ms);
}

static int fw_load(hci_t *hci, char *err, int errlen)
{
    hci_ops ops = *hci->ops;
    hci_t h = { &ops, hci->ctx };

    g_fw_ops = hci->ops;
    ops.pump = fw_pump;
    return rtl_fw_load(&h, FW_DIR, err, errlen);
}

/* Opens the adapter, loads its firmware if it needs one, and starts the host.
 * Returns a BT_*; err says more after a failed firmware load. */
static int bt_open(char *err, int errlen)
{
    host_events ev = { on_connect, on_state, on_disconnect, NULL, on_idle };
    hci_t hci;

    err[0] = '\0';
    if (!hci_usb_open(&hci)) return hci_usb_missing() ? BT_NO_ADAPTER : BT_NOT_USABLE;
    if (hci_usb_needs_rtl_fw()) {
        int there = access(FW_DIR "/" RTL_FW_FILE, F_OK) == 0;
        if (!there || !fw_load(&hci, err, errlen)) {
            hci.ops->close(hci.ctx);
            return there ? BT_FIRMWARE_FAILED : BT_NO_FIRMWARE;
        }
    }
    g_host = host_open(hci, DB_PATH, &ev);
    if (g_host) return BT_READY;
    hci.ops->close(hci.ctx);
    return BT_SILENT;
}

/* No more tries until the menu's Retry: says why, on the page and the screen. */
static void bt_failed(int cause, const char *err)
{
    char *r = g_bt_reason;
    size_t n = sizeof g_bt_reason;

    g_bt_state = WEB_BT_FAILED;
    switch (cause) {
    case BT_NO_ADAPTER:
        snprintf(r, n, "%s", TR("No se encuentra el adaptador Bluetooth USB (TP-Link UB500), o lo usa otro programa. Conectalo y pulsa Reintentar. El Bluetooth de la consola no se usa nunca.",
                                "The USB Bluetooth adapter (TP-Link UB500) was not found, or another program uses it. Plug it in and press Retry. The console's own Bluetooth is never used."));
        notify(TR("AnyPad PS5: no hay adaptador Bluetooth USB.\nConectalo y pulsa Reintentar en el menu", "AnyPad PS5: no USB Bluetooth adapter.\nPlug it in and press Retry in the menu"));
        break;
    case BT_NO_FIRMWARE:
        snprintf(r, n, TR("Falta el firmware del adaptador: copia %s (y %s) en %s y pulsa Reintentar.",
                          "The adapter's firmware is missing: copy %s (and %s) to %s and press Retry."), RTL_FW_FILE, RTL_CONFIG_FILE, FW_DIR);
        notify(TR("AnyPad PS5: falta el firmware del adaptador Bluetooth.\nCopialo en %s y pulsa Reintentar en el menu", "AnyPad PS5: the Bluetooth adapter's firmware is missing.\nCopy it to %s and press Retry in the menu"), FW_DIR);
        break;
    case BT_FIRMWARE_FAILED:
        snprintf(r, n, TR("No se pudo cargar el firmware del adaptador: %s. Desconectalo, conectalo de nuevo y pulsa Reintentar.",
                          "The adapter's firmware could not be loaded: %s. Unplug it, plug it in again and press Retry."), err);
        notify(TR("AnyPad PS5: el firmware del adaptador Bluetooth no se pudo cargar.\nAbre el menu para ver el motivo", "AnyPad PS5: the Bluetooth adapter's firmware could not be loaded.\nOpen the menu to see why"));
        break;
    default:
        snprintf(r, n, "%s", cause == BT_NOT_USABLE
                     ? TR("El adaptador Bluetooth esta conectado pero no se pudo abrir (ver el log, lineas 'usb'). Desconectalo, conectalo de nuevo y pulsa Reintentar.",
                          "The Bluetooth adapter is plugged in but could not be opened (see the log, lines 'usb'). Unplug it, plug it in again and press Retry.")
                     : TR("El adaptador Bluetooth no responde (ver el log, lineas 'diag'). Desconectalo, conectalo de nuevo y pulsa Reintentar.",
                          "The Bluetooth adapter does not answer (see the log, lines 'diag'). Unplug it, plug it in again and press Retry."));
        notify(TR("AnyPad PS5: el adaptador Bluetooth no responde.\nSigo activo: abre el menu para ver el motivo", "AnyPad PS5: the Bluetooth adapter does not answer.\nStill running: open the menu to see why"));
    }
    log_line("Bluetooth unavailable: %s", g_bt_reason);
}

/* One try. Which credentials the console wants for the adapter is not known,
 * so the first tries are made with the raised ones and the rest with the
 * original ones. Which worked is logged. Virtual pads raise them again when
 * they need to. */
static void bt_try(void)
{
    static const char *const what[] = {
        [BT_NO_ADAPTER] = "no adapter found", [BT_NOT_USABLE] = "the adapter could not be opened",
        [BT_NO_FIRMWARE] = "firmware file missing: " FW_DIR "/" RTL_FW_FILE,
        [BT_FIRMWARE_FAILED] = "firmware not loaded: ", [BT_SILENT] = "the adapter does not answer",
    };
    char err[160];
    int attempt = ++g_bt_attempt, cause;

    if (attempt == RAISED_TRIES + 1 && g_vpad_ok) {
        log_line("no Bluetooth with raised credentials; trying with the original ones");
        if (vpad_creds_restore()) g_bt_plain_creds = 1;
    }
    cause = bt_open(err, sizeof err);
    if (cause == BT_READY) {
        g_bt_state = WEB_BT_OK;
        g_bt_up_at = now_ms();
        log_line("Bluetooth ready after %d tr%s%s", attempt, attempt == 1 ? "y" : "ies",
                 g_bt_plain_creds ? ", only with the original credentials" : "");
        if (host_paired_count(g_host))
            notify(TR("AnyPad PS5: Bluetooth listo (%d mandos emparejados)", "AnyPad PS5: Bluetooth ready (%d paired controllers)"), host_paired_count(g_host));
        else
            notify(TR("AnyPad PS5: Bluetooth listo. Empareja los mandos desde el menu", "AnyPad PS5: Bluetooth ready. Pair the controllers from the menu"));
        return;
    }
    log_line("Bluetooth not ready (try %d of %d): %s%s", attempt, OPEN_TRIES, what[cause], err);
    /* A missing file does not appear by itself. An adapter may: the console
     * takes a moment to find what was just plugged in. */
    if (attempt >= OPEN_TRIES || cause == BT_NO_FIRMWARE) bt_failed(cause, err);
    else g_bt_next = now_ms() + BT_TRY_WAIT;
}

/* The adapter was unplugged, or stopped answering. It is looked for again at
 * once (plugged in again it has another node, and its firmware is gone), unless
 * it had only just started: one that fails over and over waits for Retry. */
static void bt_lost(void)
{
    int again = now_ms() - g_bt_up_at >= T_BT_STABLE;

    log_line("Bluetooth lost: the adapter was unplugged or stopped answering");
    g_closing = 1;                      /* the users stay signed in */
    host_close(g_host);                 /* drops every pad and its virtual pad */
    g_closing = 0;
    g_host = NULL;
    if (again) {
        notify(TR("AnyPad PS5: se perdio el adaptador Bluetooth.\nBuscandolo de nuevo", "AnyPad PS5: the Bluetooth adapter was lost.\nLooking for it again"));
        bt_begin();
        g_bt_next = now_ms() + BT_TRY_WAIT;
        return;
    }
    g_bt_state = WEB_BT_FAILED;
    snprintf(g_bt_reason, sizeof g_bt_reason, "%s",
             TR("Se perdio el adaptador Bluetooth (desconectado o sin respuesta). Conectalo de nuevo y pulsa Reintentar.",
                "The Bluetooth adapter was lost (unplugged or not answering). Plug it in again and press Retry."));
    notify(TR("AnyPad PS5: se perdio el adaptador Bluetooth.\nConectalo de nuevo y pulsa Reintentar en el menu", "AnyPad PS5: the Bluetooth adapter was lost.\nPlug it in again and press Retry in the menu"));
}

/* ---- flags ---------------------------------------------------------------- */

static void check_flags(long now)
{
    static long last_second;

    if (now / 1000 == last_second) return;
    last_second = now / 1000;
    if (access(STOP_FLAG, F_OK) == 0) {
        unlink(STOP_FLAG);
        g_stop = 1;
    }
    if (g_host && access(PAIR_FLAG, F_OK) == 0) {
        unlink(PAIR_FLAG);
        host_pair(g_host, PAIR_SECONDS);
        notify(TR("AnyPad PS5: emparejando %d s. Pon el mando en modo emparejamiento", "AnyPad PS5: pairing for %d s. Put the controller in pairing mode"), PAIR_SECONDS);
    }
}

int main(void)
{
    web_cfg wc;
    char ip[16], url[64];
    const char *why = "stop requested";
    long last_power = 0, last_net = 0, last_user = 0;
    userwatch uw[HOST_MAX_PADS];
    long last_users_poll = 0;
    int disconnect_on_logout = userwatch_setting_load(STATE_DIR "/settings.txt");
    g_logout_on_pad_off = userwatch_flag(STATE_DIR "/settings.txt", "logout_on_pad_off", 1);
    g_keep_pairs = userwatch_flag(STATE_DIR "/settings.txt", "keep_pairs", 1);

    memset(uw, 0, sizeof uw);
    mkdir(STATE_DIR, 0755);
    mkdir(FW_DIR, 0755);
    log_open(LOG_PATH);
    log_line("AnyPad PS5 %s (build %s)", ANYPAD_VERSION, ANYPAD_BUILD_ID);
    (void)g_version_tag;
    g_lang_code = ui_console_language();
    g_spanish = ui_language_is_spanish(g_lang_code);    /* notifications: Spanish, or English */

    if (!lock_take(LOCK_PATH)) {
        log_line("another instance is running");
        notify(TR("AnyPad PS5: ya esta en marcha", "AnyPad PS5: already running"));
        log_close();
        return 1;
    }
    unlink(STOP_FLAG);                  /* an old request is not for us */
    /* One session per run: pads are paired anew each time AnyPad starts, and
     * nothing is kept once it stops or the console restarts. The store lives
     * only while this run does (so pads still reconnect after rest mode). */
    if (g_keep_pairs) {
        /* keep_pairs (on by default): the pads paired in earlier runs stay, and a
         * paired pad switched on calls the console and is taken back by itself.
         * The menu's Forget removes one. */
        log_line("session: paired pads are kept between runs (keep_pairs=1)");
    } else {
        if (unlink(DB_PATH) == 0) log_line("session: pads of an earlier run discarded");
        log_line("session: pads are paired for this run only");
    }
    syscall(SYS_thr_set_name, -1, "anypad");    /* how others find us */
    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);
    signal(SIGHUP, on_signal);
    signal(SIGPIPE, SIG_IGN);           /* a browser closing early */


    /* The menu first: it is what explains everything that follows. */
    memset(&wc, 0, sizeof wc);
    wc.host = &g_host;
    wc.stop = &g_web_stop;
    wc.retry = &g_retry;
    wc.bt_state = &g_bt_state;
    wc.bt_reason = g_bt_reason;
    wc.log_path = LOG_PATH;
    wc.version = ANYPAD_VERSION;
    wc.chip = hci_usb_chip_name();
    wc.lang = ui_language_tag(g_lang_code);
    wc.press_ps = web_press_ps;
    wc.ps_combo_get = web_ps_combo_get;
    wc.pad_user = web_pad_user;
    wc.users_json = web_users_json;
    wc.ps_combo_set = web_ps_combo_set;
    log_line("ps combos: %d model(s) with a PS combination", pscombo_load(PSCOMBO_PATH));
    g_web = web_start(&wc, WEB_PORT);

    local_ip(ip);
    snprintf(url, sizeof url, "http://%s:%d/", ip, WEB_PORT);
    if (g_web)
        notify(TR("AnyPad PS5 %s\nMenu: %s (o Contenido multimedia > AnyPad)\nAl emparejar un mando, elige Juego rapido / Invitado cuando la consola lo pregunte", "AnyPad PS5 %s\nMenu: %s (or Media > AnyPad)\nWhen you pair a controller, choose Quick play / Guest when the console asks"), ANYPAD_VERSION, url);
    else
        notify(TR("AnyPad PS5 %s\nNo se pudo abrir la pagina del menu: puerto %d ocupado. Si otro payload de mandos sigue en marcha, paralo desde su menu", "AnyPad PS5 %s\nCould not open the menu page: port %d in use. If another controller payload is still running, stop it from its menu"),
               ANYPAD_VERSION, WEB_PORT);

    sysinfo_log();

    /* The entry in the media row that opens the menu in the browser. Done
     * before the credentials are raised for the pads, as Payload Manager does
     * it with its own; /data/anypad/no_icon skips it, remove_icon undoes it. */
    if (access(RM_ICON_FLAG, F_OK) == 0) {
        apps_remove_launcher();
        unlink(RM_ICON_FLAG);
    } else if (access(NO_ICON_FLAG, F_OK) != 0) {
        apps_install_launcher();
    }

    /* Without virtual pads there is nothing to connect controllers to:
     * Bluetooth is not touched at all, and the menu says why. */
    g_vpad_ok = vpad_init();
    if (!g_vpad_ok) {
        g_bt_state = WEB_BT_FAILED;
        snprintf(g_bt_reason, sizeof g_bt_reason,
                 "No se pueden crear mandos virtuales en este sistema (ver el log). No se ha tocado el Bluetooth.");
        notify(TR("AnyPad PS5: no se pueden crear mandos virtuales.\nVer el menu o el log. El Bluetooth no se ha tocado", "AnyPad PS5: cannot create virtual controllers.\nSee the menu or the log. Bluetooth was not touched"));
    } else {
        bt_begin();
    }

    while (!g_stop && !g_web_stop) {
        long now;

        if (g_host) host_poll(g_host, 4);
        else usleep(4000);
        now = now_ms();
        web_poll(g_web);
        if (g_vpad_ok) vpad_poll(now);

        /* The page follows the network, as Payload Manager's does: every 5 s the
         * console's address is looked at and the page is served again if the
         * address changed, the network was lost, or the listener died (pulling
         * the cable or changing the DNS leaves it dead with the process alive). */
        if (now - last_net >= 5000) {
            char nip[16];
            int changed, dead;

            last_net = now;
            local_ip(nip);
            changed = strcmp(nip, ip) != 0;
            dead = !web_alive(g_web, WEB_PORT);
            if (changed || dead) {
                log_line("web: %s (%s -> %s), serving the page again", dead ? "listener dead" : "network changed", ip, nip);
                web_stop(g_web);
                usleep(300000);
                g_web = web_start(&wc, WEB_PORT);
                snprintf(ip, sizeof ip, "%s", nip);
                if (g_web && strcmp(nip, "127.0.0.1") != 0)
                    notify(TR("AnyPad PS5: pagina de nuevo en http://%s:%d/", "AnyPad PS5: page back at http://%s:%d/"), nip, WEB_PORT);
                else if (!g_web)
                    log_line("web: could not serve the page again; will try in 5 s");
            }
        }

        /* Rest mode on its way: leave cleanly before it, not after. */
        if (now - last_power >= 200) {
            int ps = power_state();
            last_power = now;
            if (ps == POWER_GOING_TO_REST || ps == POWER_IN_REST) {
                why = "rest mode";
                notify(TR("AnyPad PS5: parado por el modo reposo.\nLanzalo de nuevo al despertar", "AnyPad PS5: stopped by rest mode.\nRun it again after waking up"));
                break;
            }
        }

        /* Who is signed in, logged whenever it changes (the page reads it live). */
        if (g_vpad_ok && now - last_users_poll >= 2000) {
            last_users_poll = now;
            vpad_users_poll();
        }

        /* A pad whose user signed out is disconnected (it stays paired). Main loop only. */
        if (disconnect_on_logout && g_host && g_vpad_ok && now - last_user >= 1000) {
            int32_t login[4];
            int ok = vpad_login_list(login), k;

            last_user = now;
            for (k = 0; k < HOST_MAX_PADS; k++) {
                int32_t u = vpad_slot_user(k);
                pad_info pi;
                pad_state ps;

                if (!userwatch_step(&uw[k], u, login, 4, ok)) continue;
                if (!host_pad_get(g_host, k, &pi, &ps)) continue;
                /* Only a disconnect that was really sent is logged and counts: a pad that is not
                 * connected or is already closing is left alone and judged again 3 s later. */
                if (!host_disconnect_slot(g_host, k, "user signed out")) continue;
                log_line("slot %d: user %#x signed out, disconnecting pad %02X:%02X:%02X:%02X:%02X:%02X", k,
                         (unsigned)u, pi.addr[5], pi.addr[4], pi.addr[3], pi.addr[2], pi.addr[1], pi.addr[0]);
                vpad_user_gone(u);
            }
        }

        /* The Bluetooth: tries, loss, and the menu's retry button. */
        if (g_bt_state == WEB_BT_TRYING && now >= g_bt_next) bt_try();
        if (g_host && host_transport_lost(g_host)) bt_lost();
        if (g_retry) {
            g_retry = 0;
            if (g_vpad_ok && g_bt_state == WEB_BT_FAILED) {
                log_line("retrying Bluetooth at the user's request");
                bt_begin();
            } else {
                log_line("retry ignored (virtual pads not available, or not failed)");
            }
        }

        check_flags(now);
    }
    if (g_web_stop) why = "stop from the menu";
    else if (g_stop && strcmp(why, "stop requested") == 0) why = "stop requested (flag or signal)";

    log_line("stopping: %s", why);
    signal(SIGALRM, on_stop_timeout);
    alarm(T_STOP_MAX_S);
    web_stop(g_web);
    g_web = NULL;                       /* host_close() still calls on_idle() */
    g_closing = 1;                      /* stopping AnyPad signs nobody out */
    host_close(g_host);                 /* our links; removes our virtual pads */
    g_host = NULL;
    if (g_keep_pairs) {
        log_line("stopping: Bluetooth released, paired pads kept");
    } else {
        unlink(DB_PATH);                /* the session ends: nothing is kept */
        log_line("stopping: Bluetooth released, pads of this session discarded");
    }
    if (g_vpad_ok) {
        vpad_creds_restore();           /* leave the credentials as found */
    }
    lock_release();
    log_line("stopped");
    log_close();
    notify(TR("AnyPad PS5: parado", "AnyPad PS5: stopped"));
    return 0;
}
