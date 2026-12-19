/* Decides when a pad's PS5 user has signed out. Pure: no console APIs. */
#ifndef ANYPAD_USERWATCH_H
#define ANYPAD_USERWATCH_H

#include <stdint.h>

#define USERWATCH_CHECKS 3      /* consecutive checks (about 3 s) the user must be absent */

typedef struct {
    int absent;                 /* consecutive checks without the user */
} userwatch;

/* One check, about once per second, for one pad.
 *   bound   the user the pad's virtual DualSense is bound to, -1 if never bound
 *   login   the signed-in list (n entries; -1 and 0 mean empty)
 *   list_ok 0 if the list could not be read
 * Returns 1 when the pad must be disconnected (the count then starts again). */
int userwatch_step(userwatch *w, int32_t bound, const int32_t *login, int n, int list_ok);

/* disconnect_on_logout in a settings file ("key=value" lines, # comments).
 * Default 0 (off); a missing file or key keeps it. */
int userwatch_setting_load(const char *path);

/* Any 0/1 flag of the same file; def when the file or the key is missing. */
int userwatch_flag(const char *path, const char *key, int def);

#endif
