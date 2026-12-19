#include "userwatch.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int userwatch_step(userwatch *w, int32_t bound, const int32_t *login, int n, int list_ok)
{
    int i;

    if (bound == -1 || !list_ok) {      /* nothing to judge: never guess from a failed read */
        w->absent = 0;
        return 0;
    }
    for (i = 0; i < n; i++)
        if (login[i] != -1 && login[i] != 0 && (uint32_t)login[i] == (uint32_t)bound) {
            w->absent = 0;
            return 0;
        }
    if (++w->absent < USERWATCH_CHECKS) return 0;
    w->absent = 0;
    return 1;
}

int userwatch_flag(const char *path, const char *key, int def)
{
    char line[128];
    int v = def;
    size_t kn = strlen(key);
    FILE *f = fopen(path, "r");

    if (!f) return def;
    while (fgets(line, sizeof line, f)) {
        char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (strncmp(p, key, kn) != 0) continue;
        p += kn;
        while (*p == ' ' || *p == '\t') p++;
        if (*p != '=') continue;
        p++;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '0' || *p == '1') v = *p - '0';
    }
    fclose(f);
    return v;
}

int userwatch_setting_load(const char *path)
{
    return userwatch_flag(path, "disconnect_on_logout", 0);
}
