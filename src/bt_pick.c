#include "bt_pick.h"

#include <stddef.h>

/* To support another adapter, add its line here. */
static const struct { unsigned vid, pid; int realtek; } k_adapters[] = {
    { 0x2357, 0x0604, 1 },      /* TP-Link UB500 (RTL8761BU) */
};

static const struct { unsigned vid, pid; } k_internal[] = {
    { 0x1286, 0x2059 },         /* Marvell/NXP */
    { 0x0E8D, 0x3603 },         /* MediaTek */
};

#define COUNT(a) (sizeof (a) / sizeof (a)[0])

int bt_pick_classify(unsigned vid, unsigned pid)
{
    size_t i;

    for (i = 0; i < COUNT(k_internal); i++)
        if (k_internal[i].vid == vid && k_internal[i].pid == pid) return BT_PICK_INTERNAL;
    for (i = 0; i < COUNT(k_adapters); i++)
        if (k_adapters[i].vid == vid && k_adapters[i].pid == pid) return BT_PICK_ADAPTER;
    return BT_PICK_NO;
}

int bt_pick_is_realtek(unsigned vid, unsigned pid)
{
    size_t i;

    for (i = 0; i < COUNT(k_adapters); i++)
        if (k_adapters[i].vid == vid && k_adapters[i].pid == pid) return k_adapters[i].realtek;
    return 0;
}

int bt_pick_node_reserved(unsigned bus, unsigned addr)
{
    return bus == 0 && addr == 2;
}
