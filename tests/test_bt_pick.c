/* Which USB devices may be used for Bluetooth. */
#include "../src/bt_pick.h"

#include <stdio.h>

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

int main(void)
{
    unsigned vid, pid, adapters = 0, internal = 0;

    printf("the adapter, the console's own chips, and everything else\n");
    CHECK(bt_pick_classify(0x2357, 0x0604) == BT_PICK_ADAPTER);     /* TP-Link UB500 */
    CHECK(bt_pick_classify(0x1286, 0x2059) == BT_PICK_INTERNAL);    /* Marvell/NXP */
    CHECK(bt_pick_classify(0x0E8D, 0x3603) == BT_PICK_INTERNAL);    /* MediaTek */
    CHECK(bt_pick_classify(0x054C, 0x0CE6) == BT_PICK_NO);          /* a DualSense on a cable */
    CHECK(bt_pick_classify(0x045E, 0x028E) == BT_PICK_NO);          /* an XInput pad */
    CHECK(bt_pick_classify(0x0604, 0x2357) == BT_PICK_NO);          /* the ids swapped */
    CHECK(bt_pick_classify(0, 0) == BT_PICK_NO);                    /* a descriptor not read */

    printf("the same vendor with another product is not the adapter\n");
    for (pid = 0; pid <= 0xFFFF; pid++) {
        adapters += bt_pick_classify(0x2357, pid) == BT_PICK_ADAPTER;
        for (vid = 0; vid < 2; vid++) {
            static const unsigned own[2] = { 0x1286, 0x0E8D };
            CHECK(bt_pick_classify(own[vid], pid) != BT_PICK_ADAPTER);
            internal += bt_pick_classify(own[vid], pid) == BT_PICK_INTERNAL;
        }
    }
    CHECK(adapters == 1);
    CHECK(internal == 2);

    printf("only a Realtek adapter gets the Realtek firmware\n");
    CHECK(bt_pick_is_realtek(0x2357, 0x0604) == 1);
    CHECK(bt_pick_is_realtek(0x1286, 0x2059) == 0);
    CHECK(bt_pick_is_realtek(0x0E8D, 0x3603) == 0);
    CHECK(bt_pick_is_realtek(0, 0) == 0);

    printf("the console's own node is not even opened\n");
    CHECK(bt_pick_node_reserved(0, 2) == 1);
    CHECK(bt_pick_node_reserved(1, 2) == 0);
    CHECK(bt_pick_node_reserved(0, 3) == 0);
    CHECK(bt_pick_node_reserved(1, 11) == 0);

    printf(g_fail ? "%d check(s) failed\n" : "all bt_pick checks passed\n", g_fail);
    return g_fail != 0;
}
