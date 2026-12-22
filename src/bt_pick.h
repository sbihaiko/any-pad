/* Which USB device AnyPad may use for Bluetooth, from its ids alone.
 *
 * Only a known, dedicated adapter is used. The console's own chip is never
 * read or written: a read on it takes packets the system's driver waits for,
 * and the DualSense and DS4 stop working until the console restarts. A device
 * on neither list is left alone. */
#ifndef ANYPAD_BT_PICK_H
#define ANYPAD_BT_PICK_H

enum {
    BT_PICK_NO,         /* not a known Bluetooth adapter: leave it alone */
    BT_PICK_INTERNAL,   /* the console's own chip: never touch it */
    BT_PICK_ADAPTER     /* a dedicated adapter AnyPad can use */
};

/* One of BT_PICK_*, from the USB vendor and product ids. */
int bt_pick_classify(unsigned vid, unsigned pid);

/* 1 if it is an adapter with a Realtek chip, which needs its firmware loaded
 * each time it gets power. */
int bt_pick_is_realtek(unsigned vid, unsigned pid);

/* 1 if /dev/ugen<bus>.<addr> must not even be opened: ugen0.2 is the console's
 * own chip on every console seen so far. */
int bt_pick_node_reserved(unsigned bus, unsigned addr);

#endif
