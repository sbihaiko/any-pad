/* HCI over USB to a dedicated Bluetooth adapter (bt_pick.c has the list).
 *
 * The adapter is looked for among the /dev/ugen nodes each time it is opened,
 * since its node changes when it is plugged in again. Only the device
 * descriptor of the other nodes is read. The console's own chip,
 * /dev/ugen0.2, is never opened, and there is no fallback to it: the system's
 * driver reads it, and a second reader breaks the DualSense and DS4 until the
 * console restarts.
 *
 * The layout is the usual one of a USB Bluetooth controller: commands on the
 * control endpoint, events on an interrupt IN endpoint, ACL on two bulk
 * endpoints. The endpoints are read from the configuration descriptor
 * (usb_desc.c).
 */
#ifndef PH_HCI_USB_H
#define PH_HCI_USB_H

#include "hci.h"

/* The USB vendor id of the adapter opened last, 0 if the last open failed. */
int hci_usb_chip_vendor(void);
/* "Realtek (2357:0604)", or "" if the last open failed. */
const char *hci_usb_chip_name(void);
/* 1 if the controller opened last is an adapter nobody else uses. */
int hci_usb_dedicated(void);
/* 1 if the controller opened last has a Realtek chip, which needs its firmware
 * (rtl_fw.c) before anything else. */
int hci_usb_needs_rtl_fw(void);
/* 1 if the last open failed because no adapter was found. */
int hci_usb_missing(void);
/* Opens the adapter. Returns 0 if there is none or it cannot be opened, with
 * the reason logged. */
int hci_usb_open(hci_t *out);

#endif
