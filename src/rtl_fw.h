/* Firmware of the Realtek RTL8761BU, the chip of USB Bluetooth adapters such
 * as the TP-Link UB500.
 *
 * The chip starts from a ROM that needs a patch in RAM. The patch survives as
 * long as the adapter has power, so a chip patched by an earlier run is
 * recognised and left alone.
 *
 * The files are not part of AnyPad. They come from linux-firmware (rtl_bt/)
 * and are read when needed: rtl8761bu_fw.bin (required) and
 * rtl8761bu_config.bin (optional, as in Linux).
 */
#ifndef PH_RTL_FW_H
#define PH_RTL_FW_H

#include <stdint.h>

#include "hci.h"

#define RTL_FW_FILE     "rtl8761bu_fw.bin"
#define RTL_CONFIG_FILE "rtl8761bu_config.bin"

/* Makes the chip ready: loads the firmware in dir unless the chip already runs
 * it. Returns 1 when the chip is ready, 0 on failure with the reason in err.
 * It reads events itself and drops the ones it does not wait for, so it runs
 * before the host stack starts. It sends no HCI Reset: the caller does, after. */
int rtl_fw_load(hci_t *hci, const char *dir, char *err, int errlen);

/* Checks that fw is a firmware file for the RTL8761B. Returns 1 with the
 * firmware's version (as the patched chip reports it: HCI revision << 16 | LMP
 * subversion), or 0 with the reason in err. */
int rtl_fw_version(const unsigned char *fw, int fwlen, uint32_t *version, char *err, int errlen);

/* Builds what is sent to the chip: the patch for this ROM version, the
 * firmware's version in its last 4 bytes, then the configuration (cfglen 0:
 * none). Returns its length, or 0 with the reason in err. */
int rtl_fw_build(const unsigned char *fw, int fwlen, const unsigned char *cfg, int cfglen,
                 unsigned rom_version, unsigned char *out, int max, char *err, int errlen);

#endif
