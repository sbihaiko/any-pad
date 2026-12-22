/* A response curve for the sticks of one pad, chosen by its Bluetooth address.
 *
 * Some pads send their full value at about half their travel (an 8BitDo
 * SN30 Pro on firmware 2.07): nothing past that point can be recovered, but a
 * curve gives finer control near the centre and keeps the full value where
 * the pad reaches it. One line per pad in the settings file:
 *   stick_curve E4:17:D8:64:58:25 50
 * The number is the curve's strength, 0 (straight) to 100 (square). */
#ifndef ANYPAD_STICKCURVE_H
#define ANYPAD_STICKCURVE_H

#include <stdint.h>

/* The strength for the pad at `addr` (6 bytes, least significant first, as
 * the Bluetooth host keeps it), 0 if the file has none. */
int  stickcurve_load(const char *path, const unsigned char addr[6]);

/* Bends one stick (x, y around 128) by `strength`, along its direction. */
void stickcurve_apply(int strength, uint8_t *x, uint8_t *y);

#endif
