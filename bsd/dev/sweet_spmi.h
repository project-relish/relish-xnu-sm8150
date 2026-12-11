/* Shared C/C++ interface. Init once, on the SweetBattery start thread. */
#ifndef SWEET_BATTERY_SPMI_H
#define SWEET_BATTERY_SPMI_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int sweet_spmi_init(void);
/* Thread context only; 0 success, errno-style failure; *out unchanged on failure. */
int sweet_spmi_read(unsigned sid, unsigned addr, uint8_t *out);
/*
 * 0167: one byte to a PM8150B charger register (SID 2: 0x1061 FCC, 0x1342 ICL override, 0x1365 load cfg,
 * 0x1366 ICL options, 0x1370 USB ICL; nothing else), through a write channel owned by EE0. Thread context; 0 success,
 * errno-style failure.
 */
int sweet_spmi_write(unsigned sid, unsigned addr, uint8_t value);
#ifdef __cplusplus
}
#endif
#endif
