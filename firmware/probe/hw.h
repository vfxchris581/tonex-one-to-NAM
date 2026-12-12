/* Register and mailbox access. On the pedal these are plain volatile memory
 * accesses; under HOST_SIM they go to the simulator in sim.c. */
#ifndef PROBE_HW_H
#define PROBE_HW_H
#include <stdint.h>

#define MBOX_ADDR   0x20240000u          /* OCRAM2: results for the host */
#define MBOX_SIZE   0x21000u             /* header + 128 KB data window */
#define MBOX_NONCE  0x0F00u              /* params written by the host: nonce, */
#define MBOX_START  0x0F04u              /*   flash window start,              */
#define MBOX_LEN    0x0F08u              /*   window length (<= 128 KB)        */

#ifdef HOST_SIM
uint32_t rd32(uint32_t addr);
void     wr32(uint32_t addr, uint32_t val);
uint8_t *mbox(void);
#else
static inline uint32_t rd32(uint32_t a) { return *(volatile uint32_t *)a; }
static inline void wr32(uint32_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline uint8_t *mbox(void) { return (uint8_t *)MBOX_ADDR; }
#endif
#endif
