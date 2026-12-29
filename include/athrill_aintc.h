/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_AINTC_H
#define ATHRILL_AINTC_H

#include "athrill_state.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATHRILL_AINTC_LINES 101U
#define ATHRILL_AINTC_CHANNELS 32U

/* One per target. Offsets are relative to the controller's base.
 * Sample the outputs after changing an input or accessing a register. */
typedef struct {
	uint32_t raw[4], enabled[4], levels[4];
	uint8_t channel[ATHRILL_AINTC_LINES];
	uint32_t control, global_enable, host_enable;
	uint32_t vector_base, vector_size, vector_null;
	uint32_t nesting[3]; /* FIQ, IRQ, global, including the write-only override */
	uint32_t pending[2], held_index[2], held_vector[2];
	uint8_t held[2];
} AthrillAintc;

void athrill_aintc_reset(AthrillAintc *controller);
void athrill_aintc_set_line(AthrillAintc *controller, uint32_t line, int asserted);
uint32_t athrill_aintc_read(AthrillAintc *controller, uint32_t offset, uint32_t size);
void athrill_aintc_write(AthrillAintc *controller, uint32_t offset, uint32_t size, uint32_t value);
int athrill_aintc_fiq(const AthrillAintc *controller);
int athrill_aintc_irq(const AthrillAintc *controller);
/* X of docs/design/state/aintc.md, for a snapshot. The controller is reset before it is loaded. */
void athrill_aintc_fields(AthrillAintc *controller, const AthrillStateIo *io);

#ifdef __cplusplus
}
#endif
#endif
