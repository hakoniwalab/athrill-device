/*
 * ABI 1.19: a model whose tick reported ATHRILL_DEVICE_TICK_DEADLINE asks for
 * a tick, because something changed when its next event is or what its tick
 * would do. Does nothing with a runtime that does not offer it.
 */
#ifndef ATHRILL_TICK_REQUEST_H
#define ATHRILL_TICK_REQUEST_H

#include "athrill_device_if.h"

#include <stddef.h>

static inline void athrill_model_request_tick(const AthrillDeviceResourceOps *resources, void *context)
{
	if ((resources != NULL)
	    && (resources->struct_size >= offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(void *))
	    && (resources->request_tick != NULL)) {
		resources->request_tick(context);
	}
}

#endif
