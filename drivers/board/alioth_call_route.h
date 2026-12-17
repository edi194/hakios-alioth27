/* SPDX-License-Identifier: BSD-2-Clause */
#ifndef ALIOTH_CALL_ROUTE_H
#define ALIOTH_CALL_ROUTE_H

#include <stdint.h>

#define ALIOTH_CALL_ROUTE_SYSCTL "kern.hakios.call_audio_route"

/* On read: generation 0 means idle, route -1 means hardware not yet ready.
 * On write: the generation of the call being shown, and route 0 or 1. */
struct alioth_call_route {
	uint32_t generation;
	int32_t route;
};

#endif
