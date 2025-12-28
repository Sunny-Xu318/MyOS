#pragma once

/* Toggle for experimental baremetal implementation.
 * By default, Zephyr kernel services are used under the MyOS API.
 * Set MYOS_BAREMETAL to 1 to enable alternate implementations.
 */
#ifndef MYOS_BAREMETAL
#define MYOS_BAREMETAL 0
#endif

/* Tick frequency used by baremetal path; safe to define unconditionally. */
#ifndef MYOS_TICK_HZ
#define MYOS_TICK_HZ 1000
#endif

/* Experimental context switch (separate stacks). Default off for stability. */
#ifndef MYOS_CTX_SWITCH
#define MYOS_CTX_SWITCH 0
#endif

/* Enable experimental context switching (separate stacks). Default off for stability. */
#ifndef MYOS_CTX_SWITCH
#define MYOS_CTX_SWITCH 0
#endif
