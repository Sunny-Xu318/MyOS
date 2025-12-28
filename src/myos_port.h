#pragma once
/*
 * Zephyr binding layer for MyOS internal use only.
 * Keeps Zephyr symbols out of public headers so the upper layer
 * looks like a standalone OS interface.
 */

#include "myos_config.h"

#if MYOS_BAREMETAL
/* Baremetal path: delegate to experimental backend */
#include "myos_baremetal.h"
static inline int64_t myos_port_uptime_ms(void)
{
	return (int64_t)(myos_bm_uptime_us() / 1000ULL);
}
static inline void myos_port_sleep_ms(uint32_t ms)
{
	myos_bm_sleep_ms(ms);
}
static inline uint64_t myos_port_now_us(void)
{
	return myos_bm_now_us();
}

#else
#include <zephyr/kernel.h>
#include <zephyr/sys_clock.h>

static inline int64_t myos_port_uptime_ms(void)
{
	return k_uptime_get();
}

static inline void myos_port_sleep_ms(uint32_t ms)
{
	k_msleep(ms);
}

static inline uint64_t myos_port_now_us(void)
{
	uint64_t cyc = k_cycle_get_64();
	uint64_t freq = sys_clock_hw_cycles_per_sec();
	if (freq == 0) {
		return (uint64_t)k_uptime_get() * 1000ULL;
	}
	return (cyc * 1000000ULL) / freq;
}
#endif
