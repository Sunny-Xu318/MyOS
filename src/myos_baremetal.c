#include "myos_config.h"
#include "myos_baremetal.h"

#include <zephyr/kernel.h>
#include <zephyr/sys_clock.h>
#include <errno.h>

/* Placeholder baremetal backend.
 * Use TSC-derived time as independent clock, avoid using Zephyr timers
 * to drive our uptime. Future work: replace with PIT/HPET ISR.
 */

#if MYOS_BAREMETAL

static volatile uint64_t bm_start_cyc;
static uint64_t bm_cyc_freq;

int myos_bm_init(void)
{
	bm_start_cyc = k_cycle_get_64();
	bm_cyc_freq = sys_clock_hw_cycles_per_sec();
	return 0;
}

void myos_bm_start_tick(uint32_t hz)
{
	ARG_UNUSED(hz);
}

uint64_t myos_bm_uptime_us(void)
{
	uint64_t cyc = k_cycle_get_64();
	uint64_t delta_cyc = cyc - bm_start_cyc;
	if (bm_cyc_freq == 0) {
		return (uint64_t)k_uptime_get() * 1000ULL;
	}
	return (delta_cyc * 1000000ULL) / bm_cyc_freq;
}

uint64_t myos_bm_now_us(void)
{
	return myos_bm_uptime_us();
}

void myos_bm_sleep_ms(uint32_t ms)
{
	/* Temporary: reuse Zephyr sleep until baremetal idle/wfi is ready */
	k_msleep(ms);
}

#else
/* If MYOS_BAREMETAL is off, these should never be linked. */
int myos_bm_init(void) { return -ENOTSUP; }
void myos_bm_start_tick(uint32_t hz) { ARG_UNUSED(hz); }
uint64_t myos_bm_uptime_us(void) { return 0; }
uint64_t myos_bm_now_us(void) { return 0; }
void myos_bm_sleep_ms(uint32_t ms) { ARG_UNUSED(ms); }
#endif
