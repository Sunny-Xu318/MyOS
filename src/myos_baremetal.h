#pragma once

#include <stdint.h>

/* Experimental baremetal backend for MyOS.
 * Currently provides placeholders; real GDT/IDT/tick setup can be
 * implemented incrementally without touching the public API.
 */
int myos_bm_init(void);
void myos_bm_start_tick(uint32_t hz);
uint64_t myos_bm_uptime_us(void);
void myos_bm_sleep_ms(uint32_t ms);
uint64_t myos_bm_now_us(void);
