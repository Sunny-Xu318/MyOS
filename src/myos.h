#pragma once

#include <stdint.h>
#include <stddef.h>
#include "myos_config.h"

/* Simplified cooperative "MyOS" runtime atop Zephyr. All user tasks run in a
 * single Zephyr thread (the scheduler loop). Tasks are expected to be
 * non-blocking and call myos_sleep_ms()/myos_yield() to hand back control.
 */

typedef void (*myos_entry_t)(void *arg);

int myos_init(void);
int myos_task_create(myos_entry_t entry, void *arg, uint8_t priority);
void myos_sleep_ms(uint32_t ms);
void myos_yield(void);
void myos_exit(void);
void myos_run(void);

/* Tick hook from main loop to account for time passage */
void myos_tick(int64_t now_ms);

/* Task control helpers */
void myos_task_enable(int id);
void myos_task_disable(int id);

struct myos_task_info {
	uint8_t priority;
	uint8_t state;
	uint32_t run_count;
};

int myos_get_task_info(int id, struct myos_task_info *out);
int myos_current_task(void);
int myos_task_priority(int id);
void myos_task_set_effective_prio(int id, int prio);
void myos_task_clear_effective_prio(int id);
void myos_task_block_current(void);
void myos_task_wake(int id);
void myos_task_wake_first_blocked(void);

struct myos_heap_info {
	size_t total;
	size_t used;
	size_t free_bytes;
	size_t largest_free;
	size_t free_blocks;
};

void myos_heap_stats(struct myos_heap_info *out);

/* Simple heap API (64 KiB arena, first-fit). */
void myos_heap_init(void);
void *myos_malloc(size_t size);
void myos_free(void *ptr);
