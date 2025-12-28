#pragma once

#include <stdint.h>
#include <stddef.h>
#include "myos_config.h"

struct myos_sem {
	int count;
	int waiters;
};

struct myos_mutex {
	int locked;
	int owner; /* task id, optional */
	int max_wait_prio;
};

struct myos_queue {
	void *buf;
	size_t item_size;
	size_t capacity;
	size_t head;
	size_t tail;
	size_t count;
};

typedef void (*myos_timer_cb_t)(void *user_data);

struct myos_timer {
	int active;
	int periodic;
	int64_t expiry_ms;
	int64_t period_ms;
	myos_timer_cb_t cb;
	void *cb_data;
	struct myos_timer *next;
};

void myos_sem_init(struct myos_sem *s, int initial);
int myos_sem_take(struct myos_sem *s, int32_t timeout_ms);
void myos_sem_give(struct myos_sem *s);

void myos_mutex_init(struct myos_mutex *m);
int myos_mutex_lock(struct myos_mutex *m, int32_t timeout_ms);
void myos_mutex_unlock(struct myos_mutex *m);

void myos_queue_init(struct myos_queue *q, void *buf, size_t item_size, size_t capacity);
int myos_queue_put(struct myos_queue *q, const void *item);
int myos_queue_get(struct myos_queue *q, void *item);
size_t myos_queue_count(struct myos_queue *q);

void myos_timer_init(struct myos_timer *t, myos_timer_cb_t cb, void *user_data);
void myos_timer_start(struct myos_timer *t, int64_t delay_ms, int64_t period_ms);
void myos_timer_stop(struct myos_timer *t);
void myos_timer_poll(int64_t now_ms);
