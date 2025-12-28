#include "myos_sync.h"
#include "myos_port.h"
#include "myos.h"
#include <string.h>
#include <errno.h>

/* Simple cooperative primitives */

void myos_sem_init(struct myos_sem *s, int initial)
{
	s->count = initial;
	s->waiters = 0;
}

int myos_sem_take(struct myos_sem *s, int32_t timeout_ms)
{
	int64_t deadline = timeout_ms < 0 ? INT64_MAX : myos_port_uptime_ms() + timeout_ms;
	s->waiters++;
	while (myos_port_uptime_ms() <= deadline) {
		if (s->count > 0) {
			s->count--;
			s->waiters--;
			return 0;
		}
		myos_task_block_current();
		myos_yield();
	}
	s->waiters--;
	return -ETIMEDOUT;
}

void myos_sem_give(struct myos_sem *s)
{
	s->count++;
	/* Wake one waiter if any */
	if (s->waiters > 0) {
		myos_task_wake_first_blocked();
	}
}

void myos_mutex_init(struct myos_mutex *m)
{
	m->locked = 0;
	m->owner = -1;
	m->max_wait_prio = 0;
}

int myos_mutex_lock(struct myos_mutex *m, int32_t timeout_ms)
{
	int64_t deadline = timeout_ms < 0 ? INT64_MAX : myos_port_uptime_ms() + timeout_ms;
	int tid = myos_current_task();
	while (myos_port_uptime_ms() <= deadline) {
		if (!m->locked) {
			m->locked = 1;
			m->owner = tid;
			m->max_wait_prio = 0;
			return 0;
		}
		/* simple inheritance: record highest waiter priority */
		int prio = myos_task_priority(tid);
		if (prio > m->max_wait_prio) {
			m->max_wait_prio = prio;
			myos_task_set_effective_prio(m->owner, prio);
		}
		myos_yield();
	}
	return -ETIMEDOUT;
}

void myos_mutex_unlock(struct myos_mutex *m)
{
	m->locked = 0;
	if (m->owner >= 0) {
		myos_task_clear_effective_prio(m->owner);
	}
	m->owner = -1;
	m->max_wait_prio = 0;
}

void myos_queue_init(struct myos_queue *q, void *buf, size_t item_size, size_t capacity)
{
	q->buf = buf;
	q->item_size = item_size;
	q->capacity = capacity;
	q->head = q->tail = q->count = 0;
}

int myos_queue_put(struct myos_queue *q, const void *item)
{
	if (q->count == q->capacity) {
		return -ENOMEM;
	}
	uint8_t *base = (uint8_t *)q->buf;
	memcpy(base + q->tail * q->item_size, item, q->item_size);
	q->tail = (q->tail + 1) % q->capacity;
	q->count++;
	return 0;
}

int myos_queue_get(struct myos_queue *q, void *item)
{
	if (q->count == 0) {
		return -ENOENT;
	}
	uint8_t *base = (uint8_t *)q->buf;
	memcpy(item, base + q->head * q->item_size, q->item_size);
	q->head = (q->head + 1) % q->capacity;
	q->count--;
	return 0;
}

size_t myos_queue_count(struct myos_queue *q)
{
	return q->count;
}

/* --- Soft timers ----------------------------------------------------------- */
static struct myos_timer *timer_list;

void myos_timer_init(struct myos_timer *t, myos_timer_cb_t cb, void *user_data)
{
	t->active = 0;
	t->periodic = 0;
	t->expiry_ms = 0;
	t->period_ms = 0;
	t->cb = cb;
	t->cb_data = user_data;
	t->next = NULL;
}

void myos_timer_start(struct myos_timer *t, int64_t delay_ms, int64_t period_ms)
{
	int64_t now = myos_port_uptime_ms();
	t->expiry_ms = now + delay_ms;
	t->period_ms = period_ms;
	t->periodic = (period_ms > 0);
	t->active = 1;
	/* Insert at head */
	t->next = timer_list;
	timer_list = t;
}

void myos_timer_stop(struct myos_timer *t)
{
	struct myos_timer **pp = &timer_list;
	while (*pp) {
		if (*pp == t) {
			*pp = t->next;
			break;
		}
		pp = &(*pp)->next;
	}
	t->active = 0;
	t->next = NULL;
}

void myos_timer_poll(int64_t now_ms)
{
	struct myos_timer *t = timer_list;
	while (t) {
		if (t->active && now_ms >= t->expiry_ms) {
			if (t->cb) {
				t->cb(t->cb_data);
			}
			if (t->periodic) {
				t->expiry_ms = now_ms + t->period_ms;
			} else {
				struct myos_timer *to_stop = t;
				t = t->next;
				myos_timer_stop(to_stop);
				continue;
			}
		}
		t = t->next;
	}
}
