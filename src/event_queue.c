#include "event_queue.h"

#include <errno.h>

#define EVTQ_SIZE 32

static struct myos_event q[EVTQ_SIZE];
static uint16_t head;
static uint16_t tail;
static uint16_t count;
static uint16_t max_depth;
static uint32_t drops;

void myos_evtq_init(void)
{
	head = tail = count = max_depth = 0;
	drops = 0;
}

int myos_evtq_push(struct myos_event ev)
{
	if (count == EVTQ_SIZE) {
		drops++;
		return -ENOMEM;
	}
	q[tail] = ev;
	tail = (tail + 1) % EVTQ_SIZE;
	count++;
	if (count > max_depth) {
		max_depth = count;
	}
	return 0;
}

int myos_evtq_pop(struct myos_event *out)
{
	if (count == 0) {
		return -ENOENT;
	}
	*out = q[head];
	head = (head + 1) % EVTQ_SIZE;
	count--;
	return 0;
}

void myos_evtq_stats(uint16_t *depth, uint16_t *maxd, uint32_t *dropcnt)
{
	if (depth) {
		*depth = count;
	}
	if (maxd) {
		*maxd = max_depth;
	}
	if (dropcnt) {
		*dropcnt = drops;
	}
}
