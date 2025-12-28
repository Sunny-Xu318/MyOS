#pragma once

#include <stdint.h>

enum myos_event_type {
	MYOS_EV_NONE = 0,
	MYOS_EV_TIMER,
	MYOS_EV_UART_RX,
	MYOS_EV_GPIO_TOGGLE,
	MYOS_EV_CMD_LINE,
};

struct myos_event {
	enum myos_event_type type;
	uint32_t data;
};

void myos_evtq_init(void);
int myos_evtq_push(struct myos_event ev); /* returns 0 on success, -ENOMEM on full */
int myos_evtq_pop(struct myos_event *out); /* returns 0 on success, -ENOENT if empty */
void myos_evtq_stats(uint16_t *depth, uint16_t *maxd, uint32_t *dropcnt);
