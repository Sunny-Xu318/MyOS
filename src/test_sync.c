#include "myos.h"
#include "myos_sync.h"
#include <zephyr/sys/util.h>

static struct myos_sem t_sem;
static struct myos_mutex t_mutex;
static struct myos_queue t_queue;
static uint8_t qbuf[8 * sizeof(int)];
static struct myos_timer t_timer;

static volatile int timer_fired;
static volatile int test_done;

static void timer_cb(void *arg)
{
	ARG_UNUSED(arg);
	timer_fired++;
}

static void task_sem_mutex(void *arg)
{
	ARG_UNUSED(arg);
	/* Take mutex, post to queue, give sem, release mutex */
	if (myos_mutex_lock(&t_mutex, 100) == 0) {
		int val = 42;
		myos_queue_put(&t_queue, &val);
		myos_mutex_unlock(&t_mutex);
	}
	myos_sem_give(&t_sem);
	test_done = 1;
	myos_exit();
}

static void task_waiter(void *arg)
{
	ARG_UNUSED(arg);
	if (myos_sem_take(&t_sem, 1000) == 0) {
		int val = 0;
		if (myos_queue_get(&t_queue, &val) == 0) {
			printk("sync test: queue got %d\n", val);
		} else {
			printk("sync test: queue empty\n");
		}
	} else {
		printk("sync test: sem timeout\n");
	}
	myos_exit();
}

static void task_timer_check(void *arg)
{
	ARG_UNUSED(arg);
	/* Wait for both the one-shot timer and the producer task to complete */
	int wait_ms = 0;
	while ((timer_fired == 0 || !test_done) && wait_ms < 100) {
		myos_sleep_ms(1);
		wait_ms++;
	}
	if (timer_fired > 0 && test_done) {
		printk("sync test: timer fired %d\n", timer_fired);
	} else {
		printk("sync test: timer wait timeout tf=%d done=%d\n",
		       timer_fired, test_done);
	}
	myos_exit();
}

void sync_test_init(void)
{
	myos_sem_init(&t_sem, 0);
	myos_mutex_init(&t_mutex);
	myos_queue_init(&t_queue, qbuf, sizeof(int), 8);
	timer_fired = 0;
	test_done = 0;
	myos_timer_init(&t_timer, timer_cb, NULL);
	myos_timer_start(&t_timer, 5, 0);

	myos_task_create(task_sem_mutex, NULL, 2);
	myos_task_create(task_waiter, NULL, 2);
	myos_task_create(task_timer_check, NULL, 1);
}
