#include "myos.h"
#include "myos_port.h"
#if MYOS_BAREMETAL
#include "myos_baremetal.h"
#endif
#include "myos_sync.h"

#include <zephyr/logging/log.h>
#include <errno.h>
#include <string.h>
#include <stdbool.h>

LOG_MODULE_REGISTER(myos_core, LOG_LEVEL_INF);

/* --- Physical allocator (page based) + Heap -------------------------------- */

#define MYOS_PAGE_SIZE 4096
#define MYOS_PHY_PAGES 64 /* 64 pages -> 256 KiB */
#define MYOS_PHY_SIZE (MYOS_PAGE_SIZE * MYOS_PHY_PAGES)

static uint8_t phys_mem[MYOS_PHY_SIZE] __aligned(MYOS_PAGE_SIZE);
static uint8_t phys_page_used[MYOS_PHY_PAGES];

static void phys_init(void)
{
	memset(phys_page_used, 0, sizeof(phys_page_used));
}

static void *phys_alloc_pages(int pages)
{
	if (pages <= 0 || pages > MYOS_PHY_PAGES) {
		return NULL;
	}
	for (int i = 0; i <= MYOS_PHY_PAGES - pages; i++) {
		bool ok = true;
		for (int j = 0; j < pages; j++) {
			if (phys_page_used[i + j]) {
				ok = false;
				break;
			}
		}
		if (ok) {
			for (int j = 0; j < pages; j++) {
				phys_page_used[i + j] = 1;
			}
			return &phys_mem[i * MYOS_PAGE_SIZE];
		}
	}
	return NULL;
}

static void phys_free_pages(void *ptr, int pages)
{
	if (!ptr || pages <= 0) {
		return;
	}
	uintptr_t off = (uint8_t *)ptr - phys_mem;
	if (off % MYOS_PAGE_SIZE) {
		return;
	}
	int idx = off / MYOS_PAGE_SIZE;
	if (idx < 0 || idx + pages > MYOS_PHY_PAGES) {
		return;
	}
	for (int j = 0; j < pages; j++) {
		phys_page_used[idx + j] = 0;
	}
}

#define MYOS_HEAP_INIT_PAGES 16 /* 64 KiB initial heap */
#define MYOS_HEAP_GROW_PAGES 4  /* 16 KiB grow step */
#define ALIGN_UP(x, a) (((x) + ((a)-1)) & ~((a)-1))

struct blk {
	size_t size;
	int free;
	struct blk *next;
};

static struct blk *free_list;
static uint8_t *heap_base;
static size_t heap_total;

void myos_heap_init(void)
{
	phys_init();
	void *init_mem = phys_alloc_pages(MYOS_HEAP_INIT_PAGES);
	if (!init_mem) {
		free_list = NULL;
		heap_base = NULL;
		heap_total = 0;
		return;
	}
	heap_base = (uint8_t *)init_mem;
	heap_total = MYOS_HEAP_INIT_PAGES * MYOS_PAGE_SIZE;
	free_list = (struct blk *)heap_base;
	free_list->size = heap_total - sizeof(struct blk);
	free_list->free = 1;
	free_list->next = NULL;
}

static void try_merge(struct blk *b)
{
	while (b->next && b->next->free) {
		b->size += sizeof(struct blk) + b->next->size;
		b->next = b->next->next;
	}
}

void *myos_malloc(size_t size)
{
	if (size == 0) {
		return NULL;
	}
	size = ALIGN_UP(size, sizeof(void *));

	struct blk *cur = free_list;
	struct blk *prev = NULL;

	while (cur) {
		if (cur->free && cur->size >= size) {
			/* Split if large enough */
			if (cur->size >= size + sizeof(struct blk) + 16) {
				struct blk *n = (struct blk *)((uint8_t *)cur + sizeof(struct blk) + size);
				n->size = cur->size - size - sizeof(struct blk);
				n->free = 1;
				n->next = cur->next;
				cur->next = n;
				cur->size = size;
			}
			cur->free = 0;
			return (uint8_t *)cur + sizeof(struct blk);
		}
		prev = cur;
		cur = cur->next;
	}

	/* Try to grow heap */
	void *grow = phys_alloc_pages(MYOS_HEAP_GROW_PAGES);
	if (grow) {
		size_t grow_size = MYOS_HEAP_GROW_PAGES * MYOS_PAGE_SIZE;
		struct blk *nb = (struct blk *)grow;
		nb->size = grow_size - sizeof(struct blk);
		nb->free = 1;
		nb->next = NULL;
		if (prev) {
			prev->next = nb;
		} else {
			free_list = nb;
		}
		heap_total += grow_size;
		/* retry allocation */
		return myos_malloc(size);
	}

	return NULL;
}

void myos_free(void *ptr)
{
	if (!ptr) {
		return;
	}
	struct blk *b = (struct blk *)((uint8_t *)ptr - sizeof(struct blk));
	b->free = 1;

	/* Merge with next */
	try_merge(b);

	/* Merge with previous */
	struct blk *cur = free_list;
	struct blk *prev = NULL;
	while (cur && cur != b) {
		prev = cur;
		cur = cur->next;
	}
	if (prev && prev->free) {
		try_merge(prev);
	}
}

/* --- Scheduler -------------------------------------------------------------- */

enum task_state {
	TASK_UNUSED = 0,
	TASK_READY,
	TASK_SLEEP,
	TASK_BLOCKED,
	TASK_EXIT,
};

struct myos_ctx {
	uint64_t rsp;
	uint64_t rbp;
	uint64_t rbx;
	uint64_t r12;
	uint64_t r13;
	uint64_t r14;
	uint64_t r15;
	uint64_t rip;
};

struct task {
	struct myos_ctx ctx;
	myos_entry_t entry;
	void *arg;
	uint8_t priority;
	enum task_state state;
	int should_yield;
	int marked_exit;
	int in_ready;
	int pad;
	int64_t wakeup_ms;
	uint32_t run_count;
	/* Stack buffer */
	uint8_t *stack_base;
	size_t stack_size;
};

#define MAX_TASKS 8
#define MYOS_STACK_SIZE 2048
static struct task tasks[MAX_TASKS];
static int current = -1;

/* Time slicing (ms). 0 means no slicing. */
static uint32_t sched_timeslice_ms = 10;
static int64_t slice_deadline = 0;
static int scheduler_running;
static uint64_t sched_rip_ret; /* unused placeholder */
static struct task sched_ctx;
static volatile int preempt_pending;
static struct myos_timer preempt_timer;
static int inherit_prio[MAX_TASKS]; /* effective priority for inheritance */

#if MYOS_CTX_SWITCH
/* Assembly context switch: save current, restore next */
__attribute__((noinline)) static void ctx_switch(struct task *from, struct task *to)
{
	/* Save callee-saved registers and RIP of caller, then jump to to->rip */
	__asm__ volatile(
		/* Save */
		"mov %%rsp, 0(%0)\n\t"
		"mov %%rbp, 8(%0)\n\t"
		"mov %%rbx, 16(%0)\n\t"
		"mov %%r12, 24(%0)\n\t"
		"mov %%r13, 32(%0)\n\t"
		"mov %%r14, 40(%0)\n\t"
		"mov %%r15, 48(%0)\n\t"
		"lea 0f(%%rip), %%rax\n\t"
		"mov %%rax, 56(%0)\n\t"
		/* Restore */
		"mov 0(%1), %%rsp\n\t"
		"mov 8(%1), %%rbp\n\t"
		"mov 16(%1), %%rbx\n\t"
		"mov 24(%1), %%r12\n\t"
		"mov 32(%1), %%r13\n\t"
		"mov 40(%1), %%r14\n\t"
		"mov 48(%1), %%r15\n\t"
		"jmp *56(%1)\n\t"
		"0:\n\t"
		: /* no outputs */
		: "r"(&from->ctx), "r"(&to->ctx)
		: "rax", "memory");
}

/* Save current scheduler context into sched_ctx */
static void save_sched_ctx(void)
{
	__asm__ volatile(
		"mov %%rsp, 0(%0)\n\t"
		"mov %%rbp, 8(%0)\n\t"
		"mov %%rbx, 16(%0)\n\t"
		"mov %%r12, 24(%0)\n\t"
		"mov %%r13, 32(%0)\n\t"
		"mov %%r14, 40(%0)\n\t"
		"mov %%r15, 48(%0)\n\t"
		"lea 0f(%%rip), %%rax\n\t"
		"mov %%rax, 56(%0)\n\t"
		"0:\n\t"
		: /* no outputs */
		: "r"(&sched_ctx.ctx)
		: "rax", "memory");
}

static void preempt_tick_cb(void *arg)
{
	ARG_UNUSED(arg);
	preempt_pending = 1;
}
#endif

static void task_trampoline(void)
{
	/* On entry, current points to this task */
	while (1) {
		if (current < 0 || current >= MAX_TASKS) {
			break;
		}
		tasks[current].entry(tasks[current].arg);
		/* If task returns, mark exit and yield */
		tasks[current].marked_exit = 1;
		tasks[current].state = TASK_EXIT;
		tasks[current].should_yield = 1;
		/* Switch back to scheduler */
#if MYOS_CTX_SWITCH
		ctx_switch(&tasks[current], &sched_ctx);
#else
		return;
#endif
	}
	/* Should not reach here */
	while (1) {
		/* simple halt */
	}
}

static void ready_clear(void)
{
	for (int i = 0; i < MAX_TASKS; i++) {
		tasks[i].in_ready = 0;
	}
}

static void ready_push(int idx)
{
	ARG_UNUSED(idx);
}

static int ready_pop_best(void)
{
	int best_idx = -1;
	uint8_t best_prio = 0;
	for (int i = 0; i < MAX_TASKS; i++) {
		if (tasks[i].state != TASK_READY) {
			continue;
		}
		int eff = inherit_prio[i] ? inherit_prio[i] : tasks[i].priority;
		if (best_idx < 0 || eff > best_prio) {
			best_idx = i;
			best_prio = eff;
		}
	}
	return best_idx;
}

int myos_init(void)
{
#if MYOS_BAREMETAL
	myos_bm_init();
	myos_bm_start_tick(MYOS_TICK_HZ); /* independent tick */
#endif
	myos_heap_init();
	for (int i = 0; i < MAX_TASKS; i++) {
		tasks[i].state = TASK_UNUSED;
	}
	ready_clear();
#if MYOS_CTX_SWITCH
	myos_timer_init(&preempt_timer, preempt_tick_cb, NULL);
	myos_timer_start(&preempt_timer, 1, 1);
#endif
	return 0;
}

int myos_task_create(myos_entry_t entry, void *arg, uint8_t priority)
{
	for (int i = 0; i < MAX_TASKS; i++) {
		if (tasks[i].state == TASK_UNUSED) {
			/* Stack allocation */
			static uint8_t stacks[MAX_TASKS][MYOS_STACK_SIZE];
			tasks[i].stack_base = stacks[i];
			tasks[i].stack_size = MYOS_STACK_SIZE;
			uint64_t sp = (uint64_t)(tasks[i].stack_base + tasks[i].stack_size);
			sp = (sp & ~0xFULL) - 8; /* align like a call frame */
			tasks[i].ctx.rsp = sp;
			tasks[i].ctx.rbp = 0;
			tasks[i].ctx.rbx = 0;
			tasks[i].ctx.r12 = 0;
			tasks[i].ctx.r13 = 0;
			tasks[i].ctx.r14 = 0;
			tasks[i].ctx.r15 = 0;
			tasks[i].ctx.rip = (uint64_t)task_trampoline;
			tasks[i].entry = entry;
			tasks[i].arg = arg;
			tasks[i].priority = priority;
			tasks[i].state = TASK_READY;
			tasks[i].should_yield = 0;
			tasks[i].marked_exit = 0;
			tasks[i].wakeup_ms = 0;
			tasks[i].run_count = 0;
			ready_push(i);
			return i;
		}
	}
	return -ENOMEM;
}

void myos_sleep_ms(uint32_t ms)
{
	if (current < 0) {
		return;
	}
	tasks[current].state = TASK_SLEEP;
	tasks[current].wakeup_ms = myos_port_uptime_ms() + ms;
	tasks[current].in_ready = 0;
	tasks[current].should_yield = 1;
	if (scheduler_running) {
#if MYOS_CTX_SWITCH
		ctx_switch(&tasks[current], &sched_ctx);
#endif
	}
}

void myos_yield(void)
{
	if (current >= 0) {
		tasks[current].should_yield = 1;
		if (scheduler_running) {
#if MYOS_CTX_SWITCH
			ctx_switch(&tasks[current], &sched_ctx);
#endif
		}
	}
}

void myos_exit(void)
{
	if (current >= 0) {
		tasks[current].marked_exit = 1;
		tasks[current].should_yield = 1;
		if (scheduler_running) {
#if MYOS_CTX_SWITCH
			ctx_switch(&tasks[current], &sched_ctx);
#endif
		}
	}
}

void myos_tick(int64_t now_ms)
{
	/* currently only used for time slicing deadline */
	slice_deadline = now_ms + sched_timeslice_ms;
}

void myos_task_enable(int id)
{
	if (id >= 0 && id < MAX_TASKS && tasks[id].state != TASK_UNUSED) {
		tasks[id].state = TASK_READY;
		ready_push(id);
	}
}

void myos_task_disable(int id)
{
	if (id >= 0 && id < MAX_TASKS && tasks[id].state != TASK_UNUSED) {
		tasks[id].state = TASK_EXIT;
		tasks[id].in_ready = 0;
	}
}

int myos_get_task_info(int id, struct myos_task_info *out)
{
	if (id < 0 || id >= MAX_TASKS || tasks[id].state == TASK_UNUSED) {
		return -EINVAL;
	}
	out->priority = tasks[id].priority;
	out->state = tasks[id].state;
	out->run_count = tasks[id].run_count;
	return 0;
}

int myos_current_task(void)
{
	return current;
}

int myos_task_priority(int id)
{
	if (id < 0 || id >= MAX_TASKS || tasks[id].state == TASK_UNUSED) {
		return -EINVAL;
	}
	if (inherit_prio[id] > 0) {
		return inherit_prio[id];
	}
	return tasks[id].priority;
}

void myos_task_set_effective_prio(int id, int prio)
{
	if (id < 0 || id >= MAX_TASKS) {
		return;
	}
	inherit_prio[id] = prio;
}

void myos_task_clear_effective_prio(int id)
{
	if (id < 0 || id >= MAX_TASKS) {
		return;
	}
	inherit_prio[id] = 0;
}

void myos_task_block_current(void)
{
	if (current >= 0 && current < MAX_TASKS) {
		tasks[current].state = TASK_BLOCKED;
		tasks[current].in_ready = 0;
		tasks[current].should_yield = 1;
	}
}

void myos_task_wake(int id)
{
	if (id >= 0 && id < MAX_TASKS && tasks[id].state == TASK_BLOCKED) {
		tasks[id].state = TASK_READY;
	}
}

void myos_task_wake_first_blocked(void)
{
	for (int i = 0; i < MAX_TASKS; i++) {
		if (tasks[i].state == TASK_BLOCKED) {
			tasks[i].state = TASK_READY;
			break;
		}
	}
}

void myos_heap_stats(struct myos_heap_info *out)
{
	size_t free_bytes = 0;
	size_t free_blocks = 0;
	size_t largest = 0;

	struct blk *cur = free_list;
	while (cur) {
		if (cur->free) {
			free_bytes += cur->size;
			free_blocks++;
			if (cur->size > largest) {
				largest = cur->size;
			}
		}
		cur = cur->next;
	}

	out->total = heap_total;
	out->free_bytes = free_bytes;
	out->used = heap_total - free_bytes;
	out->largest_free = largest;
	out->free_blocks = free_blocks;
}

void myos_run(void)
{
	scheduler_running = 1;
#if MYOS_CTX_SWITCH
	save_sched_ctx();
#endif

	while (1) {
		int64_t now = myos_port_uptime_ms();

		/* Soft timer poll (keeps MyOS timers active even in cooperative mode) */
		myos_timer_poll(now);

		/* Wake sleepers */
		for (int i = 0; i < MAX_TASKS; i++) {
			if (tasks[i].state == TASK_SLEEP && now >= tasks[i].wakeup_ms) {
				tasks[i].state = TASK_READY;
				ready_push(i);
			}
		}

		int next = ready_pop_best();
		if (next < 0) {
			myos_port_sleep_ms(1);
			continue;
		}

	current = next;
	tasks[current].in_ready = 0;
	tasks[current].should_yield = 0;
	tasks[current].marked_exit = 0;

		/* Time slice reset */
		myos_tick(now);
		preempt_pending = 0;

		/* Switch to task context */
#if MYOS_CTX_SWITCH
	ctx_switch(&sched_ctx, &tasks[current]);
	/* Returned from task via ctx_switch back to scheduler */
	tasks[current].run_count++;
	if (tasks[current].marked_exit) {
		tasks[current].state = TASK_EXIT;
		tasks[current].in_ready = 0;
	} else if (tasks[current].state == TASK_READY) {
		tasks[current].in_ready = 0;
		ready_push(current);
	}
#else
	tasks[current].entry(tasks[current].arg);
	tasks[current].run_count++;
	if (preempt_pending) {
		tasks[current].should_yield = 1;
	}
	if (tasks[current].marked_exit) {
		tasks[current].state = TASK_EXIT;
		tasks[current].in_ready = 0;
	} else if (tasks[current].state == TASK_READY) {
		tasks[current].in_ready = 0;
			ready_push(current);
		}
#endif
	}
}
