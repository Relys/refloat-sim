// SPDX-License-Identifier: GPL-3.0-or-later
// Deterministic cooperative scheduler on a simulated clock.
// Each VESC_IF->spawn()ed thread runs as a ucontext coroutine; sleep_us() yields
// back to the scheduler, which resumes the thread once sim time reaches its wake time.
#ifndef SIM_SCHED_H
#define SIM_SCHED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct SimThread SimThread;

void sched_init(void);
uint64_t sched_now_us(void);

SimThread *sched_spawn(void (*fn)(void *), void *arg, const char *name);
void sched_request_terminate(SimThread *t);
bool sched_current_should_terminate(void);
// Called from inside a thread: yield until now + us. Outside a thread it's a no-op.
void sched_sleep_us(uint32_t us);

// Earliest wake time among runnable threads, UINT64_MAX if none.
uint64_t sched_next_wake_us(void);
// Advance clock to t_us (must be >= now) and run every thread due by then, in time order.
void sched_advance_to(uint64_t t_us);
// Moves the clock on to t_us if it's behind, running nothing: what sched_advance_to() does when
// no thread is due by then (fw_api.c: the game moves the clock on itself between wakeups).
void sched_catch_up(uint64_t t_us);

typedef struct {
    const char *name;
    uint64_t wakeups;
    bool finished;
} SimThreadStats;
int sched_thread_count(void);
SimThreadStats sched_thread_stats(int i);

#endif
