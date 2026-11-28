// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE
#include "sched.h"

#include <stdio.h>
#include <stdlib.h>

#ifdef __EMSCRIPTEN__
// In the browser build (web/, `make web`) there is no ucontext: each thread is an Emscripten
// fiber (Asyncify unwinds and rewinds the wasm stack on a switch). A fiber needs its own C stack
// and a buffer for the unwound call frames.
#include <emscripten/fiber.h>
typedef emscripten_fiber_t sim_ctx_t;
#define ASYNC_SIZE (64 * 1024)
#else
#include <ucontext.h>
typedef ucontext_t sim_ctx_t;
#endif

#define MAX_THREADS 16
#define STACK_SIZE (256 * 1024)

struct SimThread {
    sim_ctx_t ctx;
#ifdef __EMSCRIPTEN__
    void *async_buf;
#endif
    void *stack;
    void (*fn)(void *);
    void *arg;
    const char *name;
    uint64_t wake_us;
    uint64_t wakeups;
    bool terminate;
    bool finished;
};

static SimThread g_threads[MAX_THREADS];
static int g_nthreads;
static SimThread *g_current;
static sim_ctx_t g_sched_ctx;
static uint64_t g_now_us;

#ifdef __EMSCRIPTEN__
static char g_sched_async[ASYNC_SIZE];
// the scheduler (the caller's context) to a thread, and back
static void ctx_enter(SimThread *t) {
    emscripten_fiber_init_from_current_context(&g_sched_ctx, g_sched_async, sizeof(g_sched_async));
    emscripten_fiber_swap(&g_sched_ctx, &t->ctx);
}
static void ctx_leave(SimThread *t) {
    emscripten_fiber_swap(&t->ctx, &g_sched_ctx);
}
#else
static void ctx_enter(SimThread *t) {
    swapcontext(&g_sched_ctx, &t->ctx);
}
static void ctx_leave(SimThread *t) {
    swapcontext(&t->ctx, &g_sched_ctx);
}
#endif

void sched_init(void) {
    // (a restart: the previous run's threads have all been terminated; drop their stacks)
    for (int i = 0; i < g_nthreads; i++) {
        free(g_threads[i].stack);
        g_threads[i].stack = NULL;
#ifdef __EMSCRIPTEN__
        free(g_threads[i].async_buf);
        g_threads[i].async_buf = NULL;
#endif
    }
    g_nthreads = 0;
    g_current = NULL;
    g_now_us = 0;
}

uint64_t sched_now_us(void) {
    return g_now_us;
}

#ifdef __EMSCRIPTEN__
static void trampoline(void *arg) {
    SimThread *t = arg;
    t->fn(t->arg);
    t->finished = true;
    for (;;) ctx_leave(t);  // (a fiber must never return: hand back to the scheduler for good)
}
#else
static void trampoline(int idx) {
    SimThread *t = &g_threads[idx];
    t->fn(t->arg);
    t->finished = true;
    // returning resumes uc_link (the scheduler)
}
#endif

SimThread *sched_spawn(void (*fn)(void *), void *arg, const char *name) {
    if (g_nthreads >= MAX_THREADS) {
        return NULL;
    }
    int idx = g_nthreads++;
    g_threads[idx] = (SimThread){.fn = fn, .arg = arg, .name = name, .wake_us = g_now_us};
    g_threads[idx].stack = malloc(STACK_SIZE);
#ifdef __EMSCRIPTEN__
    g_threads[idx].async_buf = malloc(ASYNC_SIZE);
    emscripten_fiber_init(&g_threads[idx].ctx, trampoline, &g_threads[idx], g_threads[idx].stack, STACK_SIZE,
                          g_threads[idx].async_buf, ASYNC_SIZE);
#else
    getcontext(&g_threads[idx].ctx);
    g_threads[idx].ctx.uc_stack.ss_sp = g_threads[idx].stack;
    g_threads[idx].ctx.uc_stack.ss_size = STACK_SIZE;
    g_threads[idx].ctx.uc_link = &g_sched_ctx;
    makecontext(&g_threads[idx].ctx, (void (*)(void)) trampoline, 1, idx);
#endif
    return &g_threads[idx];
}

// Like the firmware's request_terminate (ChibiOS terminate + wait), this returns only once
// the thread has seen the request and exited: callers free the thread's data right after
// (Refloat's stop() does). Simulated time doesn't move while it winds down.
void sched_request_terminate(SimThread *t) {
    if (!t) {
        return;
    }
    t->terminate = true;
    if (g_current) {
        return;  // asked from inside a thread: can't wait here; it exits on its next wakeup
    }
    for (int guard = 0; !t->finished && guard < 100000; guard++) {
        g_current = t;
        ctx_enter(t);
        g_current = NULL;
    }
}

bool sched_current_should_terminate(void) {
    return g_current ? g_current->terminate : false;
}

void sched_sleep_us(uint32_t us) {
    if (!g_current) {
        return;
    }
    SimThread *t = g_current;
    // A zero-length sleep still yields, with at least 1 us so time always moves.
    t->wake_us = g_now_us + (us ? us : 1);
    ctx_leave(t);
}

uint64_t sched_next_wake_us(void) {
    uint64_t m = UINT64_MAX;
    for (int i = 0; i < g_nthreads; i++) {
        if (!g_threads[i].finished && g_threads[i].wake_us < m) {
            m = g_threads[i].wake_us;
        }
    }
    return m;
}

void sched_advance_to(uint64_t t_us) {
    for (;;) {
        // pick the earliest due thread (lowest index wins ties -> deterministic)
        SimThread *next = NULL;
        for (int i = 0; i < g_nthreads; i++) {
            SimThread *t = &g_threads[i];
            if (!t->finished && t->wake_us <= t_us && (!next || t->wake_us < next->wake_us)) {
                next = t;
            }
        }
        if (!next) {
            break;
        }
        if (next->wake_us > g_now_us) {
            g_now_us = next->wake_us;
        }
        g_current = next;
        next->wakeups++;
        ctx_enter(next);
        g_current = NULL;
    }
    if (t_us > g_now_us) {
        g_now_us = t_us;
    }
}

void sched_catch_up(uint64_t t_us) {
    if (!g_current && t_us > g_now_us) {
        g_now_us = t_us;
    }
}

int sched_thread_count(void) {
    return g_nthreads;
}

SimThreadStats sched_thread_stats(int i) {
    SimThread *t = &g_threads[i];
    return (SimThreadStats){.name = t->name, .wakeups = t->wakeups, .finished = t->finished};
}
