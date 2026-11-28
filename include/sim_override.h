// SPDX-License-Identifier: GPL-3.0-or-later
// Force-included (-include sim_override.h) into every Refloat translation unit.
// Redirects the firmware's fixed-address VESC_IF table and package-loader macros
// to the simulator so Refloat's sources compile unmodified on a 64-bit host.
#ifndef SIM_OVERRIDE_H
#define SIM_OVERRIDE_H

// Pull in every libc header Refloat uses *before* renaming time_t: Refloat's
// src/time.h does `typedef uint32_t time_t;`, which clashes with glibc's.
// After this point Refloat's time_t is spelled refloat_time_t; libc's is untouched.
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#define time_t refloat_time_t

#include "vesc_c_if.h"

extern vesc_c_if g_sim_vesc_if;

// data_recorder.c locates its RAM buffer descriptor at a fixed byte offset past
// VESC_IF (valid only for the 32-bit firmware table). The build patches that
// expression to call this instead (see Makefile, PATCHED_SOURCES).
void *sim_data_buffer_info(void);

#undef VESC_IF
#define VESC_IF (&g_sim_vesc_if)

// leds.c alone (the Makefile gives it SIM_LED_CLOCK) tells the time by the lights' own clock:
// the sim's, plus the time they've run on by themselves while the sim was held, a menu over
// the game (port/led_driver_sim.c sim_leds_run_on). The rest of its table is the same.
#ifdef SIM_LED_CLOCK
extern vesc_c_if g_sim_led_vesc_if;
#undef VESC_IF
#define VESC_IF (&g_sim_led_vesc_if)
#endif

// main.c's LED thread (the Makefile gives it SIM_LEDS_HOOK) calls leds_update through the sim,
// which keeps what it's given so the lights can be run on alone (port/led_driver_sim.c)
#ifdef SIM_LEDS_HOOK
#define leds_update sim_leds_update
#endif

// No program header / load address on the host.
#undef HEADER
#define HEADER volatile int prog_ptr;
#undef PROG_ADDR
#define PROG_ADDR 0u

// The package entry point becomes an ordinary function the host calls.
#undef INIT_FUN
#define INIT_FUN bool refloat_init

#endif
