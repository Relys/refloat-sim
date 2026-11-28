// SPDX-License-Identifier: GPL-3.0-or-later
// LED colors captured from Refloat's led_driver_paint() (see port/led_driver_sim.c).
#ifndef SIM_LEDS_H
#define SIM_LEDS_H

#include <stdbool.h>
#include <stdint.h>

#include "fw.h"  // (SimLeds)

extern SimLeds g_sim_leds;

// The lights alone, run on dt seconds at Refloat's LED rate with the rest of the sim held (a
// menu over the game: the board editor, the Float Shop), as they'd be with the board at rest:
// Refloat's own LED code on a clock of its own (g_sim_led_run_on: how far it's run ahead of
// the sim's), told the board is idle (READY) with nobody on the pads.
void sim_leds_run_on(float dt);
extern double g_sim_led_run_on;

#endif
