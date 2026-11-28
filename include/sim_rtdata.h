// SPDX-License-Identifier: GPL-3.0-or-later
// Refloat's live state, obtained exactly like VESC Tool's AppUI does: send the package command
// {101, COMMAND_GET_RTDATA} to Refloat's app-data handler and parse its reply.
#ifndef SIM_RTDATA_H
#define SIM_RTDATA_H

#include <stdbool.h>

#include "fw.h"  // (SimRtData)

bool sim_refloat_rtdata(SimRtData *out);
const char *sim_rtdata_state_name(int state);
const char *sim_rtdata_sat_name(int sat);

#endif
