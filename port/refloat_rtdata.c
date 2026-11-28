// SPDX-License-Identifier: GPL-3.0-or-later
// Query Refloat for its realtime data through its real command handler (see sim_rtdata.h).
// Reply layout: refloat/src/main.c :: send_realtime_data().
#include <string.h>

#include "conf/buffer.h"
#include "sim.h"
#include "sim_rtdata.h"

#define PACKAGE_ID 101
#define COMMAND_GET_RTDATA 1

bool sim_refloat_rtdata(SimRtData *o) {
    memset(o, 0, sizeof(*o));
    if (!g_fw.app_data_handler) {
        return false;
    }
    unsigned char cmd[2] = {PACKAGE_ID, COMMAND_GET_RTDATA};
    g_fw.last_app_data_len = 0;
    g_fw.app_internal = true;       // our own query: don't forward the reply to VESC Tool
    g_fw.app_data_handler(cmd, 2);  // Refloat replies synchronously via send_app_data
    g_fw.app_internal = false;
    const uint8_t *b = g_fw.last_app_data;
    if (g_fw.last_app_data_len < 2 || b[0] != PACKAGE_ID || b[1] != COMMAND_GET_RTDATA) {
        return false;
    }
    int32_t i = 2;
    o->balance_current = buffer_get_float32_auto(b, &i);
    o->balance_pitch = buffer_get_float32_auto(b, &i);
    o->roll = buffer_get_float32_auto(b, &i);
    uint8_t s = b[i++];
    o->state = s & 0xF;
    o->sat = s >> 4;
    s = b[i++];
    o->switch_state = s & 0x7;
    o->beep_reason = s >> 4;
    o->adc1 = buffer_get_float32_auto(b, &i);
    o->adc2 = buffer_get_float32_auto(b, &i);
    o->setpoint = buffer_get_float32_auto(b, &i);
    o->atr = buffer_get_float32_auto(b, &i);
    o->brake_tilt = buffer_get_float32_auto(b, &i);
    o->torque_tilt = buffer_get_float32_auto(b, &i);
    o->turn_tilt = buffer_get_float32_auto(b, &i);
    o->remote = buffer_get_float32_auto(b, &i);
    o->pitch = buffer_get_float32_auto(b, &i);
    o->filt_current = buffer_get_float32_auto(b, &i);
    o->accel_diff = buffer_get_float32_auto(b, &i);
    o->booster = buffer_get_float32_auto(b, &i);
    o->dir_current = buffer_get_float32_auto(b, &i);
    o->valid = true;
    return true;
}

// refloat/src/state.c :: state_compat() / sat_compat() codes
const char *sim_rtdata_state_name(int s) {
    switch (s) {
    case 0: return "STARTUP";
    case 1: return "RUNNING";
    case 2: return "RUNNING_TILTBACK";
    case 3: return "RUNNING_WHEELSLIP";
    case 4: return "RUNNING_UPSIDEDOWN";
    case 5: return "RUNNING_FLYWHEEL";
    case 6: return "STOP_ANGLE_PITCH";
    case 7: return "STOP_ANGLE_ROLL";
    case 8: return "STOP_HALF_SWITCH";
    case 9: return "STOP_FULL_SWITCH";
    case 11: return "READY";
    case 12: return "STOP_REVERSE";
    case 13: return "STOP_QUICKSTOP";
    case 14: return "CHARGING";
    case 15: return "DISABLED";
    }
    return "?";
}

const char *sim_rtdata_sat_name(int s) {
    switch (s) {
    case 0: return "CENTERING";
    case 1: return "REVERSESTOP";
    case 2: return "NONE";
    case 3: return "PUSHBACK_DUTY";
    case 4: return "PUSHBACK_HV";
    case 5: return "PUSHBACK_LV";
    case 6: return "PUSHBACK_TEMP";
    case 7: return "PUSHBACK_SPEED";
    case 8: return "PUSHBACK_ERROR";
    }
    return "?";
}
