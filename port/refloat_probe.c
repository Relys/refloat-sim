// SPDX-License-Identifier: GPL-3.0-or-later
// Diagnostic probe: runs Refloat's own balance filter (balance_filter.c, linked from upstream)
// on the same IMU samples Refloat receives, so the sim can log what Refloat believes the
// pitch is (its Data struct is private to main.c). Uses Refloat's default filter gains.
#include "balance_filter.h"

#include <math.h>
#include <string.h>

#include "conf/confparser.h"
#include "sim.h"
#include "sim_probe.h"

static BalanceFilterData g_bf;
static bool g_ready;

// Uses Refloat's live config when it's running (so --set changes apply), else the defaults.
void sim_probe_init(float imu_rate_hz) {
    RefloatConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    static uint8_t buf[1024];
    if (!(g_fw.cfg_get && g_fw.cfg_get(buf, false) > 0 &&
          confparser_deserialize_refloatconfig(buf, &cfg))) {
        confparser_set_defaults_refloatconfig(&cfg);
    }
    balance_filter_init(&g_bf);
    balance_filter_configure(&g_bf, &cfg, imu_rate_hz);
    g_ready = true;
}

void sim_probe_update(float *gyro_rad, float *acc_g, float dt) {
    if (g_ready) {
        balance_filter_update(&g_bf, gyro_rad, acc_g, dt);
    }
}

float sim_probe_balance_pitch_deg(void) {
    return g_ready ? balance_filter_get_pitch(&g_bf) * 180.0f / (float) M_PI : 0.0f;
}
