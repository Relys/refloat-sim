// SPDX-License-Identifier: GPL-3.0-or-later
// Shadow copy of Refloat's balance filter, fed the same IMU stream (see port/refloat_probe.c).
// Refloat's balance pitch uses Refloat's sign: negative = nose down.
#ifndef SIM_PROBE_H
#define SIM_PROBE_H

void sim_probe_init(float imu_rate_hz);
void sim_probe_update(float *gyro_rad, float *acc_g, float dt);
float sim_probe_balance_pitch_deg(void);

#endif
