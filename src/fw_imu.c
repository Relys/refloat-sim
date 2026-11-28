// SPDX-License-Identifier: GPL-3.0-or-later
// The firmware's half of the IMU: what bldc's imu/imu.c does with a sample from the sensor chip
// before Refloat sees it (fake_imu.c is the chip: the board's motion, noise, bias).
//
// Pipeline (mirrors bldc imu/imu.c :: imu_read_callback):
//   raw sample -> user rotation (rot_roll/pitch/yaw, ZYX) -> offset subtraction -> optional
//   biquads -> gravity seeding + 200 ms high-gain window -> bldc AHRS (Mahony/Madgwick, ahrs.c)
//   -> Refloat's read callback (accel [g], gyro [rad/s])
#include <math.h>
#include <string.h>

#include "ahrs.h"
#include "digital_filter.h"
#include "fw.h"
#include "sched.h"
#include "sim.h"
#include "sim_probe.h"

#define DEG2RAD(x) ((x) * (float) M_PI / 180.0f)
#define SQ(x) ((x) * (x))

static FakeImuConfig g_cfg;
static ATTITUDE_INFO m_att;
static Biquad acc_bq[3], gyro_bq[3];
static bool m_att_seeded, imu_ready;
static bool m_teleported;  // the sim moved the board in an instant (fake_imu_teleported)
static uint64_t init_time_us;

static void configure_filters(void) {
    float rate = (float) g_sim.imu_sample_rate_hz;
    for (int i = 0; i < 3; i++) {
        if (g_cfg.accel_lowpass_hz[i] > 0) {
            biquad_config(&acc_bq[i], BQ_LOWPASS, g_cfg.accel_lowpass_hz[i] / rate);
        }
        if (g_cfg.gyro_lowpass_hz > 0) {
            biquad_config(&gyro_bq[i], BQ_LOWPASS, g_cfg.gyro_lowpass_hz / rate);
        }
        biquad_reset(&acc_bq[i]);
        biquad_reset(&gyro_bq[i]);
    }
}

void fw_imu_setup(const FakeImuConfig *cfg) {
    g_cfg = *cfg;
    ahrs_init_attitude_info(&m_att);
    // bldc imu_init: high-gain parameters until imu_ready
    ahrs_update_all_parameters(&m_att, 1.0f, 10.0f, 0.0f, 2.0f);
    m_att_seeded = false;
    imu_ready = false;
    m_teleported = false;
    init_time_us = sched_now_us();
    configure_filters();
    g_sim.imu_startup_done = false;
    sim_probe_init((float) g_sim.imu_sample_rate_hz);
}

// The board was moved or turned in an instant (picked up, set down somewhere, the level started
// over: fake_imu_teleported): no real board does that, and with no rotation on the
// gyro the attitude filter keeps the tilt it had, which the accelerometer pulls round only
// slowly, and hardly at all from upside down. Refloat's roll (imu_get_roll) would read the old
// tilt on an upright board. Do what the firmware does at power-on instead (bldc imu.c: seeding
// from gravity, ahrs_update_initial_orientation): roll and pitch from where gravity is now, the
// yaw kept (nothing turned, as far as Refloat's yaw goes). Refloat itself is untouched.
static void reseed_attitude(const float up[3]) {
    float rpy[3];
    ahrs_get_roll_pitch_yaw(rpy, &m_att);
    float roll = atan2f(-up[1], up[2]);
    float sr = sinf(roll), cr = cosf(roll);
    float pitch = atanf(-up[0] / (-up[1] * sr + up[2] * cr));
    // (the quaternion as ahrs_update_initial_orientation builds it, with the yaw we had)
    float c1 = cosf(-roll * 0.5f), s1 = sinf(-roll * 0.5f);
    float c2 = cosf(pitch * 0.5f), s2 = sinf(pitch * 0.5f);
    float c3 = cosf(-rpy[2] * 0.5f), s3 = sinf(-rpy[2] * 0.5f);
    m_att.q0 = c1 * c2 * c3 + s1 * s2 * s3;
    m_att.q1 = s1 * c2 * c3 - c1 * s2 * s3;
    m_att.q2 = c1 * s2 * c3 + s1 * c2 * s3;
    m_att.q3 = c1 * c2 * s3 - s1 * s2 * c3;
    for (int i = 0; i < 3; i++) {
        if (g_cfg.accel_lowpass_hz[i] > 0) biquad_seed(&acc_bq[i], up[i]);
    }
    g_sim.imu_reseeds++;
}

void fw_imu_process(const FwImuIn *in) {
    const float *accel = in->acc, *gyro = in->gyro;
    float mag[3] = {0, 0, 0};
    const float dt = in->dt;
    if (in->teleported) m_teleported = true;

    // ---- from here on: bldc imu/imu.c :: imu_read_callback ----
    uint64_t now = sched_now_us();
    uint64_t window_us = m_att_seeded ? 200000 : 1000000;
    if (!imu_ready && now - init_time_us > window_us) {
        ahrs_update_all_parameters(&m_att, g_sim.imu_accel_confidence_decay, g_sim.imu_mahony_kp,
                                   g_sim.imu_mahony_ki, g_cfg.madgwick_beta);
        imu_ready = true;
    }
    if (imu_ready) {
        // VESC_IF->set_cfg_float can change these at runtime (Refloat does at boot)
        ahrs_update_all_parameters(&m_att, g_sim.imu_accel_confidence_decay, g_sim.imu_mahony_kp,
                                   g_sim.imu_mahony_ki, g_cfg.madgwick_beta);
    }

    float s1 = sinf(DEG2RAD(g_cfg.rot_yaw)), c1 = cosf(DEG2RAD(g_cfg.rot_yaw));
    float s2 = sinf(DEG2RAD(g_cfg.rot_pitch)), c2 = cosf(DEG2RAD(g_cfg.rot_pitch));
    float s3 = sinf(DEG2RAD(g_cfg.rot_roll)), c3 = cosf(DEG2RAD(g_cfg.rot_roll));
    float m11 = c1 * c2, m12 = c1 * s2 * s3 - c3 * s1, m13 = s1 * s3 + c1 * c3 * s2;
    float m21 = c2 * s1, m22 = c1 * c3 + s1 * s2 * s3, m23 = c3 * s1 * s2 - c1 * s3;
    float m31 = -s2, m32 = c2 * s3, m33 = c2 * c3;

    float m_accel[3], m_gyro[3];
    m_accel[0] = accel[0] * m11 + accel[1] * m12 + accel[2] * m13;
    m_accel[1] = accel[0] * m21 + accel[1] * m22 + accel[2] * m23;
    m_accel[2] = accel[0] * m31 + accel[1] * m32 + accel[2] * m33;
    m_gyro[0] = gyro[0] * m11 + gyro[1] * m12 + gyro[2] * m13;
    m_gyro[1] = gyro[0] * m21 + gyro[1] * m22 + gyro[2] * m23;
    m_gyro[2] = gyro[0] * m31 + gyro[1] * m32 + gyro[2] * m33;

    for (int i = 0; i < 3; i++) {
        m_accel[i] -= g_cfg.accel_offsets[i];
        m_gyro[i] -= g_cfg.gyro_offsets[i];
    }

    // (the sim's own, not bldc's: the board moved or turned in an instant, reseed_attitude above:
    // where gravity is in the sensor's frame now, the user rotation applied)
    if (m_teleported && m_att_seeded) {
        const float *ga = in->still;
        float up[3] = {ga[0] * m11 + ga[1] * m12 + ga[2] * m13, ga[0] * m21 + ga[1] * m22 + ga[2] * m23,
                       ga[0] * m31 + ga[1] * m32 + ga[2] * m33};
        // (only where the filter's tilt is off: the direction it has gravity in, as the Mahony
        // update works it out, more than 5 degrees from where it is. Set down the way it was, the
        // filter is left exactly as it was)
        float vx = 2.0f * (m_att.q1 * m_att.q3 - m_att.q0 * m_att.q2);
        float vy = 2.0f * (m_att.q0 * m_att.q1 + m_att.q2 * m_att.q3);
        float vz = m_att.q0 * m_att.q0 - m_att.q1 * m_att.q1 - m_att.q2 * m_att.q2 + m_att.q3 * m_att.q3;
        float n = sqrtf(SQ(up[0]) + SQ(up[1]) + SQ(up[2])) * sqrtf(SQ(vx) + SQ(vy) + SQ(vz));
        if (n > 0.0f && (up[0] * vx + up[1] * vy + up[2] * vz) / n < cosf(DEG2RAD(5.0f))) reseed_attitude(up);
        m_teleported = false;
    }

    if (!m_att_seeded && !imu_ready) {
        float mag_sq = SQ(m_accel[0]) + SQ(m_accel[1]) + SQ(m_accel[2]);
        if (mag_sq > SQ(0.7f) && mag_sq < SQ(1.3f)) {
            for (int i = 0; i < 3; i++) {
                biquad_seed(&acc_bq[i], m_accel[i]);
            }
            ahrs_update_initial_orientation(m_accel, mag, &m_att);
            m_att_seeded = true;
            init_time_us = now;
        }
    }

    for (int i = 0; i < 3; i++) {
        if (g_cfg.accel_lowpass_hz[i] > 0) {
            m_accel[i] = biquad_process(&acc_bq[i], m_accel[i]);
        }
        if (g_cfg.gyro_lowpass_hz > 0) {
            m_gyro[i] = biquad_process(&gyro_bq[i], m_gyro[i]);
        }
    }

    float gyro_rad[3] = {DEG2RAD(m_gyro[0]), DEG2RAD(m_gyro[1]), DEG2RAD(m_gyro[2])};
    if (g_cfg.mode == SIM_AHRS_MADGWICK) {
        ahrs_update_madgwick_imu(gyro_rad, m_accel, dt, &m_att);
    } else {
        ahrs_update_mahony_imu(gyro_rad, m_accel, dt, &m_att);
    }

    // Publish what VESC_IF->imu_get_* return
    memcpy(g_sim.acc, m_accel, sizeof(m_accel));
    memcpy(g_sim.gyro, m_gyro, sizeof(m_gyro));
    ahrs_get_roll_pitch_yaw(g_sim.rpy, &m_att);
    g_sim.q[0] = m_att.q0;
    g_sim.q[1] = m_att.q1;
    g_sim.q[2] = m_att.q2;
    g_sim.q[3] = m_att.q3;
    g_sim.imu_startup_done = imu_ready;

    {
        float pa[3] = {m_accel[0], m_accel[1], m_accel[2]};
        float pg[3] = {gyro_rad[0], gyro_rad[1], gyro_rad[2]};
        sim_probe_update(pg, pa, dt);
    }

    if (g_fw.imu_cb) {
        float cb_acc[3] = {m_accel[0], m_accel[1], m_accel[2]};
        g_fw.imu_cb(cb_acc, gyro_rad, mag, dt);
    }
}
