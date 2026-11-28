// SPDX-License-Identifier: GPL-3.0-or-later
// The motor controller (bldc's FOC and limits, as Refloat sees them through VESC_IF) and the motor
// and battery it drives: on the firmware's side of the boundary (fw.h), like the VESC itself. Its
// configuration and state are in the register block (sim.h: mc_conf, mc), which the game reads
// (motor.c) and the firmware works on here.
#include <math.h>
#include <string.h>

#include "sched.h"
#include "sim.h"

#define SQRT3 1.7320508f
#define SIGN(x) ((x) < 0 ? -1.0f : 1.0f)

#define C (g_sim.mc_conf)
#define S (g_sim.mc)
static uint64_t g_last_timeout_resets;
static uint64_t g_last_timeout_reset_us;
static uint64_t g_fw_hold_until_us;

// ---------------------------------------------------------------- helpers (as in bldc utils_math)

static float map(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
static float min_abs(float a, float b) {
    return fabsf(a) < fabsf(b) ? a : b;
}
static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
// bldc filters run every FOC cycle; convert a per-cycle EMA constant to one step of dt.
static float alpha_for(float per_cycle, float dt) {
    float n = C.foc_loop_hz * dt;
    return 1.0f - powf(1.0f - per_cycle, n);
}

// Li-ion cell open-circuit voltage vs SoC (generic 18650/21700 high-drain cell)
static float cell_ocv(float soc) {
    static const float v[] = {3.00f, 3.30f, 3.45f, 3.55f, 3.62f, 3.68f,
                              3.75f, 3.83f, 3.92f, 4.00f, 4.08f, 4.18f};
    // knots at soc = 0, .05, .1, .2, ..., 1.0
    static const float s[] = {0.0f, 0.05f, 0.1f, 0.2f, 0.3f, 0.4f,
                              0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f};
    soc = clampf(soc, 0.0f, 1.0f);
    for (int i = 1; i < 12; i++) {
        if (soc <= s[i]) {
            return map(soc, s[i - 1], s[i], v[i - 1], v[i]);
        }
    }
    return v[11];
}

// ---------------------------------------------------------------- config

// Defaults follow a common VESC one-wheeled board build: HyperCore motor on a 20S2P pack, configured per
// the pev.dev "VESCTool Configuration Guide" (Drumbeater82, Jan 2025) where it gives values.
void mcm_default_config(McConf *c) {
    memset(c, 0, sizeof(*c));
    // HyperCore: R 80-104 mOhm, L 190-228 uH, flux 26.5-29 mWb, 30 poles, 280 mm wheel
    c->poles = 30;
    c->flux_linkage = 0.0278f;
    c->motor_r = 0.092f;
    c->motor_l = 210e-6f;
    c->current_tau_s = 0.001f;    // current KP 0.198 / L ~ 940 rad/s bandwidth
    c->wheel_diameter_m = 0.28f;
    c->gear_ratio = 1.0f;

    // Current: HyperCore 120 / -100 A, abs max 180 A; 20S2P battery 45 / -25 A
    c->l_current_max = 120.0f;
    c->l_current_min = -100.0f;
    c->l_in_current_max = 45.0f;
    c->l_in_current_min = -25.0f;
    c->l_abs_current_max = 180.0f;
    c->l_max_duty = 0.95f;
    c->l_duty_start = 1.0f;
    c->l_max_erpm = 100000.0f;
    c->l_min_erpm = -100000.0f;
    c->l_erpm_start = 0.8f;
    // 20S2P cutoff start 54 V / end 50 V (guide's chosen values)
    c->l_battery_cut_start = 54.0f;
    c->l_battery_cut_end = 50.0f;
    c->l_battery_regen_cut_start = 20 * 4.25f;
    c->l_battery_regen_cut_end = 20 * 4.3f;
    c->l_min_vin = 45.0f;
    c->l_max_vin = 94.0f;
    c->l_watt_max = 1.5e6f;
    c->l_watt_min = -1.5e6f;
    // MOSFET 75/85 C, motor 80/95 C, acceleration temperature decrease 0 %
    c->l_temp_fet_start = 75.0f;
    c->l_temp_fet_end = 85.0f;
    c->l_temp_motor_start = 80.0f;
    c->l_temp_motor_end = 95.0f;
    c->l_temp_accel_dec = 0.0f;
    c->cc_min_current = 0.05f;
    c->foc_current_filter_const = 0.1f;
    c->foc_loop_hz = 30000.0f;  // ~ZVF 25-35 kHz
    c->app_timeout_s = 1.0f;

    // Field weakening: 30 A from 50 % duty, 1000 ms ramp, Q axis 2 %, bldc default backoff
    c->foc_fw_current_max = 30.0f;
    c->foc_fw_duty_start = 0.5f;
    c->foc_fw_ramp_time = 1.0f;
    c->foc_fw_q_current_factor = 0.02f;
    c->foc_fw_backoff = 2.0f;

    // 20S2P P28A: 5.6 Ah
    c->cells_series = 20;
    c->cells_parallel = 2;
    c->cell_capacity_ah = 2.8f;
    c->cell_r_ohm = 0.016f;
    c->initial_soc = 0.85f;

    c->ambient_c = 25.0f;
    c->motor_heat_cap_j_per_c = 2500.0f;  // ~5 kg of copper/steel
    c->motor_r_th_c_per_w = 0.35f;
    c->fet_heat_cap_j_per_c = 60.0f;
    c->fet_r_th_c_per_w = 0.6f;
    c->fet_loss_ohm = 0.004f;
}

static void publish_limits_to_refloat(void) {
    g_sim.l_current_max = C.l_current_max;
    g_sim.l_current_min = C.l_current_min;
    g_sim.l_in_current_max = C.l_in_current_max;
    g_sim.l_in_current_min = C.l_in_current_min;
    g_sim.l_max_duty = C.l_max_duty;
    g_sim.l_temp_fet_start = C.l_temp_fet_start;
    g_sim.l_temp_motor_start = C.l_temp_motor_start;
    g_sim.foc_motor_flux_linkage = C.flux_linkage;
    g_sim.si_motor_poles = C.poles;
    g_sim.si_battery_cells = C.cells_series;
}

void mcm_init(void) {
    memset(&S, 0, sizeof(S));
    S.soc = C.initial_soc;
    S.v_ocv = cell_ocv(S.soc) * C.cells_series;
    S.v_bus = S.v_ocv;
    S.temp_motor = S.temp_fet = C.ambient_c;
    S.released = true;
    g_last_timeout_resets = g_sim.timeout_resets;
    g_last_timeout_reset_us = sched_now_us();
    g_fw_hold_until_us = 0;
    publish_limits_to_refloat();
    g_sim.v_in = S.v_bus;
    g_sim.battery_level = S.soc;
    g_sim.temp_fet = S.temp_fet;
    g_sim.temp_motor = S.temp_motor;
}

void mcm_conf_changed(void) {
    publish_limits_to_refloat();
}

// ---------------------------------------------------------------- bldc limits

// Port of mc_interface.c :: update_override_limits() (single motor, no BMS).
static void update_override_limits(float rpm_now, float v_in) {
    const float l_current_max_tmp = C.l_current_max;
    const float l_current_min_tmp = C.l_current_min;
    const float duty_now_abs = fabsf(S.duty);

    // Temperature MOSFET
    float lo_min_mos = l_current_min_tmp, lo_max_mos = l_current_max_tmp;
    if (S.temp_fet < C.l_temp_fet_start + 0.1f) {
        // keep
    } else if (S.temp_fet > C.l_temp_fet_end - 0.1f) {
        lo_min_mos = lo_max_mos = 0.0f;
    } else {
        float maxc = fmaxf(fabsf(l_current_max_tmp), fabsf(l_current_min_tmp));
        maxc = map(S.temp_fet, C.l_temp_fet_start, C.l_temp_fet_end, maxc, 0.0f);
        if (fabsf(l_current_min_tmp) > maxc) lo_min_mos = SIGN(l_current_min_tmp) * maxc;
        if (fabsf(l_current_max_tmp) > maxc) lo_max_mos = SIGN(l_current_max_tmp) * maxc;
    }

    // Temperature MOTOR
    float lo_min_mot = l_current_min_tmp, lo_max_mot = l_current_max_tmp;
    if (S.temp_motor < C.l_temp_motor_start + 0.1f) {
        // keep
    } else if (S.temp_motor > C.l_temp_motor_end - 0.1f) {
        lo_min_mot = lo_max_mot = 0.0f;
    } else {
        float maxc = fmaxf(fabsf(l_current_max_tmp), fabsf(l_current_min_tmp));
        maxc = map(S.temp_motor, C.l_temp_motor_start, C.l_temp_motor_end, maxc, 0.0f);
        if (fabsf(l_current_min_tmp) > maxc) lo_min_mot = SIGN(l_current_min_tmp) * maxc;
        if (fabsf(l_current_max_tmp) > maxc) lo_max_mot = SIGN(l_current_max_tmp) * maxc;
    }

    // Decreased temperatures during acceleration
    const float fet_acc_start = map(C.l_temp_accel_dec, 0, 1, C.l_temp_fet_start, 25);
    const float fet_acc_end = map(C.l_temp_accel_dec, 0, 1, C.l_temp_fet_end, 25);
    const float mot_acc_start = map(C.l_temp_accel_dec, 0, 1, C.l_temp_motor_start, 25);
    const float mot_acc_end = map(C.l_temp_accel_dec, 0, 1, C.l_temp_motor_end, 25);
    float lo_fet_temp_accel, lo_motor_temp_accel;
    if (S.temp_fet < fet_acc_start + 0.1f) lo_fet_temp_accel = l_current_max_tmp;
    else if (S.temp_fet > fet_acc_end - 0.1f) lo_fet_temp_accel = 0;
    else lo_fet_temp_accel = map(S.temp_fet, fet_acc_start, fet_acc_end, l_current_max_tmp, 0);
    if (S.temp_motor < mot_acc_start + 0.1f) lo_motor_temp_accel = l_current_max_tmp;
    else if (S.temp_motor > mot_acc_end - 0.1f) lo_motor_temp_accel = 0;
    else lo_motor_temp_accel = map(S.temp_motor, mot_acc_start, mot_acc_end, l_current_max_tmp, 0);

    // RPM max / min
    float lo_max_rpm, lo_min_rpm;
    const float pos_start = C.l_max_erpm * C.l_erpm_start, pos_end = C.l_max_erpm;
    if (rpm_now < pos_start + 0.1f) lo_max_rpm = l_current_max_tmp;
    else if (rpm_now > pos_end - 0.1f) lo_max_rpm = 0;
    else lo_max_rpm = map(rpm_now, pos_start, pos_end, l_current_max_tmp, 0);
    const float neg_start = C.l_min_erpm * C.l_erpm_start, neg_end = C.l_min_erpm;
    if (rpm_now > neg_start - 0.1f) lo_min_rpm = l_current_max_tmp;
    else if (rpm_now < neg_end + 0.1f) lo_min_rpm = 0;
    else lo_min_rpm = map(rpm_now, neg_start, neg_end, l_current_max_tmp, 0);

    // Duty max
    float lo_max_duty;
    if (duty_now_abs < C.l_duty_start * C.l_max_duty || C.l_duty_start > 0.99f) {
        lo_max_duty = l_current_max_tmp;
    } else {
        lo_max_duty = map(duty_now_abs, C.l_duty_start * C.l_max_duty, C.l_max_duty,
                          l_current_max_tmp, C.cc_min_current * 5.0f);
    }

    // Battery cutoff / regen cutoff
    float lo_in_max_batt, lo_in_min_batt;
    if (v_in > C.l_battery_cut_start - 0.1f) lo_in_max_batt = C.l_in_current_max;
    else if (v_in < C.l_battery_cut_end + 0.1f) lo_in_max_batt = 0;
    else lo_in_max_batt = map(v_in, C.l_battery_cut_start, C.l_battery_cut_end, C.l_in_current_max, 0);
    if (v_in < C.l_battery_regen_cut_start + 0.1f) lo_in_min_batt = C.l_in_current_min;
    else if (v_in > C.l_battery_regen_cut_end - 0.1f) lo_in_min_batt = 0;
    else lo_in_min_batt = map(v_in, C.l_battery_regen_cut_start, C.l_battery_regen_cut_end,
                              C.l_in_current_min, 0);

    // Wattage
    float lo_in_max = min_abs(C.l_watt_max / v_in, lo_in_max_batt);
    float lo_in_min = min_abs(C.l_watt_min / v_in, lo_in_min_batt);
    S.lo_in_current_max = min_abs(C.l_in_current_max, lo_in_max);
    S.lo_in_current_min = min_abs(C.l_in_current_min, lo_in_min);

    float lo_max = min_abs(lo_max_mos, lo_max_mot);
    float lo_min = min_abs(lo_min_mos, lo_min_mot);
    lo_max = min_abs(lo_max, lo_max_rpm);
    lo_max = min_abs(lo_max, lo_min_rpm);
    lo_max = min_abs(lo_max, lo_fet_temp_accel);
    lo_max = min_abs(lo_max, lo_motor_temp_accel);
    lo_max = min_abs(lo_max, lo_max_duty);
    if (lo_max < C.cc_min_current) lo_max = C.cc_min_current;
    if (lo_min > -C.cc_min_current) lo_min = -C.cc_min_current;
    S.lo_current_max = lo_max;
    S.lo_current_min = lo_min;
}

// ---------------------------------------------------------------- dq voltage limit

static void dq_voltages(float we, float iq, float id, float *vd, float *vq) {
    *vd = C.motor_r * id - we * C.motor_l * iq;
    *vq = C.motor_r * iq + we * (C.flux_linkage + C.motor_l * id);
}

// With S.iq (commanded, after the lag) and S.id, find the iq the inverter can actually push:
// |v(iq)|^2 is quadratic in iq, so the feasible iq range is between its two roots at v_max.
// If no iq is feasible with this id, field weakening is dropped (backoff) and the vector is
// clamped to v_max at the iq that needs the least voltage.
static void solve_voltage_limit(float we, float v_max) {
    float vd, vq;
    dq_voltages(we, S.iq, S.id, &vd, &vq);
    if (vd * vd + vq * vq <= v_max * v_max) {
        S.vd = vd;
        S.vq = vq;
        return;
    }
    S.voltage_saturated = true;
    for (int pass = 0; pass < 2; pass++) {
        const float a1 = C.motor_r * S.id, b1 = -we * C.motor_l;
        const float a2 = we * (C.flux_linkage + C.motor_l * S.id), b2 = C.motor_r;
        const float A = b1 * b1 + b2 * b2;
        const float B = 2.0f * (a1 * b1 + a2 * b2);
        const float Cc = a1 * a1 + a2 * a2 - v_max * v_max;
        const float disc = B * B - 4.0f * A * Cc;
        if (disc >= 0.0f) {
            const float r1 = (-B - sqrtf(disc)) / (2.0f * A);
            const float r2 = (-B + sqrtf(disc)) / (2.0f * A);
            S.iq = clampf(S.iq, r1, r2);
            dq_voltages(we, S.iq, S.id, &S.vd, &S.vq);
            return;
        }
        if (pass == 0) {
            S.id = 0.0f;  // field weakening can't be sustained here
            S.fw_set = 0.0f;
        } else {
            S.iq = -B / (2.0f * A);  // least-voltage point, then clamp the vector
            dq_voltages(we, S.iq, S.id, &S.vd, &S.vq);
            float mag = sqrtf(S.vd * S.vd + S.vq * S.vq);
            S.vd *= v_max / mag;
            S.vq *= v_max / mag;
        }
    }
}

// ---------------------------------------------------------------- step

float mcm_step(float wheel_omega, float dt) {
    const float pp = C.poles / 2.0f;
    const float we = wheel_omega * C.gear_ratio * pp;  // electrical rad/s
    const float bemf = we * C.flux_linkage;
    const uint64_t now = sched_now_us();

    S.erpm_true = we * 60.0f / (2.0f * (float) M_PI);
    S.erpm_pll += (S.erpm_true - S.erpm_pll) * (1.0f - expf(-dt / 0.002f));

    // Battery terminal voltage with sag from the previous step's bus current
    const float r_pack = C.cell_r_ohm * C.cells_series / C.cells_parallel;
    S.v_ocv = cell_ocv(S.soc) * C.cells_series;
    S.v_bus = S.v_ocv - S.i_bus * r_pack;
    if (S.v_bus < 1.0f) {
        S.v_bus = 1.0f;
    }
    const float v_max = S.v_bus / SQRT3 * C.l_max_duty;

    update_override_limits(S.erpm_pll, S.v_bus);

    // Voltage faults (bldc stops the motor; Refloat raises an alert)
    if (S.v_bus < C.l_min_vin) {
        g_sim.fault = FAULT_CODE_UNDER_VOLTAGE;
    } else if (S.v_bus > C.l_max_vin) {
        g_sim.fault = FAULT_CODE_OVER_VOLTAGE;
    }

    // App timeout: Refloat must keep calling timeout_reset()
    if (g_sim.timeout_resets != g_last_timeout_resets) {
        g_last_timeout_resets = g_sim.timeout_resets;
        g_last_timeout_reset_us = now;
    }
    bool timed_out = (now - g_last_timeout_reset_us) > (uint64_t) (C.app_timeout_s * 1e6f);

    // ---- command -> iq target
    bool active = false;
    float iq_target = 0.0f;
    switch (g_sim.cmd_mode) {
    case SIM_CMD_CURRENT:
        if (fabsf(g_sim.cmd_value) >= C.cc_min_current) {
            active = true;
            iq_target = g_sim.cmd_value;
        } else {
            // set_current(~0): modulation stays on until the off-delay (armed by
            // set_current_off_delay, not re-armed by repeated set_current(0)) runs out
            active = (now - g_sim.cmd_off_delay_set_us) < (uint64_t) (g_sim.cmd_off_delay_s * 1e6f);
            iq_target = 0.0f;
        }
        break;
    case SIM_CMD_BRAKE_CURRENT: {
        active = true;
        // oppose rotation; fade in over the last ~100 ERPM so it doesn't chatter at standstill
        float fade = clampf(fabsf(S.erpm_pll) / 100.0f, 0.0f, 1.0f);
        iq_target = -SIGN(S.erpm_pll) * fabsf(g_sim.cmd_value) * fade;
        break;
    }
    case SIM_CMD_DUTY: {
        active = true;
        float vq_t = clampf(g_sim.cmd_value, -C.l_max_duty, C.l_max_duty) * S.v_bus / SQRT3;
        iq_target = (vq_t - bemf) / C.motor_r;
        break;
    }
    case SIM_CMD_NONE:
    default:
        active = false;
        break;
    }
    // bldc keeps modulation on for 1 s after field weakening was active (m_current_off_delay)
    if (!active && g_sim.cmd_mode == SIM_CMD_CURRENT && now < g_fw_hold_until_us) {
        active = true;
    }
    if (timed_out || g_sim.fault != FAULT_CODE_NONE) {
        active = false;
    }

    // ---- field weakening feeds a little braking q-current (foc_fw_q_current_factor)
    if (active) {
        iq_target -= SIGN(S.mod_q_filter) * S.fw_set * C.foc_fw_q_current_factor;
    }

    // ---- limits (as in mcpwm_foc current loop)
    if (S.mod_q_filter > 0.001f) {
        iq_target = clampf(iq_target, S.lo_in_current_min / S.mod_q_filter,
                           S.lo_in_current_max / S.mod_q_filter);
    } else if (S.mod_q_filter < -0.001f) {
        iq_target = clampf(iq_target, S.lo_in_current_max / S.mod_q_filter,
                           S.lo_in_current_min / S.mod_q_filter);
    }
    if (we >= 0.0f) {
        iq_target = clampf(iq_target, S.lo_current_min, S.lo_current_max);
    } else {
        iq_target = clampf(iq_target, -S.lo_current_max, -S.lo_current_min);
    }
    S.iq_set = iq_target;

    // ---- current loop + voltage saturation (dq steady state)
    S.voltage_saturated = false;
    if (!active) {
        S.released = true;
        S.iq = 0.0f;
        S.id = 0.0f;
        S.fw_set = 0.0f;
        S.vq = bemf;  // terminals float at back-EMF; duty readout follows speed
        S.vd = 0.0f;
    } else {
        S.released = false;
        S.iq += (iq_target - S.iq) * (1.0f - expf(-dt / C.current_tau_s));
        S.id = -S.fw_set;
        solve_voltage_limit(we, v_max);
    }
    if (sqrtf(S.iq * S.iq + S.id * S.id) > C.l_abs_current_max) {
        g_sim.fault = FAULT_CODE_ABS_OVER_CURRENT;
    }

    S.mod_q = S.vq * 1.5f / S.v_bus;
    const float mod_d = S.vd * 1.5f / S.v_bus;
    S.mod_q_filter += (S.mod_q - S.mod_q_filter) * alpha_for(0.2f, dt);
    S.duty = SIGN(S.vq) * sqrtf(mod_d * mod_d + S.mod_q * S.mod_q) * 2.0f / SQRT3;
    if (S.released) {
        S.mod_q_filter = 0.0f;  // no modulation applied
    }
    S.duty_abs_filter += (fabsf(S.duty) - S.duty_abs_filter) * (1.0f - expf(-dt / 0.01f));

    // ---- field weakening setpoint for the next step (bldc foc_run_fw)
    if (active && C.foc_fw_current_max > fmaxf(C.cc_min_current, 0.001f)) {
        float fw_now = 0.0f;
        if (C.foc_fw_duty_start < 0.99f && S.duty_abs_filter > C.foc_fw_duty_start * C.l_max_duty) {
            float i_fw_max = C.foc_fw_current_max;
            if (C.foc_fw_backoff > 0.001f) {
                float e = SIGN(we) * (S.iq - S.iq_set) / i_fw_max * C.foc_fw_backoff;
                i_fw_max *= 1.0f - clampf(e, 0.0f, 1.0f);
            }
            fw_now = map(S.duty_abs_filter, C.foc_fw_duty_start * C.l_max_duty, C.l_max_duty, 0.0f,
                         i_fw_max);
            fw_now = clampf(fw_now, 0.0f, i_fw_max);
            g_fw_hold_until_us = now + 1000000;
        }
        if (C.foc_fw_ramp_time < dt) {
            S.fw_set = fw_now;
        } else {
            float step = dt / C.foc_fw_ramp_time * C.foc_fw_current_max;
            S.fw_set += clampf(fw_now - S.fw_set, -step, step);
        }
    }

    // Bus current: electrical power in = 1.5*(vd*id + vq*iq) (+ inverter losses)
    const float i2 = S.iq * S.iq + S.id * S.id;
    float p_fet = 1.5f * C.fet_loss_ohm * i2;
    S.i_bus = S.released ? 0.0f : (1.5f * (S.vd * S.id + S.vq * S.iq) + p_fet) / S.v_bus;

    // ---- telemetry filters
    float a = alpha_for(C.foc_current_filter_const, dt);
    S.iq_filter += (S.iq - S.iq_filter) * a;
    S.i_abs_filter += (sqrtf(i2) - S.i_abs_filter) * a;
    S.i_bus_filter += (S.i_bus - S.i_bus_filter) * a;

    // ---- torque on the wheel
    S.torque_nm = 1.5f * pp * C.flux_linkage * S.iq * C.gear_ratio;

    // ---- energy, battery, thermal, odometry
    const float cap = C.cell_capacity_ah * C.cells_parallel;
    S.soc -= S.i_bus * dt / 3600.0f / cap;
    S.soc = clampf(S.soc, 0.0f, 1.0f);
    if (S.i_bus >= 0) {
        S.ah += S.i_bus * dt / 3600.0f;
        S.wh += S.i_bus * S.v_bus * dt / 3600.0f;
    } else {
        S.ah_charged += -S.i_bus * dt / 3600.0f;
        S.wh_charged += -S.i_bus * S.v_bus * dt / 3600.0f;
    }
    float p_cu = 1.5f * C.motor_r * i2;
    S.temp_motor += (p_cu - (S.temp_motor - C.ambient_c) / C.motor_r_th_c_per_w) /
                    C.motor_heat_cap_j_per_c * dt;
    S.temp_fet += (p_fet - (S.temp_fet - C.ambient_c) / C.fet_r_th_c_per_w) /
                  C.fet_heat_cap_j_per_c * dt;
    float dist = wheel_omega * C.wheel_diameter_m * 0.5f * dt;
    S.distance += dist;
    S.distance_abs += fabsf(dist);

    // ---- publish to Refloat (VESC_IF getters)
    g_sim.erpm = S.erpm_pll;
    g_sim.speed_mps = S.erpm_pll / pp / 60.0f * C.wheel_diameter_m * (float) M_PI / C.gear_ratio;
    g_sim.distance_m = S.distance;
    g_sim.distance_abs_m = S.distance_abs;
    g_sim.duty_now = S.duty;
    g_sim.i_motor_filtered = SIGN(S.vq * S.iq_filter) * S.i_abs_filter;
    g_sim.i_motor_dir_filtered = S.iq_filter;
    g_sim.i_in = S.i_bus;
    g_sim.i_in_filtered = S.i_bus_filter;
    g_sim.v_in += (S.v_bus - g_sim.v_in) * (1.0f - expf(-dt / 0.01f));
    g_sim.foc_id = S.id;
    g_sim.temp_motor = S.temp_motor;
    g_sim.temp_fet = S.temp_fet;
    g_sim.amp_hours = S.ah;
    g_sim.amp_hours_charged = S.ah_charged;
    g_sim.watt_hours = S.wh;
    g_sim.watt_hours_charged = S.wh_charged;
    g_sim.battery_level = S.soc;

    return S.torque_nm;
}
