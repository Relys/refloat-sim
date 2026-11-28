// SPDX-License-Identifier: GPL-3.0-or-later
// The firmware's side of the boundary (fw.h): each call takes the register block in, does its
// work on the firmware's side, and publishes the block back with its result.
//
// Natively the block is copied straight from and to the game's copy (fw_link_regs). In the browser
// (refloat.wasm, built with FW_MODULE) the two are in different modules' memories: the page
// copies it into fw_regs() before calling fw_dispatch() and back out after (web/wasm_sim.js).
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fw.h"
#include "sched.h"
#include "sim.h"
#include "sim_conftable.h"
#include "sim_leds.h"
#include "sim_probe.h"
#include "sim_rtdata.h"

bool refloat_init(lib_info *info);
// (fw_imu.c)
void fw_imu_setup(const FakeImuConfig *cfg);
void fw_imu_process(const FwImuIn *in);

// The block came in: the firmware's clock catches up with where the game moved it on to.
static void sync_in(void) {
    sched_catch_up(g_sim.now_us);
}

// The block goes out with what the game reads of the firmware besides its registers.
static void publish(void) {
    g_sim.now_us = sched_now_us();
    g_sim.next_wake_us = sched_next_wake_us();
    g_sim.probe_pitch_deg = sim_probe_balance_pitch_deg();
    g_sim.has_imu_cb = g_fw.imu_cb != NULL;
    g_sim.threads = sched_thread_count();
    int alive = 0;
    for (int i = 0; i < g_sim.threads; i++) alive += !sched_thread_stats(i).finished;
    g_sim.threads_alive = alive;
}

#ifdef FW_MODULE
#define IN() sync_in()
#define OUT() publish()
#else
static SimRegs *g_link;  // the game's copy
void fw_link_regs(SimRegs *regs) { g_link = regs; }
#define IN() (memcpy(&g_sim, g_link, FW_REGS_END), sync_in())
#define OUT() (publish(), memcpy(g_link, &g_sim, FW_REGS_END))
#endif

void fw_reset(void) {
    IN();
    bool quiet = g_sim.quiet;
    sim_state_defaults();
    g_sim.quiet = quiet;
    sched_init();
    OUT();
}

void fw_imu_init(const FakeImuConfig *cfg) {
    IN();
    fw_imu_setup(cfg);
    OUT();
}

bool fw_boot(void) {
    IN();
    bool ok = refloat_init(&g_fw.info);
    if (ok) {
        // what package.lisp does after loading the native lib
        sim_ext_fn set_fw = sim_find_extension("ext-set-fw-version");
        if (set_fw) {
            lbm_value args[3] = {6, 6, 0};
            set_fw(args, 3);
        }
    }
    OUT();
    return ok;
}

void fw_advance(double t_us) {
    IN();
    sched_advance_to((uint64_t) t_us);
    OUT();
}

void fw_imu_sample(const FwImuIn *in) {
    IN();
    fw_imu_process(in);
    OUT();
}

void fw_shutdown(void) {
    IN();
    if (g_fw.info.stop_fun) {
        g_fw.info.stop_fun(g_fw.info.arg);
        g_fw.info.stop_fun = NULL;
        sched_advance_to(sched_now_us() + 200000);
    }
    OUT();
}

void fw_motor_defaults(McConf *out) {
    mcm_default_config(out);  // (a table of numbers: nothing of the block involved)
}

void fw_motor_init(void) {
    IN();
    mcm_init();
    OUT();
}

void fw_motor_conf_changed(void) {
    IN();
    mcm_conf_changed();
    OUT();
}

float fw_motor_step(float wheel_omega, float dt) {
    IN();
    float torque = mcm_step(wheel_omega, dt);
    OUT();
    return torque;
}

void fw_probe_init(float imu_rate_hz) {
    IN();
    sim_probe_init(imu_rate_hz);
    OUT();
}

void fw_leds_run_on(float dt) {
    IN();
    sim_leds_run_on(dt);
    OUT();
}

void fw_leds(SimLeds *out) {
    *out = g_sim_leds;  // (reads nothing of the block, changes nothing)
}

bool fw_rtdata(SimRtData *out) {
    IN();
    bool ok = sim_refloat_rtdata(out);
    OUT();
    return ok;
}

const char *fw_rtdata_state_name(int state) { return sim_rtdata_state_name(state); }
const char *fw_rtdata_sat_name(int sat) { return sim_rtdata_sat_name(sat); }

bool fw_refloat_set(const char *assignment) {
    IN();
    bool ok = sim_refloat_set(assignment);
    OUT();
    return ok;
}

float fw_refloat_get(const char *name) {
    IN();
    float v = sim_refloat_get(name);
    OUT();
    return v;
}

int fw_refloat_set_many(const char *lines) {
    IN();
    int n = sim_refloat_set_many(lines);
    OUT();
    return n;
}

const char *fw_refloat_json(bool defaults) {
    IN();
    const char *js = sim_refloat_json(defaults);
    OUT();
    return js;
}

bool fw_refloat_seed_board(void) {
    IN();
    bool first = sim_refloat_seed_board();
    OUT();
    return first;
}

void fw_eeprom_clear(void) {
    IN();
    sim_eeprom_clear();
    OUT();
}

// Copies up to cap bytes of the compressed config XML; returns its total length.
int fw_cfg_xml(uint8_t *out, int cap) {
    IN();
    int n = 0;
    uint8_t *xml = NULL;
    if (g_fw.cfg_get_xml) n = g_fw.cfg_get_xml(&xml);
    // Refloat returns data_refloatconfig_ + PROG_ADDR; PROG_ADDR is 0 on the host
    if (!xml || n <= 0) n = 0;
    else memcpy(out, xml, n < cap ? n : cap);
    OUT();
    return n;
}

#ifndef __EMSCRIPTEN__
// ---------------------------------------------------------------- native only

int fw_cfg_roundtrip(void) {
    IN();
    uint8_t buf[1024];
    int len = g_fw.cfg_get ? g_fw.cfg_get(buf, false) : -1;
    bool ok = g_fw.cfg_set && g_fw.cfg_set(buf);
    OUT();
    return ok ? len : -1;
}

// The VESC Tool bridge (sim_vesc.c), mirroring bldc comm/commands.c and conf_custom.c: custom
// config get/set go straight to the package's registered callbacks; COMM_CUSTOM_APP_DATA goes
// to its app-data handler, and its replies (send_app_data) and printf lines are queued.
int fw_vesc_cfg_get(int is_default, uint8_t *out, int cap) {
    static uint8_t buf[1024];
    IN();
    int n = g_fw.cfg_get ? g_fw.cfg_get(buf, is_default != 0) : -1;
    OUT();
    if (n < 0 || n > cap) return -1;
    memcpy(out, buf, n);
    return n;
}

int fw_vesc_cfg_set(const uint8_t *data, int len) {
    static uint8_t buf[1024];
    if (!g_fw.cfg_set || len > (int) sizeof(buf)) return 0;
    memcpy(buf, data, len);
    IN();
    int ok = g_fw.cfg_set(buf) ? 1 : 0;
    OUT();
    return ok;
}

void fw_vesc_app_data(const uint8_t *data, int len) {
    static uint8_t buf[600];
    if (!g_fw.app_data_handler || len <= 0 || len > (int) sizeof(buf)) return;
    memcpy(buf, data, len);
    IN();
    g_fw.app_data_handler(buf, (unsigned) len);
    OUT();
}

void fw_vesc_enable(int on) { sim_outbox_enable(on != 0); }
int fw_vesc_outbox_pop(uint8_t *out, int cap) { return sim_outbox_pop(out, cap); }
int fw_vesc_log_pop(char *out, int cap) { return sim_log_pop(out, cap); }
#endif

#ifdef FW_MODULE
// ---------------------------------------------------------------- refloat.wasm's exports
//
// One entry for all the calls: op (fw.h), two numbers, an argument in fw_io_in() (in_len
// bytes) and room for a result in fw_io_out(). A call that runs Refloat's threads switches
// Asyncify fibers (sched.c) and returns to JavaScript before it's finished, with a meaningless
// value, and finishes still inside the same JavaScript call: so the result is left in
// fw_result() and fw_out_len(), for the page to read once the call is back.
#include <emscripten/emscripten.h>

static uint8_t g_in[FW_IO_IN], g_out[FW_IO_OUT];
static double g_result;
static int g_out_len;

EMSCRIPTEN_KEEPALIVE void *fw_regs(void) { return &g_sim; }
EMSCRIPTEN_KEEPALIVE int fw_regs_size(void) { return (int) FW_REGS_END; }
EMSCRIPTEN_KEEPALIVE void *fw_io_in(void) { return g_in; }
EMSCRIPTEN_KEEPALIVE void *fw_io_out(void) { return g_out; }
EMSCRIPTEN_KEEPALIVE double fw_result(void) { return g_result; }
EMSCRIPTEN_KEEPALIVE int fw_out_len(void) { return g_out_len; }
// The motor's step, every physics step: its own export, its result straight back (it runs no
// threads, so it never switches fibers)
EMSCRIPTEN_KEEPALIVE float fw_motor_tick(float wheel_omega, float dt) { return fw_motor_step(wheel_omega, dt); }

static void out_str(const char *s) {
    size_t n = strlen(s) + 1;
    if (n > sizeof(g_out)) n = sizeof(g_out);
    memcpy(g_out, s, n);
    g_out[n - 1] = 0;
    g_out_len = (int) n;
}

EMSCRIPTEN_KEEPALIVE void fw_dispatch(int op, double a, double b, int in_len) {
    if (in_len >= 0 && in_len < (int) sizeof(g_in)) g_in[in_len] = 0;  // (strings end there)
    g_result = 0;
    g_out_len = 0;
    switch (op) {
    case FW_OP_RESET: fw_reset(); break;
    case FW_OP_IMU_INIT: fw_imu_init((const FakeImuConfig *) g_in); break;
    case FW_OP_BOOT: g_result = fw_boot(); break;
    case FW_OP_ADVANCE: fw_advance(a); break;
    case FW_OP_IMU_SAMPLE: fw_imu_sample((const FwImuIn *) g_in); break;
    case FW_OP_SHUTDOWN: fw_shutdown(); break;
    case FW_OP_PROBE_INIT: fw_probe_init((float) a); break;
    case FW_OP_LEDS_RUN_ON: fw_leds_run_on((float) a); break;
    case FW_OP_LEDS:
        fw_leds((SimLeds *) g_out);
        g_out_len = (int) sizeof(SimLeds);
        break;
    case FW_OP_RTDATA:
        g_result = fw_rtdata((SimRtData *) g_out);
        g_out_len = (int) sizeof(SimRtData);
        break;
    case FW_OP_STATE_NAME: out_str(fw_rtdata_state_name((int) a)); break;
    case FW_OP_SAT_NAME: out_str(fw_rtdata_sat_name((int) a)); break;
    case FW_OP_SET: g_result = fw_refloat_set((const char *) g_in); break;
    case FW_OP_GET: g_result = fw_refloat_get((const char *) g_in); break;
    case FW_OP_SET_MANY: g_result = fw_refloat_set_many((const char *) g_in); break;
    case FW_OP_JSON: out_str(fw_refloat_json(a != 0)); break;
    case FW_OP_CFG_XML: {
        int n = fw_cfg_xml(g_out, (int) sizeof(g_out));
        g_result = n;
        g_out_len = n < (int) sizeof(g_out) ? n : (int) sizeof(g_out);
        break;
    }
    case FW_OP_SEED_BOARD: g_result = fw_refloat_seed_board(); break;
    case FW_OP_EEPROM_CLEAR: fw_eeprom_clear(); break;
    case FW_OP_MOTOR_DEFAULTS:
        fw_motor_defaults((McConf *) g_out);
        g_out_len = (int) sizeof(McConf);
        break;
    case FW_OP_MOTOR_INIT: fw_motor_init(); break;
    case FW_OP_MOTOR_CONF_CHANGED: fw_motor_conf_changed(); break;
    case FW_OP_MOTOR_STEP: g_result = fw_motor_step((float) a, (float) b); break;
    }
}
#endif
