// SPDX-License-Identifier: MIT
// The game's side of the boundary (fw.h) in the browser: each call goes to refloat.wasm through
// one import, fw_call (src/fw_link.js), which copies the register block across with it, and the
// call's argument and result. Natively the game calls fw_api.c directly instead.
#ifdef __EMSCRIPTEN__
#include <string.h>

#include "fw.h"

// op, two numbers, an argument (in_len bytes) -> the result; up to out_cap bytes written at out
extern double fw_call(int op, double a, double b, const void *in, int in_len, void *out, int out_cap);

static double call(int op, double a) { return fw_call(op, a, 0, NULL, 0, NULL, 0); }
static double call_str(int op, const char *s) {
    size_t n = strlen(s);
    if (n >= FW_IO_IN) n = FW_IO_IN - 1;
    return fw_call(op, 0, 0, s, (int) n, NULL, 0);
}

void fw_reset(void) { call(FW_OP_RESET, 0); }
void fw_imu_init(const FakeImuConfig *cfg) { fw_call(FW_OP_IMU_INIT, 0, 0, cfg, (int) sizeof(*cfg), NULL, 0); }
bool fw_boot(void) { return call(FW_OP_BOOT, 0) != 0; }
void fw_advance(double t_us) { call(FW_OP_ADVANCE, t_us); }
void fw_imu_sample(const FwImuIn *in) { fw_call(FW_OP_IMU_SAMPLE, 0, 0, in, (int) sizeof(*in), NULL, 0); }
void fw_shutdown(void) { call(FW_OP_SHUTDOWN, 0); }

void fw_probe_init(float imu_rate_hz) { call(FW_OP_PROBE_INIT, imu_rate_hz); }
void fw_leds_run_on(float dt) { call(FW_OP_LEDS_RUN_ON, dt); }
void fw_leds(SimLeds *out) { fw_call(FW_OP_LEDS, 0, 0, NULL, 0, out, (int) sizeof(*out)); }
bool fw_rtdata(SimRtData *out) { return fw_call(FW_OP_RTDATA, 0, 0, NULL, 0, out, (int) sizeof(*out)) != 0; }

// (each its own buffer: a frame prints both names at once)
const char *fw_rtdata_state_name(int state) {
    static char s[64];
    fw_call(FW_OP_STATE_NAME, state, 0, NULL, 0, s, (int) sizeof(s) - 1);
    return s;
}
const char *fw_rtdata_sat_name(int sat) {
    static char s[64];
    fw_call(FW_OP_SAT_NAME, sat, 0, NULL, 0, s, (int) sizeof(s) - 1);
    return s;
}

bool fw_refloat_set(const char *assignment) { return call_str(FW_OP_SET, assignment) != 0; }
float fw_refloat_get(const char *name) { return (float) call_str(FW_OP_GET, name); }
int fw_refloat_set_many(const char *lines) { return (int) call_str(FW_OP_SET_MANY, lines); }
const char *fw_refloat_json(bool defaults) {
    static char js[FW_IO_OUT];
    fw_call(FW_OP_JSON, defaults ? 1 : 0, 0, NULL, 0, js, (int) sizeof(js) - 1);
    return js;
}
int fw_cfg_xml(uint8_t *out, int cap) { return (int) fw_call(FW_OP_CFG_XML, 0, 0, NULL, 0, out, cap); }
void fw_motor_defaults(McConf *out) { fw_call(FW_OP_MOTOR_DEFAULTS, 0, 0, NULL, 0, out, (int) sizeof(*out)); }
void fw_motor_init(void) { call(FW_OP_MOTOR_INIT, 0); }
void fw_motor_conf_changed(void) { call(FW_OP_MOTOR_CONF_CHANGED, 0); }
// (every physics step: an import of its own, fw_link.js)
extern float fw_motor_tick(float wheel_omega, float dt);
float fw_motor_step(float wheel_omega, float dt) { return fw_motor_tick(wheel_omega, dt); }

bool fw_refloat_seed_board(void) { return call(FW_OP_SEED_BOARD, 0) != 0; }
void fw_eeprom_clear(void) { call(FW_OP_EEPROM_CLEAR, 0); }
#endif
