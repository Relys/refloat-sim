// SPDX-License-Identifier: GPL-3.0-or-later
// The virtual VESC's state (fake_vesc_if.c): what Refloat reads and writes through VESC_IF.
//
// g_sim is the firmware's copy of the register block (fw.h SimRegs: what a real VESC's pins and
// registers carry between the controller and the rest of the board). The game has its own,
// g_hw (hw.h), and the block goes across with every call between them (fw.h), so both always
// agree. g_fw is the firmware's own: what Refloat registered, the VESC Tool bridge's queue.
#ifndef SIM_H
#define SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fw.h"
#include "vesc_c_if.h"

#define FW_REGS_END sizeof(SimRegs)  // the register block's size in bytes

typedef struct {
    // ---- callbacks registered by Refloat ----
    void (*imu_cb)(float *acc, float *gyro, float *mag, float dt);
    void (*app_data_handler)(unsigned char *data, unsigned int len);
    int (*cfg_get)(uint8_t *data, bool is_default);
    bool (*cfg_set)(uint8_t *data);
    int (*cfg_get_xml)(uint8_t **data);
    lib_info info;

    // ---- host-side counters ----
    uint64_t app_data_sent;
    uint8_t last_app_data[512];  // last packet Refloat sent (e.g. a GET_RTDATA reply)
    unsigned int last_app_data_len;
    bool app_internal;           // set during the sim's own queries: keep replies off the outbox
} SimFw;

// The firmware's copy of the registers, and its own. Only the firmware's code uses these: the
// game's copy is g_hw (hw.h).
extern SimRegs g_sim;
extern SimFw g_fw;

// The motor controller and motor (motor_model.c), on the register block's mc_conf / mc
void mcm_default_config(McConf *c);
void mcm_init(void);
void mcm_conf_changed(void);
float mcm_step(float wheel_omega, float dt);

// Fills g_sim with a sane default board (level, standing still, pads off).
void sim_state_defaults(void);
void sim_eeprom_clear(void);  // wipe the emulated flash: Refloat boots on its default tune
bool sim_eeprom_written(void);  // has anything been stored since the last wipe
void sim_eeprom_store_words(const uint32_t *words, int n);  // fill the flash from word 0

// VESC Tool bridge: Refloat's send_app_data() packets and printf() lines are queued here while
// a VESC Tool client is connected (tools/vesc_bridge.py), to be sent as COMM_CUSTOM_APP_DATA
// and COMM_PRINT packets.
void sim_outbox_enable(bool on);
int sim_outbox_pop(uint8_t *out, int cap);  // bytes, 0 if empty
int sim_log_pop(char *out, int cap);        // chars, 0 if empty

// LispBM extension registry (Refloat registers ext-set-fw-version, ext-bms).
typedef lbm_value (*sim_ext_fn)(lbm_value *, lbm_uint);
sim_ext_fn sim_find_extension(const char *name);

#endif
