// SPDX-License-Identifier: GPL-3.0-or-later
// Host implementation of the VESC_IF function table that Refloat calls.
// Only the members Refloat uses are filled in; the rest stay NULL so an
// unexpected call faults loudly (caught by the SIGSEGV handler in main).
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sched.h"
#include "sim.h"

SimRegs g_sim;
SimFw g_fw;
vesc_c_if g_sim_vesc_if;
// leds.c's table (include/sim_override.h): the same, but its clock the lights' own, the sim's
// plus the time they've run on by themselves while the sim was held (port/led_driver_sim.c)
vesc_c_if g_sim_led_vesc_if;
double g_sim_led_run_on;

// ---------------------------------------------------------------- time / threads

#define US_PER_TICK (1000000ULL / SYSTEM_TICK_RATE_HZ)

static float if_system_time(void) {
    return (float) ((double) sched_now_us() / 1e6);
}
static float if_led_time(void) {
    return (float) ((double) sched_now_us() / 1e6 + g_sim_led_run_on);
}
static systime_t if_system_time_ticks(void) {
    return (systime_t) (sched_now_us() / US_PER_TICK);
}
static uint32_t if_timer_time_now(void) {
    return (uint32_t) (sched_now_us() / US_PER_TICK);
}
static float if_timer_seconds_elapsed_since(uint32_t t) {
    uint32_t now = if_timer_time_now();
    return (float) (now - t) / (float) SYSTEM_TICK_RATE_HZ;
}
static void if_sleep_us(uint32_t us) {
    sched_sleep_us(us);
}
static lib_thread if_spawn(void (*fun)(void *), size_t stack_size, const char *name, void *arg) {
    (void) stack_size;
    return (lib_thread) sched_spawn(fun, arg, name);
}
static void if_request_terminate(lib_thread thd) {
    sched_request_terminate((SimThread *) thd);
}
static bool if_should_terminate(void) {
    return sched_current_should_terminate();
}
static void if_thread_set_priority(int p) {
    (void) p;
}
static void **if_get_arg(uint32_t prog_addr) {
    (void) prog_addr;
    return &g_fw.info.arg;
}

// ---------------------------------------------------------------- memory / log

static void *if_malloc(size_t n) {
    return calloc(1, n);
}
static void if_free(void *p) {
    free(p);
}
// ---------------------------------------------------------------- VESC Tool outbox

#define OUTBOX_N 64
#define OUTBOX_SZ 520
#define LOGBOX_N 64
#define LOGBOX_SZ 256
static uint8_t g_outbox[OUTBOX_N][OUTBOX_SZ];
static uint16_t g_outbox_len[OUTBOX_N];
static int g_out_head, g_out_tail;
static char g_logbox[LOGBOX_N][LOGBOX_SZ];
static int g_log_head, g_log_tail;
static bool g_outbox_on;

void sim_outbox_enable(bool on) {
    g_outbox_on = on;
    g_out_head = g_out_tail = 0;
    g_log_head = g_log_tail = 0;
}

int sim_outbox_pop(uint8_t *out, int cap) {
    if (g_out_tail == g_out_head) return 0;
    int n = g_outbox_len[g_out_tail];
    if (n > cap) n = cap;
    memcpy(out, g_outbox[g_out_tail], n);
    g_out_tail = (g_out_tail + 1) % OUTBOX_N;
    return n;
}

int sim_log_pop(char *out, int cap) {
    if (g_log_tail == g_log_head) return 0;
    snprintf(out, cap, "%s", g_logbox[g_log_tail]);
    g_log_tail = (g_log_tail + 1) % LOGBOX_N;
    return (int) strlen(out);
}

static int if_printf(const char *fmt, ...) {
    if (g_outbox_on) {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(g_logbox[g_log_head], LOGBOX_SZ, fmt, ap);
        va_end(ap);
        int next = (g_log_head + 1) % LOGBOX_N;
        if (next != g_log_tail) g_log_head = next;  // drop when full
    }
    if (g_sim.quiet) {
        return 0;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vprintf(fmt, ap);
    va_end(ap);
    putchar('\n');
    return n;
}
static bool if_app_is_output_disabled(void) {
    return g_sim.output_disabled;
}

// ---------------------------------------------------------------- IMU

static void if_imu_set_read_callback(void (*f)(float *, float *, float *, float)) {
    g_fw.imu_cb = f;
}
static bool if_imu_startup_done(void) {
    return g_sim.imu_startup_done;
}
static float if_imu_get_roll(void) {
    return g_sim.rpy[0];
}
static float if_imu_get_pitch(void) {
    return g_sim.rpy[1];
}
static float if_imu_get_yaw(void) {
    return g_sim.rpy[2];
}
static void if_imu_get_gyro(float *g) {
    memcpy(g, g_sim.gyro, sizeof(g_sim.gyro));
}
static void if_imu_get_quaternions(float *q) {
    memcpy(q, g_sim.q, sizeof(g_sim.q));
}

// ---------------------------------------------------------------- IO / footpads

static float if_io_read_analog(VESC_PIN pin) {
    switch (pin) {
    case VESC_PIN_ADC1:
        return g_sim.adc1;
    case VESC_PIN_ADC2:
        return g_sim.adc2;
    default:
        return -1.0f;
    }
}
static bool if_io_set_mode(VESC_PIN pin, VESC_PIN_MODE mode) {
    (void) pin;
    (void) mode;
    return true;
}
static bool if_io_write(VESC_PIN pin, int state) {
    (void) pin;
    (void) state;
    return true;
}
static void if_set_pad_mode(void *gpio, uint32_t pin, uint32_t mode) {
    (void) gpio;
    (void) pin;
    (void) mode;
}

// ---------------------------------------------------------------- motor commands

static void set_cmd(SimCmdMode m, float v) {
    g_sim.cmd_mode = m;
    g_sim.cmd_value = v;
    g_sim.cmd_time_us = sched_now_us();
    g_sim.cmd_count++;
}
// Note: in bldc, set_current(0) releases the motor once the off-delay expires; Refloat
// sets a 50 ms off-delay before each command while engaged, so the motor stays active.
// The motor model (M2) will implement that timing; here every call is "current" mode.
static void if_mc_set_current(float a) {
    set_cmd(SIM_CMD_CURRENT, a);
}
static void if_mc_set_brake_current(float a) {
    set_cmd(SIM_CMD_BRAKE_CURRENT, a);
}
static void if_mc_set_duty(float d) {
    set_cmd(SIM_CMD_DUTY, d);
}
static void if_mc_set_current_off_delay(float s) {
    g_sim.cmd_off_delay_s = s;
    g_sim.cmd_off_delay_set_us = sched_now_us();
}
static void if_timeout_reset(void) {
    g_sim.timeout_resets++;
}
static bool if_foc_play_tone(int ch, float freq, float voltage) {
    if (ch < 0 || ch > 3) {
        return false;
    }
    g_sim.tone_freq[ch] = freq;
    g_sim.tone_voltage[ch] = voltage;
    return true;
}

// ---------------------------------------------------------------- motor telemetry

static float if_mc_get_rpm(void) { return g_sim.erpm; }
static float if_mc_get_speed(void) { return g_sim.speed_mps; }
static float if_mc_get_distance(void) { return g_sim.distance_m; }
static float if_mc_get_distance_abs(void) { return g_sim.distance_abs_m; }
static uint64_t if_mc_get_odometer(void) { return (uint64_t) g_sim.distance_abs_m; }
static float if_mc_get_duty_cycle_now(void) { return g_sim.duty_now; }
static float if_mc_get_tot_current_filtered(void) { return g_sim.i_motor_filtered; }
static float if_mc_get_tot_current_directional_filtered(void) { return g_sim.i_motor_dir_filtered; }
static float if_mc_get_tot_current_in(void) { return g_sim.i_in; }
static float if_mc_get_tot_current_in_filtered(void) { return g_sim.i_in_filtered; }
static float if_mc_get_input_voltage_filtered(void) { return g_sim.v_in; }
static float if_foc_get_id(void) { return g_sim.foc_id; }
static float if_mc_temp_fet_filtered(void) { return g_sim.temp_fet; }
static float if_mc_temp_motor_filtered(void) { return g_sim.temp_motor; }
static float if_mc_get_amp_hours(bool reset) { (void) reset; return g_sim.amp_hours; }
static float if_mc_get_amp_hours_charged(bool reset) { (void) reset; return g_sim.amp_hours_charged; }
static float if_mc_get_watt_hours(bool reset) { (void) reset; return g_sim.watt_hours; }
static float if_mc_get_watt_hours_charged(bool reset) { (void) reset; return g_sim.watt_hours_charged; }
static float if_mc_get_battery_level(float *wh_left) {
    if (wh_left) {
        *wh_left = 0.0f;
    }
    return g_sim.battery_level;
}
static mc_fault_code if_mc_get_fault(void) { return g_sim.fault; }
static const char *if_mc_fault_to_string(mc_fault_code f) {
    static char buf[32];
    snprintf(buf, sizeof(buf), "FAULT_%d", (int) f);
    return f == FAULT_CODE_NONE ? "FAULT_CODE_NONE" : buf;
}
static volatile gnss_data *if_mc_gnss(void) {
    static gnss_data g;
    return &g;
}

// ---------------------------------------------------------------- config

static float if_get_cfg_float(CFG_PARAM p) {
    switch (p) {
    case CFG_PARAM_l_current_max: return g_sim.l_current_max;
    case CFG_PARAM_l_current_min: return g_sim.l_current_min;
    case CFG_PARAM_l_in_current_max: return g_sim.l_in_current_max;
    case CFG_PARAM_l_in_current_min: return g_sim.l_in_current_min;
    case CFG_PARAM_l_max_duty: return g_sim.l_max_duty;
    case CFG_PARAM_l_temp_fet_start: return g_sim.l_temp_fet_start;
    case CFG_PARAM_l_temp_motor_start: return g_sim.l_temp_motor_start;
    case CFG_PARAM_foc_motor_flux_linkage: return g_sim.foc_motor_flux_linkage;
    case CFG_PARAM_IMU_mahony_kp: return g_sim.imu_mahony_kp;
    case CFG_PARAM_IMU_mahony_ki: return g_sim.imu_mahony_ki;
    case CFG_PARAM_IMU_accel_confidence_decay: return g_sim.imu_accel_confidence_decay;
    default:
        fprintf(stderr, "[sim] get_cfg_float: unhandled CFG_PARAM %d\n", (int) p);
        return 0.0f;
    }
}
static int if_get_cfg_int(CFG_PARAM p) {
    switch (p) {
    case CFG_PARAM_si_battery_cells: return g_sim.si_battery_cells;
    case CFG_PARAM_si_motor_poles: return g_sim.si_motor_poles;
    case CFG_PARAM_IMU_sample_rate: return g_sim.imu_sample_rate_hz;
    default:
        fprintf(stderr, "[sim] get_cfg_int: unhandled CFG_PARAM %d\n", (int) p);
        return 0;
    }
}
static bool if_set_cfg_float(CFG_PARAM p, float v) {
    switch (p) {
    case CFG_PARAM_IMU_mahony_kp: g_sim.imu_mahony_kp = v; return true;
    case CFG_PARAM_IMU_mahony_ki: g_sim.imu_mahony_ki = v; return true;
    case CFG_PARAM_IMU_accel_confidence_decay: g_sim.imu_accel_confidence_decay = v; return true;
    default:
        fprintf(stderr, "[sim] set_cfg_float: unhandled CFG_PARAM %d\n", (int) p);
        return false;
    }
}

static void if_conf_custom_add_config(
    int (*get_cfg)(uint8_t *, bool), bool (*set_cfg)(uint8_t *), int (*get_cfg_xml)(uint8_t **)
) {
    g_fw.cfg_get = get_cfg;
    g_fw.cfg_set = set_cfg;
    g_fw.cfg_get_xml = get_cfg_xml;
}
static void if_conf_custom_clear_configs(void) {
    g_fw.cfg_get = NULL;
    g_fw.cfg_set = NULL;
    g_fw.cfg_get_xml = NULL;
}

// Persistent storage: in-memory only (configs reset each run). Like the board's flash it
// survives a restart of the sim (Refloat's tune sticks), unless wiped with sim_eeprom_clear().
#define SIM_EEPROM_VARS 256
static eeprom_var g_eeprom[SIM_EEPROM_VARS];
static bool g_eeprom_written;
void sim_eeprom_clear(void) {
    memset(g_eeprom, 0, sizeof(g_eeprom));
    g_eeprom_written = false;  // Refloat boots on its defaults next time
}
bool sim_eeprom_written(void) {
    return g_eeprom_written;
}
// (what a first boot finds in the flash: the board's own setup, see sim_refloat_seed_board)
void sim_eeprom_store_words(const uint32_t *words, int n) {
    for (int i = 0; i < n && i < SIM_EEPROM_VARS; i++) g_eeprom[i].as_u32 = words[i];
    g_eeprom_written = true;
}
static bool if_read_eeprom_var(eeprom_var *v, int addr) {
    // Fresh "flash" reads as invalid, so Refloat falls back to defaults on first boot.
    if (addr < 0 || addr >= SIM_EEPROM_VARS || !g_eeprom_written) {
        return false;
    }
    *v = g_eeprom[addr];
    return true;
}
static bool if_store_eeprom_var(eeprom_var *v, int addr) {
    g_eeprom_written = true;
    if (addr < 0 || addr >= SIM_EEPROM_VARS) {
        return false;
    }
    g_eeprom[addr] = *v;
    return true;
}
static bool if_store_backup_data(void) {
    return true;
}

// ---------------------------------------------------------------- comms / plot / remote

static void if_send_app_data(unsigned char *data, unsigned int len) {
    g_fw.app_data_sent++;
    if (len > sizeof(g_fw.last_app_data)) {
        len = sizeof(g_fw.last_app_data);
    }
    memcpy(g_fw.last_app_data, data, len);
    g_fw.last_app_data_len = len;
    if (g_outbox_on && !g_fw.app_internal && len <= OUTBOX_SZ) {
        int next = (g_out_head + 1) % OUTBOX_N;
        if (next != g_out_tail) {
            memcpy(g_outbox[g_out_head], data, len);
            g_outbox_len[g_out_head] = (uint16_t) len;
            g_out_head = next;
        }
    }
}
static bool if_set_app_data_handler(void (*f)(unsigned char *, unsigned int)) {
    g_fw.app_data_handler = f;
    return true;
}
static void if_plot_init(const char *x, const char *y) { (void) x; (void) y; }
static void if_plot_add_graph(const char *n) { (void) n; }
static void if_plot_set_graph(int g) { (void) g; }
static void if_plot_send_points(float x, float y) { (void) x; (void) y; }
// The remote's receiver (fw.h remote_on / remote_js_y): the game hands over the throttle with
// every call, so a remote it has is heard just now; one it hasn't, never. Both ways a receiver
// can be wired give the same throttle: UART (the app's remote_state) and PPM.
static remote_state if_get_remote_state(void) {
    if (!g_sim.remote_on) {
        return (remote_state){.age_s = 1e6f};
    }
    return (remote_state){.js_y = g_sim.remote_js_y, .age_s = 0.0f};
}
static float if_get_ppm(void) { return g_sim.remote_on ? g_sim.remote_js_y : 0.0f; }
static float if_get_ppm_age(void) { return g_sim.remote_on ? 0.0f : 1e6f; }

// ---------------------------------------------------------------- LispBM

#define MAX_EXT 16
static struct {
    char name[48];
    sim_ext_fn fn;
} g_ext[MAX_EXT];
static int g_next;

static bool if_lbm_add_extension(char *name, extension_fptr fn) {
    if (g_next >= MAX_EXT) {
        return false;
    }
    snprintf(g_ext[g_next].name, sizeof(g_ext[0].name), "%s", name);
    g_ext[g_next].fn = fn;
    g_next++;
    return true;
}
sim_ext_fn sim_find_extension(const char *name) {
    for (int i = 0; i < g_next; i++) {
        if (strcmp(g_ext[i].name, name) == 0) {
            return g_ext[i].fn;
        }
    }
    return NULL;
}
// Host encoding: lbm_value carries a raw int32 or float bit pattern.
static float if_lbm_dec_as_float(lbm_value v) {
    float f;
    memcpy(&f, &v, sizeof(f));
    return f;
}
static int32_t if_lbm_dec_as_i32(lbm_value v) {
    return (int32_t) v;
}

// ---------------------------------------------------------------- data recorder buffer

// Layout must match DataBufferInfo in refloat/src/data_recorder.c.
static struct {
    uint32_t magic;
    uint8_t *buffer;
    size_t length;
} g_data_buffer_info;
static uint8_t g_data_buffer[64 * 1024];

void *sim_data_buffer_info(void) {
    g_data_buffer_info.magic = 0xcafe1011;  // format v1.1, what Refloat requires
    g_data_buffer_info.buffer = g_data_buffer;
    g_data_buffer_info.length = sizeof(g_data_buffer);
    return &g_data_buffer_info;
}

// ---------------------------------------------------------------- setup

void sim_state_defaults(void) {
    memset(&g_sim, 0, sizeof(g_sim));
    memset(&g_fw, 0, sizeof(g_fw));
    g_next = 0;  // extension registry is re-filled by each Refloat init
    // Level board, standing still
    g_sim.acc[2] = 1.0f;
    g_sim.q[0] = 1.0f;
    g_sim.imu_startup_done = true;
    g_sim.imu_sample_rate_hz = 832;  // LSM6DS3 default on most VESC board controllers
    // Footpads off
    g_sim.adc1 = g_sim.adc2 = 0.0f;
    // Motor/battery: a typical 20s pack hub-motor setup
    g_sim.v_in = 20 * 3.8f;
    g_sim.temp_fet = g_sim.temp_motor = 25.0f;
    g_sim.battery_level = 0.8f;
    g_sim.fault = FAULT_CODE_NONE;
    g_sim.l_current_max = 80.0f;
    g_sim.l_current_min = -80.0f;
    g_sim.l_in_current_max = 50.0f;
    g_sim.l_in_current_min = -25.0f;
    g_sim.l_max_duty = 0.95f;
    g_sim.l_temp_fet_start = 85.0f;
    g_sim.l_temp_motor_start = 85.0f;
    g_sim.foc_motor_flux_linkage = 0.027f;
    g_sim.si_battery_cells = 20;
    g_sim.si_motor_poles = 30;
    // VESC Tool "Balance Skateboard" IMU profile (Mahony, KP 2.0, acc decay 0.02).
    // Refloat's boot hack rewrites a firmware KP > 1 to 0.2 / decay 0.1, as on a real board.
    g_sim.imu_mahony_kp = 2.0f;
    g_sim.imu_mahony_ki = 0.0f;
    g_sim.imu_accel_confidence_decay = 0.02f;

    vesc_c_if *f = &g_sim_vesc_if;
    memset(f, 0, sizeof(*f));
    f->system_time = if_system_time;
    f->system_time_ticks = if_system_time_ticks;
    f->timer_time_now = if_timer_time_now;
    f->timer_seconds_elapsed_since = if_timer_seconds_elapsed_since;
    f->sleep_us = if_sleep_us;
    f->spawn = if_spawn;
    f->request_terminate = if_request_terminate;
    f->should_terminate = if_should_terminate;
    f->thread_set_priority = if_thread_set_priority;
    f->get_arg = if_get_arg;
    f->malloc = if_malloc;
    f->free = if_free;
    f->printf = if_printf;
    f->app_is_output_disabled = if_app_is_output_disabled;

    f->imu_set_read_callback = if_imu_set_read_callback;
    f->imu_startup_done = if_imu_startup_done;
    f->imu_get_roll = if_imu_get_roll;
    f->imu_get_pitch = if_imu_get_pitch;
    f->imu_get_yaw = if_imu_get_yaw;
    f->imu_get_gyro = if_imu_get_gyro;
    f->imu_get_quaternions = if_imu_get_quaternions;

    f->io_read_analog = if_io_read_analog;
    f->io_set_mode = if_io_set_mode;
    f->io_write = if_io_write;
    f->set_pad_mode = if_set_pad_mode;

    f->mc_set_current = if_mc_set_current;
    f->mc_set_brake_current = if_mc_set_brake_current;
    f->mc_set_duty = if_mc_set_duty;
    f->mc_set_current_off_delay = if_mc_set_current_off_delay;
    f->timeout_reset = if_timeout_reset;
    f->foc_play_tone = if_foc_play_tone;

    f->mc_get_rpm = if_mc_get_rpm;
    f->mc_get_speed = if_mc_get_speed;
    f->mc_get_distance = if_mc_get_distance;
    f->mc_get_distance_abs = if_mc_get_distance_abs;
    f->mc_get_odometer = if_mc_get_odometer;
    f->mc_get_duty_cycle_now = if_mc_get_duty_cycle_now;
    f->mc_get_tot_current_filtered = if_mc_get_tot_current_filtered;
    f->mc_get_tot_current_directional_filtered = if_mc_get_tot_current_directional_filtered;
    f->mc_get_tot_current_in = if_mc_get_tot_current_in;
    f->mc_get_tot_current_in_filtered = if_mc_get_tot_current_in_filtered;
    f->mc_get_input_voltage_filtered = if_mc_get_input_voltage_filtered;
    f->foc_get_id = if_foc_get_id;
    f->mc_temp_fet_filtered = if_mc_temp_fet_filtered;
    f->mc_temp_motor_filtered = if_mc_temp_motor_filtered;
    f->mc_get_amp_hours = if_mc_get_amp_hours;
    f->mc_get_amp_hours_charged = if_mc_get_amp_hours_charged;
    f->mc_get_watt_hours = if_mc_get_watt_hours;
    f->mc_get_watt_hours_charged = if_mc_get_watt_hours_charged;
    f->mc_get_battery_level = if_mc_get_battery_level;
    f->mc_get_fault = if_mc_get_fault;
    f->mc_fault_to_string = if_mc_fault_to_string;
    f->mc_gnss = if_mc_gnss;

    f->get_cfg_float = if_get_cfg_float;
    f->get_cfg_int = if_get_cfg_int;
    f->set_cfg_float = if_set_cfg_float;
    f->conf_custom_add_config = if_conf_custom_add_config;
    f->conf_custom_clear_configs = if_conf_custom_clear_configs;
    f->read_eeprom_var = if_read_eeprom_var;
    f->store_eeprom_var = if_store_eeprom_var;
    f->store_backup_data = if_store_backup_data;

    f->send_app_data = if_send_app_data;
    f->set_app_data_handler = if_set_app_data_handler;
    f->plot_init = if_plot_init;
    f->plot_add_graph = if_plot_add_graph;
    f->plot_set_graph = if_plot_set_graph;
    f->plot_send_points = if_plot_send_points;
    f->get_remote_state = if_get_remote_state;
    f->get_ppm = if_get_ppm;
    f->get_ppm_age = if_get_ppm_age;

    f->lbm_add_extension = if_lbm_add_extension;
    f->lbm_dec_as_float = if_lbm_dec_as_float;
    f->lbm_dec_as_i32 = if_lbm_dec_as_i32;
    f->lbm_enc_sym_nil = 0;
    f->lbm_enc_sym_true = 1;

    g_sim_led_vesc_if = *f;
    g_sim_led_vesc_if.system_time = if_led_time;
    g_sim_led_run_on = 0.0;
}
