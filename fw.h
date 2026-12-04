// SPDX-License-Identifier: MIT
// The boundary between the game and the virtual VESC: the whole interface between them.
//
// The virtual VESC (the firmware) is Refloat, unmodified, with what it runs on: the VESC_IF
// shims (fake_vesc_if.c), the thread scheduler (sched.c), the firmware's IMU filter (bldc's
// AHRS: fw_imu.c), the motor controller and the motor it drives (motor_model.c) and port/. The
// game is everything else: the board and rider physics, the sensors, the levels, the page. In
// the browser they're two WebAssembly modules, refloat.wasm and sim.wasm (web/wasm_sim.js loads
// both and connects them); natively they're linked into one program, and still talk only
// through here.
//
// What goes across is what goes between a VESC and the rest of a real board: sensor readings
// in, motor commands and status out. With every call the register block (SimRegs below: the
// IMU, footpads, motor and its telemetry, Refloat's motor commands) goes in, and comes back with
// the result, so the game's copy (g_hw) and the firmware's (g_sim) never disagree.
//
// This file is the interface alone: it has nothing of Refloat's or the VESC firmware's in it.
#ifndef SIM_FW_H
#define SIM_FW_H

#include <stdbool.h>
#include <stdint.h>

// ---------------------------------------------------------------- the motor and its controller

typedef struct {
    // Motor
    int poles;              // motor poles (pole pairs = poles/2)
    float flux_linkage;     // Wb
    float motor_r;          // Ohm (phase)
    float motor_l;          // H
    float current_tau_s;    // closed-loop current response time constant
    float wheel_diameter_m;
    float gear_ratio;

    // bldc mc_configuration limits (names follow bldc)
    float l_current_max, l_current_min;        // min negative
    float l_in_current_max, l_in_current_min;  // min negative
    float l_abs_current_max;
    float l_max_duty, l_duty_start;
    float l_max_erpm, l_min_erpm, l_erpm_start;
    float l_battery_cut_start, l_battery_cut_end;
    float l_battery_regen_cut_start, l_battery_regen_cut_end;
    float l_min_vin, l_max_vin;
    float l_watt_max, l_watt_min;
    float l_temp_fet_start, l_temp_fet_end;
    float l_temp_motor_start, l_temp_motor_end;
    float l_temp_accel_dec;
    float cc_min_current;
    float foc_current_filter_const;  // per FOC cycle, bldc default 0.1
    float foc_loop_hz;               // rate the bldc filters run at
    float app_timeout_s;             // bldc app timeout (Refloat calls timeout_reset)

    // Field weakening (bldc foc_math.c :: foc_run_fw)
    float foc_fw_current_max;        // A, 0 = off
    float foc_fw_duty_start;         // fraction of l_max_duty
    float foc_fw_ramp_time;          // s
    float foc_fw_q_current_factor;
    float foc_fw_backoff;

    // Battery
    int cells_series, cells_parallel;
    float cell_capacity_ah;
    float cell_r_ohm;
    float initial_soc;  // 0..1

    // Thermal
    float ambient_c;
    float motor_heat_cap_j_per_c, motor_r_th_c_per_w;
    float fet_heat_cap_j_per_c, fet_r_th_c_per_w;
    float fet_loss_ohm;  // effective conduction+switching loss resistance
} McConf;

typedef struct {
    float iq, iq_set, iq_filter, i_abs_filter;
    float id, fw_set, duty_abs_filter;  // field weakening (id = -fw_set)
    float vd, vq, mod_q, mod_q_filter, duty;
    float i_bus, i_bus_filter;
    float erpm_true, erpm_pll;
    float v_bus, v_ocv, soc;
    float lo_current_max, lo_current_min, lo_in_current_max, lo_in_current_min;
    float temp_motor, temp_fet;
    float ah, ah_charged, wh, wh_charged;
    float distance, distance_abs;
    bool released;            // motor output off (coasting)
    bool voltage_saturated;   // current loop out of voltage headroom
    float torque_nm;          // at the wheel
} McState;

// ---------------------------------------------------------------- the IMU

typedef enum { SIM_AHRS_MADGWICK = 0, SIM_AHRS_MAHONY = 1 } SimAhrsMode;

typedef struct {
    SimAhrsMode mode;
    float madgwick_beta;
    float rot_roll, rot_pitch, rot_yaw;  // deg, like the VESC Tool IMU rotation fields
    float accel_offsets[3], gyro_offsets[3];
    float accel_lowpass_hz[3], gyro_lowpass_hz;  // 0 = off (bldc default)
    // Sensor imperfections
    float gyro_noise_dps;     // white noise std per sample
    float accel_noise_g;
    float gyro_bias_dps[3];
    float vibration_g_per_kerpm;  // extra accel noise proportional to |erpm|/1000
    uint32_t seed;
} FakeImuConfig;

// One raw IMU sample, as the sensor chip gives it (the board frame the sensor sits in)
typedef struct {
    float acc[3];    // [g], noise included
    float gyro[3];   // [deg/s], noise and bias included
    float still[3];  // where gravity alone is, no noise [g] (the firmware reseeds its attitude
                     // filter from it after the board moved in an instant: fake_imu_teleported)
    float dt;        // [s] since the last sample
    int teleported;  // the board moved or turned in an instant since the last sample
} FwImuIn;

// ---------------------------------------------------------------- the LEDs, Refloat's live data

#define SIM_LED_STRIPS 3  // Refloat's three: the status bar, the front and the rear light bar
#define SIM_LED_MAX 64
enum { SIM_LED_STATUS = 0, SIM_LED_FRONT = 1, SIM_LED_REAR = 2 };

typedef struct {
    bool configured;  // Refloat drives strips (hardware.leds.mode Internal, at its last boot)
    uint64_t paints;
    // by strip (SIM_LED_STATUS / FRONT / REAR, not their order on the chain); 0 LEDs: not fitted
    int count[SIM_LED_STRIPS];
    float brightness[SIM_LED_STRIPS];
    // 0x00RRGGBB as the strip shows it: Refloat's colour (brightness already in it), its white
    // channel added in on an RGBW strip (GRBW / WRGB) and dropped on an RGB one, as the LEDs do
    uint32_t rgb[SIM_LED_STRIPS][SIM_LED_MAX];
} SimLeds;

typedef struct {
    bool valid;
    float balance_current;  // A, what the balance loop requests
    float balance_pitch;    // deg, Refloat's balance-filter pitch (its sign: + = nose up)
    float roll;
    int state;              // Float-compatible state code (see sim_rtdata_state_name)
    int sat;                // setpoint adjustment type (centering, tiltback duty/HV/LV/temp...)
    int switch_state;       // 0 off, 1 half, 2 both
    int beep_reason;
    float adc1, adc2;
    float setpoint, atr, brake_tilt, torque_tilt, turn_tilt, remote;
    float pitch;            // deg, firmware IMU pitch
    float filt_current, accel_diff, booster, dir_current;
} SimRtData;

// ---------------------------------------------------------------- the register block

typedef enum {
    SIM_CMD_NONE = 0,  // released / coasting
    SIM_CMD_CURRENT,
    SIM_CMD_BRAKE_CURRENT,
    SIM_CMD_DUTY,
} SimCmdMode;

// The register block (see the top of this file)
typedef struct {
    // ---- IMU (what bldc's imu.c would provide) ----
    float acc[3];   // processed accel [g], board frame
    float gyro[3];  // processed gyro [deg/s] (imu_get_gyro); callback gets rad/s
    float mag[3];
    float rpy[3];   // bldc AHRS roll, pitch, yaw [rad]
    float q[4];     // bldc AHRS quaternion w,x,y,z
    bool imu_startup_done;
    unsigned imu_reseeds;   // the attitude filter reseeded after a board moved in an instant (fake_imu.c)
    int imu_sample_rate_hz;

    // ---- footpads ----
    float adc1, adc2;  // volts

    // ---- a remote's receiver (an e-skate remote on the VESC's UART, or its PPM input): what
    // Refloat's Remote Tilt and Remote Throttle read (inputtilt_remote_type picks which) ----
    bool remote_on;     // a remote is being heard (false, the default: none)
    float remote_js_y;  // its throttle, -1..1 (UART: remote_state.js_y; PPM: the decoded pulse)

    // ---- motor telemetry ----
    float erpm, speed_mps, distance_m, distance_abs_m;
    float duty_now;
    float i_motor_filtered, i_motor_dir_filtered;
    float i_in, i_in_filtered;
    float v_in;
    float foc_id;
    float temp_fet, temp_motor;
    float amp_hours, amp_hours_charged, watt_hours, watt_hours_charged;
    float battery_level;
    int32_t fault;  // bldc's mc_fault_code (0: none)

    // ---- motor / app config (subset of mc_configuration Refloat reads) ----
    float l_current_max, l_current_min;  // min is negative, as in bldc
    float l_in_current_max, l_in_current_min;
    float l_max_duty;
    float l_temp_fet_start, l_temp_motor_start;
    float foc_motor_flux_linkage;
    int si_battery_cells, si_motor_poles;
    float imu_mahony_kp, imu_mahony_ki, imu_accel_confidence_decay;

    // ---- outputs from Refloat ----
    SimCmdMode cmd_mode;
    float cmd_value;          // A for current modes, duty for SIM_CMD_DUTY
    float cmd_off_delay_s;
    uint64_t cmd_off_delay_set_us;  // bldc counts the off-delay down from when it was set
    uint64_t cmd_time_us;     // when the last command arrived
    uint64_t cmd_count;
    uint64_t timeout_resets;
    float tone_freq[4], tone_voltage[4];
    bool output_disabled;

    // ---- the motor controller and the motor it drives (motor_model.c: the firmware's side; the
    // game sets the config and reads the state, motor.c) ----
    McConf mc_conf;
    McState mc;

    // ---- the firmware's, published with every call's result (fw_api.c) ----
    uint64_t now_us;         // its clock (between calls the game moves it on itself, sim_core.c)
    uint64_t next_wake_us;   // when its next thread is due (UINT64_MAX: none)
    float probe_pitch_deg;   // the shadow balance filter's pitch (port/refloat_probe.c)
    bool has_imu_cb;         // Refloat registered its IMU callback
    int threads, threads_alive;
    bool quiet;  // suppress Refloat's printf output (the game sets it)
} SimRegs;

// ---------------------------------------------------------------- the calls

void fw_reset(void);                         // power off: the board's defaults, the clock at 0
void fw_imu_init(const FakeImuConfig *cfg);  // the firmware's IMU settings (bldc imu.c)
bool fw_boot(void);                          // power on: Refloat starts (and package.lisp runs)
void fw_advance(double t_us);                // run the firmware's threads up to t_us
void fw_imu_sample(const FwImuIn *in);       // one IMU sample: filter it, hand it to Refloat
void fw_shutdown(void);                      // Refloat stops

// The motor controller and motor (motor_model.c), on the register block's mc_conf / mc
void fw_motor_defaults(McConf *out);
void fw_motor_init(void);                    // from mc_conf: a fresh motor and battery
void fw_motor_conf_changed(void);            // mc_conf edited: the limits Refloat reads follow
float fw_motor_step(float wheel_omega, float dt);  // -> the torque on the wheel [Nm]

void fw_probe_init(float imu_rate_hz);       // the shadow balance filter follows the config
void fw_leds_run_on(float dt);               // the LEDs alone, the rest held (sim_leds.h)
void fw_leds(SimLeds *out);                  // the LEDs as Refloat last painted them
bool fw_rtdata(SimRtData *out);              // Refloat's live data (its GET_RTDATA reply)
const char *fw_rtdata_state_name(int state);
const char *fw_rtdata_sat_name(int sat);

// Refloat's config, the way VESC Tool reaches it (port/refloat_tune.c)
bool fw_refloat_set(const char *assignment);
float fw_refloat_get(const char *name);
int fw_refloat_set_many(const char *lines);
const char *fw_refloat_json(bool defaults);
int fw_cfg_xml(uint8_t *out, int cap);       // the compressed settings XML; its full length
bool fw_refloat_seed_board(void);            // a first boot: flash with the board's LED strips
void fw_eeprom_clear(void);                  // wipe the flash: Refloat boots on its stock tune

#ifndef __EMSCRIPTEN__
// Native only. The game's copy of the register block, which every call copies in and out (in the
// browser the page does that: fw_link.js); before any other call.
void fw_link_regs(SimRegs *regs);
// The self test (host_main.c) and the VESC Tool bridge (sim_vesc.c, server.py)
int fw_cfg_roundtrip(void);  // Refloat's config out and back in -> its length (-1: failed)
int fw_vesc_cfg_get(int is_default, uint8_t *out, int cap);
int fw_vesc_cfg_set(const uint8_t *data, int len);
void fw_vesc_app_data(const uint8_t *data, int len);
void fw_vesc_enable(int on);
int fw_vesc_outbox_pop(uint8_t *out, int cap);
int fw_vesc_log_pop(char *out, int cap);
#endif

// In the browser each of these is one call into refloat.wasm's fw_dispatch() (fw_client.c on the
// game's side, fw_api.c on the firmware's), with its arguments and result copied between the two
// modules' memories by web/wasm_sim.js.
enum {
    FW_OP_RESET = 1, FW_OP_IMU_INIT, FW_OP_BOOT, FW_OP_ADVANCE, FW_OP_IMU_SAMPLE, FW_OP_SHUTDOWN,
    FW_OP_PROBE_INIT, FW_OP_LEDS_RUN_ON, FW_OP_LEDS, FW_OP_RTDATA, FW_OP_STATE_NAME, FW_OP_SAT_NAME,
    FW_OP_SET, FW_OP_GET, FW_OP_SET_MANY, FW_OP_JSON, FW_OP_CFG_XML, FW_OP_SEED_BOARD,
    FW_OP_EEPROM_CLEAR, FW_OP_MOTOR_DEFAULTS, FW_OP_MOTOR_INIT, FW_OP_MOTOR_CONF_CHANGED,
    FW_OP_MOTOR_STEP,
};
#define FW_IO_IN 32768    // bytes in (a call's argument)
#define FW_IO_OUT 98304   // bytes out (its result: the settings XML is the biggest)

#endif
