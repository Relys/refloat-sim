// SPDX-License-Identifier: GPL-3.0-or-later
// Shim so bldc's imu/ahrs.c and util/digital_filter.c compile on the host without
// pulling in ChibiOS. Only provides what those files need from conf_general.h/datatypes.h.
// ATTITUDE_INFO is copied verbatim from bldc/datatypes.h (GPLv3, Benjamin Vedder).
#ifndef SIM_BLDC_CONF_GENERAL_SHIM_H
#define SIM_BLDC_CONF_GENERAL_SHIM_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef IS_VESC_LIB
// Sim code also sees vesc_c_if.h, which defines the identical ATTITUDE_INFO.
#include "vesc_c_if.h"
#else
typedef struct {
	float q0;
	float q1;
	float q2;
	float q3;
	float integralFBx;
	float integralFBy;
	float integralFBz;
	float accMagP;
	int initialUpdateDone;

	// Parameters
	float acc_confidence_decay;
	float kp;
	float ki;
	float beta;
} ATTITUDE_INFO;
#endif

#endif
