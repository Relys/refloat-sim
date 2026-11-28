// SPDX-License-Identifier: GPL-3.0-or-later
// Force-included into bldc sources (and sim code that uses them): bldc's
// digital_filter.c and Refloat's filters/biquad.c both export biquad_reset(),
// so bldc's filter symbols get a bldc_ prefix to link side by side.
#ifndef SIM_BLDC_RENAME_H
#define SIM_BLDC_RENAME_H

#define biquad_process bldc_biquad_process
#define biquad_config bldc_biquad_config
#define biquad_reset bldc_biquad_reset
#define biquad_seed bldc_biquad_seed
#define Biquad bldc_Biquad
#define BiquadType bldc_BiquadType
#define BQ_LOWPASS BLDC_BQ_LOWPASS
#define BQ_HIGHPASS BLDC_BQ_HIGHPASS

#endif
