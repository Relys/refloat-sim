// SPDX-License-Identifier: GPL-3.0-or-later
// Host stand-in for vesc_pkg_lib/st_types.h: only the opaque STM32 peripheral
// types that led_driver.h names. The simulator never touches these registers.
#ifndef ST_TYPES_H
#define ST_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef struct TIM_TypeDef TIM_TypeDef;
typedef struct DMA_Stream_TypeDef DMA_Stream_TypeDef;

#endif
