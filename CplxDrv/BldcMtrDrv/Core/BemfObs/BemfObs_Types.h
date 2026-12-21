/**
 * @file    Core/BemfObs/BemfObs_Types.h
 * @brief   Platform type adapter for the hardware-agnostic BemfObs v2.0 module.
 *          Maps AUTOSAR-style fixed-width types onto ISO C99 <stdint.h> (or
 *          Std_Types.h when BEMFOBS_USE_STD_TYPES == 1).
 *          Zero MCU or SBC dependencies.
 */

#ifndef CORE_BEMFOBS_TYPES_H
#define CORE_BEMFOBS_TYPES_H

#include <stddef.h>
#include "BemfObs_Cfg.h"

#if (BEMFOBS_USE_STD_TYPES == 1)
#include "Std_Types.h"
#else
#include <stdint.h>
typedef uint8_t  uint8;
typedef int16_t  sint16;
typedef uint16_t uint16;
typedef int32_t  sint32;
typedef uint32_t uint32;
typedef uint8_t  boolean;
#ifndef TRUE
#define TRUE  ((boolean)1U)
#endif
#ifndef FALSE
#define FALSE ((boolean)0U)
#endif
#endif

/* Compile-time check: sint32 must be exactly 32 bits. */
typedef char BemfObs_Sint32SizeCheck[(sizeof(sint32) == 4U) ? 1 : -1];

#endif /* CORE_BEMFOBS_TYPES_H */
