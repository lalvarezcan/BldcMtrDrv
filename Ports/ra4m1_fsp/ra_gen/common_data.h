/**
 * @file    Ports/ra4m1_fsp/ra_gen/common_data.h
 * @brief   Common FSP IOPORT and ICU external IRQ declarations for RA4M1.
 */

#ifndef COMMON_DATA_H_
#define COMMON_DATA_H_

#include <stdint.h>
#include "bsp_api.h"
#include "r_ioport.h"
#include "r_icu.h"
#include "r_external_irq_api.h"

FSP_HEADER

extern const ioport_cfg_t       g_bsp_pin_cfg;
extern ioport_instance_ctrl_t   g_ioport_ctrl;
extern const ioport_instance_t  g_ioport;

/* TLE9563 INTN external fault interrupt on D2 (P105 / ICU IRQ0) */
extern icu_instance_ctrl_t           g_external_irq_intn_ctrl;
extern const external_irq_cfg_t      g_external_irq_intn_cfg;
extern const external_irq_instance_t g_external_irq_intn;

void intn_fault_callback(external_irq_callback_args_t *p_args);

FSP_FOOTER

#endif /* COMMON_DATA_H_ */
