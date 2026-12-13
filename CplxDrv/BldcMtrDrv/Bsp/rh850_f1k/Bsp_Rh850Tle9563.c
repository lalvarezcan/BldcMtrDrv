/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/rh850_f1k/Bsp_Rh850Tle9563.c
 * @brief   BSP wiring for Renesas RH850/F1K + Infineon TLE9563-3QX ECU board.
 */

#include "Bsp_Board.h"
#include "BldcMtrDrv_Hal_adc.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include "BldcMtrDrv_Hal_wdog.h"
#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
#include "Discrete_GateDrv.h"
#else
#include "TLE9563_Adapter.h"
#endif
#include <stddef.h>

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
static Discrete_GateDrv_t g_rh850_discrete;

static const Discrete_GateDrvCfg_t k_rh850_discrete_cfg =
{
    1000, /* Uni Vref = 1000 mV */
    2500, /* Bi  Vref = 2500 mV */
    10,   /* 10 mOhm shunt */
    0,    /* Vos = 0 mV */
    40U,  /* Fixed 40 V/V op-amp */
    1U    /* Active-low fault pin */
};
#else
static TLE9563_Adapter_t g_rh850_tle9563;

static const TLE9563_AdapterCfg_t k_rh850_tle9563_cfg =
{
    5000, /* VCC1 = 5.0 V */
    10,   /* 10 mOhm shunt */
    0,    /* Vos = 0 mV */
    40U,  /* 40 V/V initial gain (matches legacy RH850 ECU setup) */
    GATEDRV_CSA_UNIDIRECTIONAL,
    1U    /* 6-PWM inputs */
};
#endif

Hal_Status_t Bsp_Init(GateDrv_If_t *p_gatedrv_out, Sense_Cal_t *p_cal_out)
{
    Hal_Status_t st;

    if ((p_gatedrv_out == NULL) || (p_cal_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    if ((st = BldcMtrDrv_Hal_Gpio_Init()) != HAL_OK) { return st; }
#ifdef BLDCMTRDRV_USE_SW_XOR_3PIN
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
#else
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_HW_XOR);
#endif
#ifdef BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
#else
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_EXT_IRQ);
#endif
    if ((st = BldcMtrDrv_Hal_Tmr_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Pwm_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Adc_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Wdog_Init()) != HAL_OK) { return st; }

    /* Assert ECU gate-driver enable line (formerly direct PORT8 bit 6 write). */
    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_GATEDRV_EN, 1U);

    p_cal_out->vadc_ref_mV    = 5000; /* RH850 ADCA0 AVREF = 5.0 V */
    p_cal_out->adc_counts_max = 4095U;
    p_cal_out->vbus_div_num   = 11U;
    p_cal_out->vbus_div_den   = 1U;

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
    *p_gatedrv_out = Discrete_GateDrv_Create(&g_rh850_discrete, &k_rh850_discrete_cfg);
    return p_gatedrv_out->p_ops->set_csa_config(p_gatedrv_out->p_ctx,
                                                k_rh850_discrete_cfg.fixed_gain_vv,
                                                GATEDRV_CSA_UNIDIRECTIONAL,
                                                p_cal_out);
#else
    *p_gatedrv_out = TLE9563_Adapter_Create(&g_rh850_tle9563, &k_rh850_tle9563_cfg);
    return TLE9563_Adapter_ComputeCal(&k_rh850_tle9563_cfg,
                                      k_rh850_tle9563_cfg.init_gain_vv,
                                      k_rh850_tle9563_cfg.init_csa_dir,
                                      p_cal_out);
#endif
}
