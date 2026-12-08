/**
 * @file    Bsp/host_sim/Bsp_HostSim.c
 * @brief   Host PC simulation BSP supporting TLE9563 or Discrete GateDrv.
 */

#include "../Bsp_Board.h"
#include "../../Interfaces/hal_adc.h"
#include "../../Interfaces/hal_gpio.h"
#include "../../Interfaces/hal_pwm.h"
#include "../../Interfaces/hal_tmr.h"
#include "../../Interfaces/hal_wdog.h"
#include "../../Drivers/GateDrv/tle9563/TLE9563_Adapter.h"
#include "../../Drivers/GateDrv/discrete/Discrete_GateDrv.h"
#include <stddef.h>

static TLE9563_Adapter_t  g_sim_tle9563;
static Discrete_GateDrv_t g_sim_discrete;

static const TLE9563_AdapterCfg_t k_sim_tle9563_cfg =
{
    5000, /* VCC1 = 5000 mV */
    10,   /* 10 mOhm shunt */
    0,    /* Vos = 0 mV */
    20U,  /* 20 V/V initial gain */
    GATEDRV_CSA_UNIDIRECTIONAL,
    1U
};

static const Discrete_GateDrvCfg_t k_sim_discrete_cfg =
{
    1000, /* Uni Vref = 1000 mV */
    2500, /* Bi  Vref = 2500 mV */
    10,   /* 10 mOhm shunt */
    0,
    20U,  /* Fixed 20 V/V op-amp */
    1U    /* Active-low fault pin */
};

Hal_Status_t Bsp_Init(GateDrv_If_t *p_gatedrv_out, Sense_Cal_t *p_cal_out)
{
    Hal_Status_t st;

    if ((p_gatedrv_out == NULL) || (p_cal_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    if ((st = Hal_Gpio_Init()) != HAL_OK) { return st; }
#ifdef BLDCMTRDRV_USE_SW_XOR_3PIN
    Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
#else
    Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_HW_XOR);
#endif
#ifdef BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE
    Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
#else
    Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_EXT_IRQ);
#endif
    if ((st = Hal_Tmr_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Pwm_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Adc_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Wdog_Init()) != HAL_OK) { return st; }

    p_cal_out->vadc_ref_mV    = 3300;
    p_cal_out->adc_counts_max = 4095U;
    p_cal_out->vbus_div_num   = 11U;
    p_cal_out->vbus_div_den   = 1U;

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
    *p_gatedrv_out = Discrete_GateDrv_Create(&g_sim_discrete, &k_sim_discrete_cfg);
    return g_sim_discrete_cfg.shunt_mOhm > 0
         ? p_gatedrv_out->p_ops->set_csa_config(p_gatedrv_out->p_ctx,
                                                k_sim_discrete_cfg.fixed_gain_vv,
                                                GATEDRV_CSA_UNIDIRECTIONAL,
                                                p_cal_out)
         : HAL_ERR_PARAM;
#else
    (void)g_sim_discrete;
    (void)k_sim_discrete_cfg;
    *p_gatedrv_out = TLE9563_Adapter_Create(&g_sim_tle9563, &k_sim_tle9563_cfg);
    return TLE9563_Adapter_ComputeCal(&k_sim_tle9563_cfg,
                                      k_sim_tle9563_cfg.init_gain_vv,
                                      k_sim_tle9563_cfg.init_csa_dir,
                                      p_cal_out);
#endif
}
