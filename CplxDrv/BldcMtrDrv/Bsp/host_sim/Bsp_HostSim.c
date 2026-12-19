/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c
 * @brief   Host PC simulation BSP supporting TLE9563 or Discrete GateDrv.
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
#include "TLE956x_Adapter.h"
#endif
#include <stddef.h>

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
static Discrete_GateDrv_t g_sim_discrete;

static const Discrete_GateDrvCfg_t k_sim_discrete_cfg =
{
    1000, /* Uni Vref = 1000 mV */
    2500, /* Bi  Vref = 2500 mV */
    10,   /* 10 mOhm shunt */
    0,
    20U,  /* Fixed 20 V/V op-amp */
    1U    /* Active-low fault pin */
};
#else
static TLE956x_Adapter_t g_sim_tle956x;

static const TLE956x_AdapterCfg_t k_sim_tle956x_cfg =
{
    5000, /* VCC1 = 5000 mV */
    10,   /* 10 mOhm shunt */
    0,    /* Vos = 0 mV */
    20U,  /* 20 V/V initial gain */
    GATEDRV_CSA_UNIDIRECTIONAL,
    1U,
    TLE956X_VARIANT_AUTO,
    0U, 0U, 0U,
    TLE956X_VDS_TH_400MV, TLE956X_VDS_TH_400MV, TLE956X_VDS_FILT_6US,
    TLE956X_CSA_CAP_2NF, TLE956X_CSA_OC_TH4,
    TLE956X_WD_TIMEOUT, TLE956X_WD_500MS,
    0U
};
#endif

/**
 * @brief  Initialize host-simulation HAL peripherals, configure BEMF sensing
 *         modes, and populate the simulated GateDrv_If_t and Sense_Cal_t.
 * @param[out] p_gatedrv_out  Receives the bound TLE956x or discrete GateDrv_If_t.
 * @param[out] p_cal_out      Receives the simulated 3.3 V ADC, 11:1 VBUS divider,
 *                            and 10 mOhm / 20 V/V CSA calibration parameters.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL pointers, or HAL error.
 */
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

    /* Simulated 12-bit 3.3 V ADC with 11:1 VBUS resistor divider:
     *   V_bus_mV = (raw * 3300 / 4095) * (11 / 1), full-scale = 36.3 V. */
    p_cal_out->vadc_ref_mV    = 3300;
    p_cal_out->adc_counts_max = 4095U;
    p_cal_out->vbus_div_num   = 11U;
    p_cal_out->vbus_div_den   = 1U;

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
    *p_gatedrv_out = Discrete_GateDrv_Create(&g_sim_discrete, &k_sim_discrete_cfg);
    return k_sim_discrete_cfg.shunt_mOhm > 0
         ? p_gatedrv_out->p_ops->set_csa_config(p_gatedrv_out->p_ctx,
                                                k_sim_discrete_cfg.fixed_gain_vv,
                                                GATEDRV_CSA_UNIDIRECTIONAL,
                                                p_cal_out)
         : HAL_ERR_PARAM;
#else
    *p_gatedrv_out = TLE956x_Adapter_Create(&g_sim_tle956x, &k_sim_tle956x_cfg);
    return TLE956x_Adapter_ComputeCal(&k_sim_tle956x_cfg,
                                      k_sim_tle956x_cfg.init_gain_vv,
                                      k_sim_tle956x_cfg.init_csa_dir,
                                      p_cal_out);
#endif
}
