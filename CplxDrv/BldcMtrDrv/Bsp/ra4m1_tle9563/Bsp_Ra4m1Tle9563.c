/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c
 * @brief   BSP wiring for Arduino UNO R4 Minima (RA4M1) + Infineon TLE9563-3QX
 *          BLDC shield. Defaults to 3-pin SW_XOR + synchronous 16 kHz BEMF
 *          sampling because D5/D6/D7 (P102/P106/P107) have no ICU IRQ channels.
 */

#include "Bsp_Board.h"
#include "Bsp_Ra4m1Pins.h"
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
static Discrete_GateDrv_t g_bsp_discrete;

static const Discrete_GateDrvCfg_t k_bsp_discrete_cfg =
{
    1000,                 /* Uni Vref = 1000 mV */
    2500,                 /* Bi  Vref = 2500 mV */
    BSP_SHUNT_MOHM,
    BSP_CSA_VOS_MV,
    BSP_CSA_INIT_GAIN_VV,
    1U                    /* Active-low fault pin */
};
#else
static TLE956x_Adapter_t g_bsp_tle956x;

TLE956x_Drv_t *Bsp_Ra4m1_GetTle956xDrv(void)
{
    return TLE956x_Adapter_GetDriver(&g_bsp_tle956x);
}

static const TLE956x_AdapterCfg_t k_bsp_tle956x_cfg =
{
    BSP_TLE9563_VCC1_MV,
    BSP_SHUNT_MOHM,
    BSP_CSA_VOS_MV,
    BSP_CSA_INIT_GAIN_VV,
    GATEDRV_CSA_UNIDIRECTIONAL,
    1U, /* 6-PWM inputs */
    TLE956X_VARIANT_AUTO,
    0U, 0U, 0U,
    TLE956X_VDS_TH_400MV, TLE956X_VDS_TH_400MV, TLE956X_VDS_FILT_6US,
    TLE956X_CSA_CAP_2NF, TLE956X_CSA_OC_TH4,
    TLE956X_WD_TIMEOUT, TLE956X_WD_500MS,
    0U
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
#ifdef BLDCMTRDRV_USE_HW_XOR_1PIN
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_HW_XOR);
#else
    /* UNO R4 Minima + TLE956x shield provides 3 individual BEMF pins (D5/D6/D7). */
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
#endif
#ifdef BLDCMTRDRV_USE_EXT_IRQ_BEMF_SAMPLE
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_EXT_IRQ);
#else
    /* D5/D6/D7 (P102/P106/P107) have no ICU IRQ lines -> sample in 16 kHz PWM ISR. */
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
#endif
    /* Initialize ADC0 BEFORE starting 16 kHz PWM ISR (which triggers ADC scans). */
    if ((st = BldcMtrDrv_Hal_Tmr_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Adc_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Pwm_Init())  != HAL_OK) { return st; }
    if ((st = BldcMtrDrv_Hal_Wdog_Init()) != HAL_OK) { return st; }

    p_cal_out->vadc_ref_mV    = BSP_ADC_REF_MV;
    p_cal_out->adc_counts_max = BSP_ADC_COUNTS_MAX;
    p_cal_out->vbus_div_num   = BSP_VBUS_DIV_NUM;
    p_cal_out->vbus_div_den   = BSP_VBUS_DIV_DEN;

#ifdef BLDCMTRDRV_USE_DISCRETE_GATEDRV
    *p_gatedrv_out = Discrete_GateDrv_Create(&g_bsp_discrete, &k_bsp_discrete_cfg);
    return p_gatedrv_out->p_ops->set_csa_config(p_gatedrv_out->p_ctx,
                                                k_bsp_discrete_cfg.fixed_gain_vv,
                                                GATEDRV_CSA_UNIDIRECTIONAL,
                                                p_cal_out);
#else
    *p_gatedrv_out = TLE956x_Adapter_Create(&g_bsp_tle956x, &k_bsp_tle956x_cfg);
    return TLE956x_Adapter_ComputeCal(&k_bsp_tle956x_cfg,
                                      k_bsp_tle956x_cfg.init_gain_vv,
                                      k_bsp_tle956x_cfg.init_csa_dir,
                                      p_cal_out);
#endif
}
