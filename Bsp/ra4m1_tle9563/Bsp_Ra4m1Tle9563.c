/**
 * @file    Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c
 * @brief   BSP wiring for Arduino UNO R4 Minima (RA4M1) + Infineon TLE9563-3QX
 *          BLDC shield. Defaults to 3-pin SW_XOR + synchronous 16 kHz BEMF
 *          sampling because D5/D6/D7 (P102/P106/P107) have no ICU IRQ channels.
 */

#include "../Bsp_Board.h"
#include "Bsp_Ra4m1Pins.h"
#include "../../Interfaces/hal_adc.h"
#include "../../Interfaces/hal_gpio.h"
#include "../../Interfaces/hal_pwm.h"
#include "../../Interfaces/hal_tmr.h"
#include "../../Interfaces/hal_wdog.h"
#include "../../Drivers/GateDrv/tle9563/TLE9563_Adapter.h"
#include <stddef.h>

static TLE9563_Adapter_t g_bsp_tle9563;

static const TLE9563_AdapterCfg_t k_bsp_tle9563_cfg =
{
    BSP_TLE9563_VCC1_MV,
    BSP_SHUNT_MOHM,
    BSP_CSA_VOS_MV,
    BSP_CSA_INIT_GAIN_VV,
    GATEDRV_CSA_UNIDIRECTIONAL,
    1U /* 6-PWM inputs */
};

Hal_Status_t Bsp_Init(GateDrv_If_t *p_gatedrv_out, Sense_Cal_t *p_cal_out)
{
    Hal_Status_t st;

    if ((p_gatedrv_out == NULL) || (p_cal_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    if ((st = Hal_Gpio_Init()) != HAL_OK) { return st; }
#ifdef BLDCMTRDRV_USE_HW_XOR_1PIN
    Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_HW_XOR);
#else
    /* UNO R4 Minima + TLE956x shield provides 3 individual BEMF pins (D5/D6/D7). */
    Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
#endif
#ifdef BLDCMTRDRV_USE_EXT_IRQ_BEMF_SAMPLE
    Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_EXT_IRQ);
#else
    /* D5/D6/D7 (P102/P106/P107) have no ICU IRQ lines -> sample in 16 kHz PWM ISR. */
    Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
#endif
    /* Initialize ADC0 BEFORE starting 16 kHz PWM ISR (which triggers ADC scans). */
    if ((st = Hal_Tmr_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Adc_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Pwm_Init())  != HAL_OK) { return st; }
    if ((st = Hal_Wdog_Init()) != HAL_OK) { return st; }

    *p_gatedrv_out = TLE9563_Adapter_Create(&g_bsp_tle9563, &k_bsp_tle9563_cfg);

    p_cal_out->vadc_ref_mV    = BSP_ADC_REF_MV;
    p_cal_out->adc_counts_max = BSP_ADC_COUNTS_MAX;
    p_cal_out->vbus_div_num   = BSP_VBUS_DIV_NUM;
    p_cal_out->vbus_div_den   = BSP_VBUS_DIV_DEN;

    return TLE9563_Adapter_ComputeCal(&k_bsp_tle9563_cfg,
                                      k_bsp_tle9563_cfg.init_gain_vv,
                                      k_bsp_tle9563_cfg.init_csa_dir,
                                      p_cal_out);
}
