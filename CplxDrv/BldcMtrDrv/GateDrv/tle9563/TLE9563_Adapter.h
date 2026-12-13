/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE9563_Adapter.h
 * @brief   GateDrv_If_t adapter wrapping the Infineon TLE9563-3QX SBC driver.
 *          Isolates all TLE9563-specific registers, SPI sequences, and CSA
 *          calibration formulas behind the generic GateDrv_If_t contract.
 */

#ifndef DRIVERS_GATEDRV_TLE9563_ADAPTER_H
#define DRIVERS_GATEDRV_TLE9563_ADAPTER_H

#include "gatedrv_if.h"

/** Static board-level electrical parameters for the TLE9563 instance. */
typedef struct
{
    int32_t          vcc1_mV;        /**< TLE9563 VCC1 supply in mV (e.g. 5000) */
    int32_t          shunt_mOhm;     /**< Current-sense shunt in mOhm (e.g. 10) */
    int32_t          vos_mV;         /**< Signed CSA input offset in mV         */
    uint8_t          init_gain_vv;   /**< Initial CSA gain: 10, 20, 40, or 60   */
    GateDrv_CsaDir_t init_csa_dir;   /**< Initial CSA direction (uni/bi)        */
    uint8_t          use_6pwm;       /**< Non-zero = 6-PWM inputs, 0 = 3-PWM    */
} TLE9563_AdapterCfg_t;

/** SUP_STAT fault debouncer thresholds (evaluated every 10 ms in ServiceWatchdog). */
#ifndef TLE9563_SUP_FAULT_MATURE_TH
#define TLE9563_SUP_FAULT_MATURE_TH     (5U)   /**< 50 ms to mature fault    */
#endif
#ifndef TLE9563_SUP_FAULT_DEMATURE_TH
#define TLE9563_SUP_FAULT_DEMATURE_TH   (10U)  /**< 100 ms to demature fault */
#endif
#ifndef TLE9563_SUP_FAULT_PROBE_PERIOD
#define TLE9563_SUP_FAULT_PROBE_PERIOD  (10U)  /**< 100 ms re-probe interval */
#endif

/** Instance context for the TLE9563 gate-driver adapter. */
typedef struct
{
    TLE9563_AdapterCfg_t cfg;
    uint8_t              initialized;
    uint8_t              stage_enabled;
    uint8_t              active_gain_vv;
    GateDrv_CsaDir_t     active_csa_dir;
    /* SUP_STAT maturation / dematuration debouncer state */
    uint8_t              sup_fault_matured;
    uint8_t              sup_mature_cnt;
    uint8_t              sup_demature_cnt;
    uint8_t              sup_probe_cnt;
} TLE9563_Adapter_t;

/**
 * @brief  Bind configuration into a TLE9563 adapter handle and return a
 *         generic GateDrv_If_t interface ready for injection into Mtr_Init().
 */
GateDrv_If_t TLE9563_Adapter_Create(TLE9563_Adapter_t *p_ctx,
                                    const TLE9563_AdapterCfg_t *p_cfg);

/**
 * @brief  Populate Sense_Cal_t for a given TLE9563 CSA gain & direction using
 *         board ADC reference and VBUS divider ratios.
 */
Hal_Status_t TLE9563_Adapter_ComputeCal(const TLE9563_AdapterCfg_t *p_cfg,
                                        uint8_t gain_vv,
                                        GateDrv_CsaDir_t dir,
                                        Sense_Cal_t *p_cal_inout);

#endif /* DRIVERS_GATEDRV_TLE9563_ADAPTER_H */
