/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.h
 * @brief   GateDrv_If_t adapter wrapping the clean-room TLE956x SBC driver
 *          (TLE9563-3QX CAN/SWK and TLE9564-QX LIN 2.2).
 */

#ifndef TLE956X_ADAPTER_H
#define TLE956X_ADAPTER_H

#include "gatedrv_if.h"
#include "TLE956x.h"

/** Static board-level electrical & gate-driver profile parameters. */
typedef struct
{
    int32_t            vcc1_mV;        /**< VCC1 supply in mV (e.g. 5000 or 3300) */
    int32_t            shunt_mOhm;     /**< Current-sense shunt in mOhm (e.g. 10) */
    int32_t            vos_mV;         /**< Signed CSA input offset in mV         */
    uint8_t            init_gain_vv;   /**< Initial CSA gain: 10, 20, 40, or 60   */
    GateDrv_CsaDir_t   init_csa_dir;   /**< Initial CSA direction (uni/bi)        */
    uint8_t            use_6pwm;       /**< Non-zero = 6-PWM inputs, 0 = 3-PWM    */

    /* Optional profile overrides (0 selects safe BLDC defaults) */
    TLE956x_Variant_t  variant;        /**< AUTO, TLE9563_5V/3V, or TLE9564_5V/3V */
    uint8_t            gate_chg_step;  /**< 1..63 (0 -> default 63 = 150 mA)      */
    uint8_t            gate_dchg_step; /**< 1..63 (0 -> default 63 = 150 mA)      */
    uint8_t            gate_fw_step;   /**< 1..63 (0 -> default 63 = 150 mA)      */
    TLE956x_VdsTh_t    vds_hs_th;      /**< HS VDS threshold (default 400 mV)     */
    TLE956x_VdsTh_t    vds_ls_th;      /**< LS VDS threshold (default 400 mV)     */
    TLE956x_VdsFilt_t  vds_filt;       /**< VDS filter time (default 6 us)        */
    TLE956x_CsaCap_t   csa_cap;        /**< CSO output cap (default 2.2 nF)       */
    TLE956x_CsaOcTh_t  csa_oc_th;      /**< CSA OC threshold (default TH4)        */
    TLE956x_WdMode_t   wd_mode;        /**< Watchdog mode (default TIMEOUT)       */
    TLE956x_WdPeriod_t wd_period;      /**< Watchdog period (default 500 ms)      */
    uint8_t            use_custom_profile; /**< Non-zero = apply profile fields above */
} TLE956x_AdapterCfg_t;

/** SUP_STAT fault debouncer thresholds (evaluated every 10 ms in ServiceWatchdog). */
#ifndef TLE956X_SUP_FAULT_MATURE_TH
#define TLE956X_SUP_FAULT_MATURE_TH     (5U)   /**< 50 ms to mature fault    */
#endif
#ifndef TLE956X_SUP_FAULT_DEMATURE_TH
#define TLE956X_SUP_FAULT_DEMATURE_TH   (10U)  /**< 100 ms to demature fault */
#endif
#ifndef TLE956X_SUP_FAULT_PROBE_PERIOD
#define TLE956X_SUP_FAULT_PROBE_PERIOD  (10U)  /**< 100 ms re-probe interval */
#endif

/** Instance context for the TLE956x gate-driver adapter. */
typedef struct
{
    TLE956x_AdapterCfg_t cfg;
    TLE956x_Drv_t        drv;
    uint8_t              initialized;
    uint8_t              init_fail_step;
    uint8_t              stage_enabled;
    uint8_t              active_gain_vv;
    GateDrv_CsaDir_t     active_csa_dir;
    /* SUP_STAT maturation / dematuration debouncer state */
    uint8_t              sup_fault_matured;
    uint8_t              sup_mature_cnt;
    uint8_t              sup_demature_cnt;
    uint8_t              sup_probe_cnt;
} TLE956x_Adapter_t;

/**
 * @brief  Bind configuration into a TLE956x adapter handle and return a
 *         generic GateDrv_If_t interface ready for injection into Mtr_Init().
 * @param[out] p_ctx  Pointer to caller-allocated TLE956x_Adapter_t instance.
 * @param[in]  p_cfg  Pointer to static board electrical & gate-driver configuration.
 * @return     Initialized GateDrv_If_t vtable handle (NULL fields on invalid args).
 */
GateDrv_If_t TLE956x_Adapter_Create(TLE956x_Adapter_t *p_ctx,
                                    const TLE956x_AdapterCfg_t *p_cfg);

/**
 * @brief  Populate Sense_Cal_t current-sensing fields for a given TLE956x CSA
 *         gain and direction using the shunt resistance and VCC1 bias model.
 * @param[in]     p_cfg        Board electrical configuration (VCC1, shunt, Vos).
 * @param[in]     gain_vv      CSA gain in V/V (10, 20, 40, or 60).
 * @param[in]     dir          Unidirectional (VCC1/5) or bidirectional (VCC1/2) mode.
 * @param[in,out] p_cal_inout  Calibration structure whose current-sense fields are updated.
 * @return     HAL_OK on success, HAL_ERR_PARAM if pointers are NULL or gain/shunt invalid.
 */
Hal_Status_t TLE956x_Adapter_ComputeCal(const TLE956x_AdapterCfg_t *p_cfg,
                                        uint8_t gain_vv,
                                        GateDrv_CsaDir_t dir,
                                        Sense_Cal_t *p_cal_inout);

/**
 * @brief  Obtain direct pointer to the underlying TLE956x_Drv_t instance
 *         for LIN/CAN control, decoded diagnostics, or shadow inspection.
 * @param[in]  p_ctx  Pointer to initialized TLE956x_Adapter_t instance.
 * @return     Pointer to embedded TLE956x_Drv_t, or NULL if p_ctx is NULL.
 */
TLE956x_Drv_t *TLE956x_Adapter_GetDriver(TLE956x_Adapter_t *p_ctx);

#endif /* TLE956X_ADAPTER_H */
