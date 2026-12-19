/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.h
 * @brief   Reference non-SPI discrete MOSFET gate-driver adapter implementing
 *          GateDrv_If_t. Demonstrates drop-in SBC swapability without modifying
 *          Core/Mtr or Core/Sense.
 */

#ifndef DRIVERS_GATEDRV_DISCRETE_GATEDRV_H
#define DRIVERS_GATEDRV_DISCRETE_GATEDRV_H

#include "gatedrv_if.h"

/** Static board parameters for a discrete gate driver + external op-amp CSA. */
typedef struct
{
    int32_t  csa_vref_uni_mV;  /**< Bias voltage in unidirectional mode (mV) */
    int32_t  csa_vref_bi_mV;   /**< Bias voltage in bidirectional mode (mV)  */
    int32_t  shunt_mOhm;       /**< Shunt resistance in mOhm                 */
    int32_t  vos_mV;           /**< Signed amplifier offset in mV            */
    uint8_t  fixed_gain_vv;    /**< Fixed hardware op-amp gain (V/V)         */
    uint8_t  fault_active_low; /**< Non-zero if fault pin is active-low      */
} Discrete_GateDrvCfg_t;

/** Instance context for the discrete gate-driver adapter. */
typedef struct
{
    Discrete_GateDrvCfg_t cfg;
    uint8_t               stage_enabled;
} Discrete_GateDrv_t;

/**
 * @brief  Bind board configuration into a discrete gate-driver instance and
 *         return a generic GateDrv_If_t vtable handle for Mtr_Init().
 * @param[out] p_ctx  Pointer to caller-allocated Discrete_GateDrv_t instance.
 * @param[in]  p_cfg  Pointer to static board electrical & fault-pin configuration.
 * @return     Initialized GateDrv_If_t handle (NULL fields if arguments are NULL).
 */
GateDrv_If_t Discrete_GateDrv_Create(Discrete_GateDrv_t *p_ctx,
                                     const Discrete_GateDrvCfg_t *p_cfg);

#endif /* DRIVERS_GATEDRV_DISCRETE_GATEDRV_H */
