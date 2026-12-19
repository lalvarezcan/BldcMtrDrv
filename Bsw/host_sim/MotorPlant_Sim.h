/**
 * @file    Bsw/host_sim/MotorPlant_Sim.h
 * @brief   Host-PC physical plant model of a 6-MOSFET 3-phase inverter
 *          (onsemi NVMFWS2D9N04XM) driving a Maxon EC-i 40 (P/N 339243, 18V 70W)
 *          brushless DC motor for closed-loop Software-in-the-Loop (SIL) tests.
 *
 * @note    This module runs ONLY on the host PC simulator (never compiled for
 *          embedded MCU targets, which remain 100% integer/Q15).
 */

#ifndef PORTS_HOST_SIM_MOTORPLANT_SIM_H
#define PORTS_HOST_SIM_MOTORPLANT_SIM_H

#include "BldcMtrDrv_Hal_types.h"

/** Physical parameters for the 6-MOSFET inverter + BLDC motor plant. */
typedef struct
{
    /* DC bus & shunt (Operating range: 13.5 V .. 24.0 V) */
    double   vbus_V;              /**< DC link voltage (default 18.0 V)         */
    double   r_shunt_Ohm;         /**< Shunt resistor (0.010 Ohm)               */
    double   pwm_freq_Hz;         /**< PWM carrier frequency (16000 Hz)         */

    /* MOSFET parameters (onsemi NVMFWS2D9N04XM) */
    double   mosfet_rds_on_Ohm;   /**< RDS(on) typ = 0.0027 Ohm @ 10V           */
    double   mosfet_vsd_V;        /**< Body diode forward drop = 0.84 V         */
    double   mosfet_td_on_ns;     /**< Turn-on delay = 13.1 ns                  */
    double   mosfet_td_off_ns;    /**< Turn-off delay = 19.8 ns                 */
    double   mosfet_tf_ns;        /**< Fall time = 3.8 ns                       */
    double   vds_ov_thresh_V;     /**< TLE9563 VDS threshold = 0.80 V           */

    /* BLDC Motor parameters (Maxon EC-i 40, P/N 339243, 18 V, 70 W) */
    uint8_t  pole_pairs;          /**< 7 pole pairs                             */
    double   r_pp_Ohm;            /**< Phase-to-phase resistance = 0.367 Ohm    */
    double   l_pp_H;              /**< Phase-to-phase inductance = 0.18e-3 H    */
    double   kt_Nm_per_A;         /**< Torque constant = 0.0167 N*m/A           */
    double   ke_V_per_rads;       /**< Back-EMF constant = 0.0167 V/(rad/s)     */
    double   inertia_kgm2;        /**< Rotor inertia = 24.2e-7 kg*m^2           */
    double   damping_Nms;         /**< Viscous damping = 7.6e-6 N*m*s/rad       */
    double   ipd_saliency;        /**< Magnetic saturation saliency (0.25)      */

    /* BEMF comparator front-end */
    double   comp_phase_shift_deg;/**< Comparator lag 0.0..30.0 deg electrical  */
    double   comp_min_bemf_V;     /**< Minimum BEMF amplitude for valid ZC      */
} MotorPlant_Params_t;

/** Individual MOSFET switching state snapshot (6 devices: HS/LS x A/B/C). */
typedef struct
{
    double  hs_eff_duty[HAL_PWM_PHASE_COUNT]; /**< Effective HS duty (0..1)     */
    double  ls_eff_duty[HAL_PWM_PHASE_COUNT]; /**< Effective inverted LS duty   */
    uint8_t hs_on[HAL_PWM_PHASE_COUNT];       /**< Non-zero if HS actively driven*/
    uint8_t ls_on[HAL_PWM_PHASE_COUNT];       /**< Non-zero if LS actively driven*/
    double  v_leg_V[HAL_PWM_PHASE_COUNT];     /**< Effective phase leg voltage  */
    uint8_t shoot_through_fault;              /**< Non-zero if dead-time violated*/
    uint8_t vds_ov_fault;                     /**< Non-zero if Vds > threshold  */
} Inverter6Fet_State_t;

/** Full physical plant runtime state. */
typedef struct
{
    MotorPlant_Params_t  params;
    Inverter6Fet_State_t inv;

    double   theta_mech_rad;      /**< Mechanical rotor angle (rad)             */
    double   omega_mech_rads;     /**< Mechanical angular speed (rad/s)         */
    double   theta_elec_deg;      /**< Electrical angle [0, 360) deg            */
    double   speed_rpm;           /**< Mechanical speed (RPM)                   */

    double   i_phase_A[3];        /**< Instantaneous phase currents (A)         */
    double   i_shunt_A;           /**< Measured DC-link shunt current (A)       */
    double   bemf_V[3];           /**< Instantaneous 3-phase Back-EMF (V)       */
    double   torque_em_Nm;        /**< Electromagnetic torque (N*m)             */
    double   torque_load_Nm;      /**< External mechanical load torque (N*m)    */

    uint8_t  comp_out[3];         /**< 3 digital BEMF comparator outputs (0/1)  */
    uint8_t  comp_xor;            /**< Physical XOR of comp_out[0..2]           */
    uint8_t  bemf_valid;          /**< Non-zero when |BEMF| >= comp_min_bemf_V  */
} MotorPlant_t;

/**
 * @brief   Populate a MotorPlant_Params_t structure with default physical parameters
 *          matching the Maxon EC-i 40 (P/N 339243) motor and 6x onsemi
 *          NVMFWS2D9N04XM MOSFET inverter stage.
 * @param[out] p_out  Destination parameter structure to populate. Ignored if NULL.
 */
void MotorPlant_GetDefaultParams(MotorPlant_Params_t *p_out);

/**
 * @brief   Initialize the physical motor and inverter plant at mechanical standstill
 *          with a specified starting electrical rotor angle.
 * @param[out] p_plant        Plant state instance to reset and initialize. Ignored if NULL.
 * @param[in]  p_params       Optional custom physical parameters; NULL loads datasheet defaults.
 * @param[in]  init_elec_deg  Initial rotor electrical angle in degrees (wrapped to [0, 360)).
 */
void MotorPlant_Init(MotorPlant_t *p_plant,
                     const MotorPlant_Params_t *p_params,
                     double init_elec_deg);

/**
 * @brief   Set the simulated DC-link bus voltage (nominal 13.5 V to 24.0 V, or
 *          fault-injection levels for OV/UV testing).
 * @param[in,out] p_plant  Plant instance whose bus voltage is updated. Ignored if NULL.
 * @param[in]     vbus_V   New DC-link bus voltage in volts.
 */
void MotorPlant_SetVbusV(MotorPlant_t *p_plant, double vbus_V);

/**
 * @brief   Apply an external resistive mechanical load torque to the rotor shaft
 *          (e.g., for rated-load regulation or locked-rotor stall testing).
 * @param[in,out] p_plant  Plant instance whose load torque is updated. Ignored if NULL.
 * @param[in]     load_Nm  External load torque magnitude in N*m.
 */
void MotorPlant_SetLoadTorqueNm(MotorPlant_t *p_plant, double load_Nm);

/**
 * @brief   Configure simulated analog/RC BEMF comparator phase lag in electrical degrees.
 * @param[in,out] p_plant  Plant instance whose comparator lag is updated. Ignored if NULL.
 * @param[in]     lag_deg  Comparator phase-shift lag in electrical degrees (clamped to [0.0, 30.0]).
 */
void MotorPlant_SetCompPhaseShiftDeg(MotorPlant_t *p_plant, double lag_deg);

/**
 * @brief   Integrate 6-MOSFET inverter and Maxon EC-i 40 electro-mechanical ODEs
 *          forward by one time step dt_s.
 * @param[in,out] p_plant        Plant state instance to advance. Ignored if NULL.
 * @param[in]     hb_mode        Commanded half-bridge mode per phase (FLOAT, PWM, LOW, HIGH).
 * @param[in]     duty_permille  Commanded normalized PWM duty cycle (0..1000) per phase.
 * @param[in]     pwm_mode       Inverter modulation topology (HAL_PWM_MODE_6PWM or HAL_PWM_MODE_3PWM).
 * @param[in]     dead_time_ns   Active complementary dead-time in nanoseconds.
 * @param[in]     stage_en       Non-zero if the gate-driver/SBC power stage is enabled; 0 forces float.
 * @param[in]     dt_s           Integration time step in seconds (must be > 0.0, e.g. 5e-6 s).
 */
void MotorPlant_Step(MotorPlant_t *p_plant,
                     const Hal_HalfBridgeMode_t hb_mode[HAL_PWM_PHASE_COUNT],
                     const uint16_t duty_permille[HAL_PWM_PHASE_COUNT],
                     Hal_PwmMode_t pwm_mode,
                     uint32_t dead_time_ns,
                     uint8_t stage_en,
                     double dt_s);

/**
 * @brief   Convert the simulated DC-link shunt current into a 12-bit raw ADC count
 *          consistent with the firmware's Sense_Cal_t calibration model.
 * @param[in] p_plant  Plant instance providing instantaneous shunt current (i_shunt_A).
 * @param[in] p_cal    ADC/CSA calibration parameters (reference, offset, gain scale).
 * @return  Quantized, saturated 12-bit ADC raw count representing shunt current, or 0 on invalid input.
 */
uint16_t MotorPlant_GetAdcRawCurrent(const MotorPlant_t *p_plant,
                                     const Sense_Cal_t *p_cal);

/**
 * @brief   Convert the simulated DC-link bus voltage into a 12-bit raw ADC count
 *          consistent with the firmware's Sense_Cal_t resistor divider model.
 * @param[in] p_plant  Plant instance providing current DC bus voltage (params.vbus_V).
 * @param[in] p_cal    ADC/divider calibration parameters.
 * @return  Quantized, saturated 12-bit ADC raw count representing VBUS, or 0 on invalid input.
 */
uint16_t MotorPlant_GetAdcRawVbus(const MotorPlant_t *p_plant,
                                  const Sense_Cal_t *p_cal);

#endif /* PORTS_HOST_SIM_MOTORPLANT_SIM_H */
