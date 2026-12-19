/**
 * @file    Rte/Rte_Type.h
 * @brief   AUTOSAR Classic Platform standard types and application/port data
 *          types shared across the RTE boundary between App/, CplxDrv/, and Bsw/.
 *          Pure ISO C99, fixed-point / integer only (zero floating-point).
 */

#ifndef RTE_RTE_TYPE_H
#define RTE_RTE_TYPE_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * AUTOSAR Standard Return & Compiler Abstraction Macros
 * -------------------------------------------------------------------------- */
/** Standard AUTOSAR return code type (E_OK / E_NOT_OK / RTE_E_*). */
typedef uint8_t Std_ReturnType;

#ifndef E_OK
#define E_OK                        ((Std_ReturnType)0x00U) /**< Generic success return code      */
#endif

#ifndef E_NOT_OK
#define E_NOT_OK                    ((Std_ReturnType)0x01U) /**< Generic failure return code      */
#endif

#ifndef RTE_E_OK
#define RTE_E_OK                    ((Std_ReturnType)0x00U) /**< RTE operation succeeded          */
#endif

#ifndef RTE_E_INVALID
#define RTE_E_INVALID               ((Std_ReturnType)0x01U) /**< Invalid argument (e.g. NULL ptr) */
#endif

/* Compiler memory-class abstraction macros (flat memory model on Cortex-M / Host) */
#ifndef FUNC
#define FUNC(rettype, memclass)     rettype
#endif

#ifndef P2VAR
#define P2VAR(ptrtype, memclass, ptrclass)      ptrtype *
#endif

#ifndef P2CONST
#define P2CONST(ptrtype, memclass, ptrclass)    const ptrtype *
#endif

/* --------------------------------------------------------------------------
 * Application & Complex Driver Port Data Types (Sender-Receiver)
 * -------------------------------------------------------------------------- */

/** Motor rotation direction over RTE. */
typedef uint8_t Rte_MotorDir_t;
#define RTE_MOTOR_DIR_FORWARD       ((Rte_MotorDir_t)0U)
#define RTE_MOTOR_DIR_REVERSE       ((Rte_MotorDir_t)1U)

/** Motor state machine enumeration mirrored over RTE (matches Mtr_State_t). */
typedef uint8_t Rte_MotorState_t;
#define RTE_MTR_STATE_STANDSTILL    ((Rte_MotorState_t)0U)
#define RTE_MTR_STATE_IPD           ((Rte_MotorState_t)1U)
#define RTE_MTR_STATE_ALIGN         ((Rte_MotorState_t)2U)
#define RTE_MTR_STATE_OPEN_LOOP     ((Rte_MotorState_t)3U)
#define RTE_MTR_STATE_RUNNING       ((Rte_MotorState_t)4U)
#define RTE_MTR_STATE_STALL         ((Rte_MotorState_t)5U)
#define RTE_MTR_STATE_FAULT         ((Rte_MotorState_t)6U)

/** Upper-layer speed target request (App input port). */
typedef struct
{
    uint16_t       target_rpm;      /**< Target mechanical speed [0..8000 RPM] (0 = stop) */
    Rte_MotorDir_t direction;       /**< RTE_MOTOR_DIR_FORWARD / REVERSE                  */
} Rte_SpeedTarget_t;

/** Motor command sent from App/SpeedController to CplxDrv/BldcMtrDrv. */
typedef struct
{
    uint16_t       duty_permille;   /**< Duty command [0..1000] (0.1% res)     */
    Rte_MotorDir_t direction;       /**< Requested rotation direction          */
    uint8_t        clear_fault;     /**< 1 = request fault clear               */
} Rte_MotorCmd_t;

/** Motor feedback published by CplxDrv/BldcMtrDrv to App/SpeedController. */
typedef struct
{
    uint16_t         speed_rpm;     /**< Measured mechanical speed [RPM]       */
    int32_t          current_mA;    /**< Measured phase/shunt current [mA]     */
    uint32_t         vbus_mV;       /**< Measured DC bus voltage [mV]          */
    Rte_MotorState_t state;         /**< Active motor FSM state [0..6]         */
    uint16_t         fault_flags;   /**< Active generic fault bitmask          */
} Rte_MotorFeedback_t;

/** Diagnostic telemetry published by App/SpeedController. */
typedef struct
{
    int16_t  error_rpm;             /**< Speed error (target - measured) [RPM] */
    uint16_t output_duty_permille;  /**< Computed PI duty output [0..1000]     */
    uint8_t  saturated;             /**< 1 = anti-windup saturation active     */
} Rte_SpeedCtrlDiag_t;

#endif /* RTE_RTE_TYPE_H */
