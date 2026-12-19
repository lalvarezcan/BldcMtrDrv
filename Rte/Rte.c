/**
 * @file    Rte/Rte.c
 * @brief   AUTOSAR Runtime Environment (RTE) implementation.
 *          Mediates all Sender-Receiver data exchange and Client-Server BSW
 *          service calls between App/SpeedController, CplxDrv/BldcMtrDrv, and Bsw/.
 *          Protects multi-byte signals via HAL critical sections (Exclusive Areas).
 */

#include "Rte.h"
#include "Rte_SpeedController.h"
#include "Rte_BldcMtrDrv.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_wdog.h"
#include <stddef.h>

/* --------------------------------------------------------------------------
 * Live-watch / debugger globals for top-level target speed control
 *   Typed as 32-bit aligned volatile integers so e2 studio / GDB Expressions
 *   displays them as decimal numbers (not char) and avoids 1-byte SWD RMW races.
 * -------------------------------------------------------------------------- */
volatile uint32_t g_rte_target_rpm   = 0U; /**< Commanded target speed [0..8000 RPM] (0 = stop) */
volatile uint32_t g_rte_target_dir   = 0U; /**< 0 = Forward, 1 = Reverse                        */
volatile uint32_t g_rte_clear_fault  = 0U; /**< Write 1 to clear latched motor fault            */

/* --------------------------------------------------------------------------
 * Internal RTE Sender-Receiver Signal Buffers
 *   Protected by Exclusive Area IRQ critical sections against torn multi-byte
 *   reads/writes between 1 ms / 5 ms / 10 ms tasks and debugger accesses.
 * -------------------------------------------------------------------------- */
static Rte_MotorCmd_t      g_rte_motor_cmd;    /**< Buffered App -> CDD motor command       */
static Rte_MotorFeedback_t g_rte_motor_fb;     /**< Buffered CDD -> App motor telemetry     */
static Rte_SpeedCtrlDiag_t g_rte_speed_diag;   /**< Buffered App PI controller diagnostics  */
static uint8_t             g_rte_started = 0U; /**< Lifecycle flag: 1 after Rte_Start()     */

/* --------------------------------------------------------------------------
 * RTE Lifecycle
 * -------------------------------------------------------------------------- */

/**
 * @brief  Reset all RTE Sender-Receiver signal buffers and live-watch targets to safe defaults.
 * @return None.
 */
void Rte_InitBuffers(void)
{
    /* Enter Exclusive Area to initialize all multi-byte buffers atomically */
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();

    g_rte_target_rpm  = 0U;
    g_rte_target_dir  = RTE_MOTOR_DIR_FORWARD;
    g_rte_clear_fault = 0U;

    g_rte_motor_cmd.duty_permille = 0U;
    g_rte_motor_cmd.direction     = RTE_MOTOR_DIR_FORWARD;
    g_rte_motor_cmd.clear_fault   = 0U;

    g_rte_motor_fb.speed_rpm   = 0U;
    g_rte_motor_fb.current_mA  = 0;
    g_rte_motor_fb.vbus_mV     = 0U;
    g_rte_motor_fb.state       = RTE_MTR_STATE_STANDSTILL;
    g_rte_motor_fb.fault_flags = 0U;

    g_rte_speed_diag.error_rpm            = 0;
    g_rte_speed_diag.output_duty_permille = 0U;
    g_rte_speed_diag.saturated            = 0U;

    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Initialize RTE buffers and invoke CDD and Application SW-C Init runnables.
 * @return RTE_E_OK upon completing initialization sequence.
 */
Std_ReturnType Rte_Start(void)
{
    Rte_InitBuffers();

    /* Initialize Complex Device Driver first, then Application SW-C */
    R_BldcMtrDrv_Init();
    R_SpeedController_Init();

    g_rte_started = 1U;
    return RTE_E_OK;
}

/**
 * @brief  Stop the RTE cleanly and zero out commanded speed and duty signals.
 * @return RTE_E_OK upon completing stop sequence.
 */
Std_ReturnType Rte_Stop(void)
{
    /* Atomic Exclusive Area update prevents a concurrent task from reading stale duty */
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_started                 = 0U;
    g_rte_target_rpm              = 0U;
    g_rte_motor_cmd.duty_permille = 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Query whether the RTE lifecycle has been started.
 * @return 1U if Rte_Start() has completed and Rte_Stop() has not been called, 0U otherwise.
 */
uint8_t Rte_IsStarted(void)
{
    return g_rte_started;
}

/* --------------------------------------------------------------------------
 * OS-to-RTE Task Dispatchers
 * -------------------------------------------------------------------------- */

/**
 * @brief  Dispatch the sub-millisecond fast step runnable (50 us) to CplxDrv/BldcMtrDrv.
 * @return None.
 */
void Rte_FastStep(void)
{
    R_BldcMtrDrv_FastStep();
}

/**
 * @brief  Dispatch the 1 ms OS task body to the BLDC Complex Device Driver cyclic runnable.
 * @return None.
 */
void Rte_Task_1ms(void)
{
    R_BldcMtrDrv_Cyclic_1ms();
}

/**
 * @brief  Dispatch the 2 ms OS task body (currently reserved for future runnables).
 * @return None.
 */
void Rte_Task_2ms(void)
{
    /* Reserved periodic RTE task slot */
}

/**
 * @brief  Dispatch the 5 ms OS task body to the App/SpeedController cyclic PI runnable.
 * @return None.
 */
void Rte_Task_5ms(void)
{
    R_SpeedController_Cyclic_5ms();
}

/**
 * @brief  Dispatch the 10 ms OS task body to the Gate Driver / SBC cyclic runnable.
 * @return None.
 */
void Rte_Task_10ms(void)
{
    R_BldcMtrDrv_Cyclic_10ms();
}

/* --------------------------------------------------------------------------
 * Top-Level System / Debugger / Test Helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief  Set the top-level commanded mechanical speed target and rotation direction atomically.
 * @param[in] target_rpm  Target mechanical speed in RPM (0 = stop).
 * @param[in] direction   Rotation direction (0 = forward, non-zero = reverse).
 * @return None.
 */
void Rte_SetSpeedTarget(uint16_t target_rpm, Rte_MotorDir_t direction)
{
    /* Exclusive Area ensures speed and direction update as a coherent pair */
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_target_rpm = target_rpm;
    g_rte_target_dir = (direction != 0U) ? RTE_MOTOR_DIR_REVERSE : RTE_MOTOR_DIR_FORWARD;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Set or clear the one-shot motor fault-clear request flag atomically.
 * @param[in] clear_fault  Non-zero to request a fault clear, 0U to cancel.
 * @return None.
 */
void Rte_RequestClearFault(uint8_t clear_fault)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_clear_fault = (clear_fault != 0U) ? 1U : 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Take an atomic snapshot of the current speed target and direction.
 * @param[out] p_out  Destination struct to populate (ignored if NULL).
 * @return None.
 */
void Rte_GetSpeedTarget(Rte_SpeedTarget_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_out->target_rpm = (uint16_t)g_rte_target_rpm;
    p_out->direction  = (Rte_MotorDir_t)((g_rte_target_dir != 0U)
                                         ? RTE_MOTOR_DIR_REVERSE
                                         : RTE_MOTOR_DIR_FORWARD);
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Take an atomic snapshot of the current RTE motor command buffer.
 * @param[out] p_out  Destination struct to populate (ignored if NULL).
 * @return None.
 */
void Rte_GetMotorCmd(Rte_MotorCmd_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = g_rte_motor_cmd;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Take an atomic snapshot of the latest RTE motor feedback buffer.
 * @param[out] p_out  Destination struct to populate (ignored if NULL).
 * @return None.
 */
void Rte_GetMotorFeedback(Rte_MotorFeedback_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = g_rte_motor_fb;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Take an atomic snapshot of the latest SpeedController diagnostic telemetry.
 * @param[out] p_out  Destination struct to populate (ignored if NULL).
 * @return None.
 */
void Rte_GetSpeedCtrlDiag(Rte_SpeedCtrlDiag_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = g_rte_speed_diag;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/* --------------------------------------------------------------------------
 * Sender-Receiver Port Implementations: App/SpeedController
 * -------------------------------------------------------------------------- */

/**
 * @brief  Read commanded target mechanical speed [RPM] from RP_SpeedTarget.
 * @param[out] p_data  Destination pointer for target speed (saturated to uint16_t max).
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_SpeedTarget_TargetRpm(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    /* Saturate 32-bit debugger live-watch variable before narrowing to uint16_t */
    *p_data = (g_rte_target_rpm > 65535U) ? 65535U : (uint16_t)g_rte_target_rpm;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read commanded rotation direction from RP_SpeedTarget.
 * @param[out] p_data  Destination pointer for normalized direction (FORWARD / REVERSE).
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_SpeedTarget_Direction(Rte_MotorDir_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = (g_rte_target_dir != 0U) ? RTE_MOTOR_DIR_REVERSE : RTE_MOTOR_DIR_FORWARD;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read measured mechanical motor speed [RPM] from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for measured speed [RPM].
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_SpeedRpm(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.speed_rpm;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read active motor FSM state from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for active motor state.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_State(Rte_MotorState_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.state;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read active generic motor fault bitmask from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for fault flags bitmask.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_FaultFlags(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.fault_flags;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write commanded PWM duty in permille [0 .. 1000] to PP_MotorCmd.
 * @param[in] data  Duty cycle command in 0.1% increments.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorCmd_DutyPermille(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_cmd.duty_permille = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write commanded motor rotation direction to PP_MotorCmd.
 * @param[in] data  Rotation direction (RTE_MOTOR_DIR_FORWARD or RTE_MOTOR_DIR_REVERSE).
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorCmd_Direction(Rte_MotorDir_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_cmd.direction = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write latest signed mechanical speed error [RPM] to PP_SpeedCtrlDiag.
 * @param[in] data  Speed error (target - measured) in RPM.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(int16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_speed_diag.error_rpm = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write latest PI controller output duty [0 .. 1000] to PP_SpeedCtrlDiag.
 * @param[in] data  Computed duty output in permille.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_OutputDuty(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_speed_diag.output_duty_permille = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write PI anti-windup saturation status flag to PP_SpeedCtrlDiag.
 * @param[in] data  1U when output saturation is active, 0U otherwise.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_Saturated(uint8_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_speed_diag.saturated = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/* --------------------------------------------------------------------------
 * Sender-Receiver & Client-Server Port Implementations: CplxDrv/BldcMtrDrv
 * -------------------------------------------------------------------------- */

/**
 * @brief  Read commanded PWM duty [0 .. 1000] from RP_MotorCmd.
 * @param[out] p_data  Destination pointer for duty permille command.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_DutyPermille(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_cmd.duty_permille;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read commanded rotation direction from RP_MotorCmd.
 * @param[out] p_data  Destination pointer for requested rotation direction.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_Direction(Rte_MotorDir_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_cmd.direction;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Read and atomically consume a one-shot fault-clear request from RP_MotorCmd.
 * @param[out] p_data  Destination pointer set to 1U if a clear request was pending, else 0U.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_ClearFault(uint8_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    /* Atomic test-and-clear inside Exclusive Area prevents missed or duplicate clear edges */
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    if (g_rte_clear_fault != 0U)
    {
        *p_data           = 1U;
        g_rte_clear_fault = 0U; /* Consume one-shot clear request */
    }
    else
    {
        *p_data = 0U;
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write measured mechanical motor speed [RPM] to PP_MotorFeedback.
 * @param[in] data  Measured speed in mechanical RPM.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_SpeedRpm(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.speed_rpm = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write measured shunt / phase current [mA] to PP_MotorFeedback.
 * @param[in] data  Signed current measurement in milliamperes.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_CurrentMa(int32_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.current_mA = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write measured DC bus voltage [mV] to PP_MotorFeedback.
 * @param[in] data  DC bus voltage in millivolts.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_VbusMv(uint32_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.vbus_mV = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write active motor FSM state to PP_MotorFeedback.
 * @param[in] data  Active motor state enumeration value [0 .. 6].
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_State(Rte_MotorState_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.state = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Write active generic motor fault bitmask to PP_MotorFeedback.
 * @param[in] data  Bitmask of active motor/driver fault flags.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_FaultFlags(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.fault_flags = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

/**
 * @brief  Client-Server call to refresh the MCU hardware watchdog via the BSW HAL.
 * @return RTE_E_OK always.
 */
Std_ReturnType Rte_Call_CS_BswWdog_Refresh(void)
{
    BldcMtrDrv_Hal_Wdog_Refresh();
    return RTE_E_OK;
}
