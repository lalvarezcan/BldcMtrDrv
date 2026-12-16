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
 * -------------------------------------------------------------------------- */
static Rte_MotorCmd_t      g_rte_motor_cmd;
static Rte_MotorFeedback_t g_rte_motor_fb;
static Rte_SpeedCtrlDiag_t g_rte_speed_diag;
static uint8_t             g_rte_started = 0U;

/* --------------------------------------------------------------------------
 * RTE Lifecycle
 * -------------------------------------------------------------------------- */

void Rte_InitBuffers(void)
{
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

Std_ReturnType Rte_Start(void)
{
    Rte_InitBuffers();

    /* Initialize Complex Device Driver first, then Application SW-C */
    R_BldcMtrDrv_Init();
    R_SpeedController_Init();

    g_rte_started = 1U;
    return RTE_E_OK;
}

Std_ReturnType Rte_Stop(void)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_started                 = 0U;
    g_rte_target_rpm              = 0U;
    g_rte_motor_cmd.duty_permille = 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

uint8_t Rte_IsStarted(void)
{
    return g_rte_started;
}

/* --------------------------------------------------------------------------
 * OS-to-RTE Task Dispatchers
 * -------------------------------------------------------------------------- */

void Rte_FastStep(void)
{
    R_BldcMtrDrv_FastStep();
}

void Rte_Task_1ms(void)
{
    R_BldcMtrDrv_Cyclic_1ms();
}

void Rte_Task_2ms(void)
{
    /* Reserved periodic RTE task slot */
}

void Rte_Task_5ms(void)
{
    R_SpeedController_Cyclic_5ms();
}

void Rte_Task_10ms(void)
{
    R_BldcMtrDrv_Cyclic_10ms();
}

/* --------------------------------------------------------------------------
 * Top-Level System / Debugger / Test Helpers
 * -------------------------------------------------------------------------- */

void Rte_SetSpeedTarget(uint16_t target_rpm, Rte_MotorDir_t direction)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_target_rpm = target_rpm;
    g_rte_target_dir = (direction != 0U) ? RTE_MOTOR_DIR_REVERSE : RTE_MOTOR_DIR_FORWARD;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void Rte_RequestClearFault(uint8_t clear_fault)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_clear_fault = (clear_fault != 0U) ? 1U : 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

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

void Rte_GetMotorCmd(Rte_MotorCmd_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = g_rte_motor_cmd;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void Rte_GetMotorFeedback(Rte_MotorFeedback_t *p_out)
{
    Hal_IrqState_t s;
    if (p_out == NULL) { return; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = g_rte_motor_fb;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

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

Std_ReturnType Rte_Read_RP_SpeedTarget_TargetRpm(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = (g_rte_target_rpm > 65535U) ? 65535U : (uint16_t)g_rte_target_rpm;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_SpeedTarget_Direction(Rte_MotorDir_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = (g_rte_target_dir != 0U) ? RTE_MOTOR_DIR_REVERSE : RTE_MOTOR_DIR_FORWARD;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_MotorFeedback_SpeedRpm(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.speed_rpm;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_MotorFeedback_State(Rte_MotorState_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.state;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_MotorFeedback_FaultFlags(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_fb.fault_flags;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorCmd_DutyPermille(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_cmd.duty_permille = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorCmd_Direction(Rte_MotorDir_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_cmd.direction = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(int16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_speed_diag.error_rpm = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_OutputDuty(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_speed_diag.output_duty_permille = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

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

Std_ReturnType Rte_Read_RP_MotorCmd_DutyPermille(uint16_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_cmd.duty_permille;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_MotorCmd_Direction(Rte_MotorDir_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_data = g_rte_motor_cmd.direction;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Read_RP_MotorCmd_ClearFault(uint8_t *p_data)
{
    Hal_IrqState_t s;
    if (p_data == NULL) { return RTE_E_INVALID; }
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

Std_ReturnType Rte_Write_PP_MotorFeedback_SpeedRpm(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.speed_rpm = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorFeedback_CurrentMa(int32_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.current_mA = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorFeedback_VbusMv(uint32_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.vbus_mV = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorFeedback_State(Rte_MotorState_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.state = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Write_PP_MotorFeedback_FaultFlags(uint16_t data)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_rte_motor_fb.fault_flags = data;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return RTE_E_OK;
}

Std_ReturnType Rte_Call_CS_BswWdog_Refresh(void)
{
    BldcMtrDrv_Hal_Wdog_Refresh();
    return RTE_E_OK;
}
