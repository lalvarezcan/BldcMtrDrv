/**
 * @file    Core/Telemetry/Telemetry.h
 * @brief   Handle-based, non-blocking binary telemetry encoder.
 *          Frame format: [STX=0x02][LEN][ID][DATA...][CRC8-XOR][ETX=0x03].
 *          All multi-byte payloads are big-endian. Zero printf/float.
 */

#ifndef CORE_TELEMETRY_H
#define CORE_TELEMETRY_H

#include "BldcMtrDrv_Hal_types.h"

/** Telemetry encoder instance handle. */
typedef struct
{
    Hal_UartPort_t port;
} Telemetry_t;

/**
 * @brief      Initialize a telemetry encoder instance and its underlying UART port.
 * @param[out] p_ctx  Pointer to the telemetry instance handle.
 * @param[in]  port   Logical UART port identifier used for telemetry transmission.
 * @return     HAL_OK on success, HAL_ERR_PARAM if @p p_ctx is NULL, or UART init error.
 */
Hal_Status_t Telemetry_Init(Telemetry_t *p_ctx, Hal_UartPort_t port);

/**
 * @brief     Encode and enqueue a big-endian mechanical speed telemetry frame.
 * @param[in] p_ctx      Pointer to the telemetry instance handle.
 * @param[in] speed_rpm  Estimated mechanical rotor speed in RPM.
 */
void Telemetry_SendSpeed(const Telemetry_t *p_ctx, uint16_t speed_rpm);

/**
 * @brief     Encode and enqueue a big-endian signed phase current telemetry frame.
 * @param[in] p_ctx       Pointer to the telemetry instance handle.
 * @param[in] current_mA  Signed phase current in milliamps.
 */
void Telemetry_SendCurrent(const Telemetry_t *p_ctx, int32_t current_mA);

/**
 * @brief     Encode and enqueue a big-endian DC bus voltage telemetry frame.
 * @param[in] p_ctx    Pointer to the telemetry instance handle.
 * @param[in] vbus_mV  DC bus voltage in millivolts.
 */
void Telemetry_SendVbus(const Telemetry_t *p_ctx, uint32_t vbus_mV);

/**
 * @brief     Encode and enqueue a motor controller FSM state telemetry frame.
 * @param[in] p_ctx  Pointer to the telemetry instance handle.
 * @param[in] state  Current motor state (Mtr_State_t encoded as uint8_t).
 */
void Telemetry_SendState(const Telemetry_t *p_ctx, uint8_t state);

/**
 * @brief     Encode and enqueue a big-endian active PWM duty telemetry frame.
 * @param[in] p_ctx          Pointer to the telemetry instance handle.
 * @param[in] duty_permille  Active PWM duty cycle in permille (0..1000).
 */
void Telemetry_SendDuty(const Telemetry_t *p_ctx, uint16_t duty_permille);

/**
 * @brief     Encode and enqueue a big-endian latched fault bitmask telemetry frame.
 * @param[in] p_ctx        Pointer to the telemetry instance handle.
 * @param[in] fault_flags  Bitmask of MTR_FAULT_* flags.
 */
void Telemetry_SendFault(const Telemetry_t *p_ctx, uint16_t fault_flags);

/**
 * @brief     Encode and enqueue the active 6-step commutation sector telemetry frame.
 * @param[in] p_ctx   Pointer to the telemetry instance handle.
 * @param[in] sector  Active commutation sector index (0..5).
 */
void Telemetry_SendSector(const Telemetry_t *p_ctx, uint8_t sector);

/**
 * @brief     Non-blocking burst enqueue of all 7 binary telemetry frames.
 * @param[in] p_ctx          Pointer to the telemetry instance handle.
 * @param[in] speed_rpm      Estimated mechanical rotor speed in RPM.
 * @param[in] current_mA     Signed phase current in milliamps.
 * @param[in] vbus_mV        DC bus voltage in millivolts.
 * @param[in] state          Current motor state (Mtr_State_t).
 * @param[in] duty_permille  Active PWM duty cycle in permille (0..1000).
 * @param[in] fault_flags    Bitmask of MTR_FAULT_* flags.
 * @param[in] sector         Active commutation sector index (0..5).
 */
void Telemetry_SendAll(const Telemetry_t *p_ctx,
                       uint16_t speed_rpm,
                       int32_t  current_mA,
                       uint32_t vbus_mV,
                       uint8_t  state,
                       uint16_t duty_permille,
                       uint16_t fault_flags,
                       uint8_t  sector);

/**
 * @brief     Format a signed 32-bit integer as decimal ASCII and enqueue non-blocking.
 * @param[in] p_ctx  Pointer to the telemetry instance handle.
 * @param[in] value  Signed 32-bit integer value to format and transmit.
 */
void Telemetry_SendIntDecimal(const Telemetry_t *p_ctx, int32_t value);

#endif /* CORE_TELEMETRY_H */
