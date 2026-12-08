/**
 * @file    Core/Telemetry/Telemetry.h
 * @brief   Handle-based, non-blocking binary telemetry encoder.
 *          Frame format: [STX=0x02][LEN][ID][DATA...][CRC8-XOR][ETX=0x03].
 *          All multi-byte payloads are big-endian. Zero printf/float.
 */

#ifndef CORE_TELEMETRY_H
#define CORE_TELEMETRY_H

#include "../../Interfaces/hal_types.h"

/** Telemetry encoder instance handle. */
typedef struct
{
    Hal_UartPort_t port;
} Telemetry_t;

Hal_Status_t Telemetry_Init(Telemetry_t *p_ctx, Hal_UartPort_t port);

void Telemetry_SendSpeed(const Telemetry_t *p_ctx, uint16_t speed_rpm);
void Telemetry_SendCurrent(const Telemetry_t *p_ctx, int32_t current_mA);
void Telemetry_SendVbus(const Telemetry_t *p_ctx, uint32_t vbus_mV);
void Telemetry_SendState(const Telemetry_t *p_ctx, uint8_t state);
void Telemetry_SendDuty(const Telemetry_t *p_ctx, uint16_t duty_permille);
void Telemetry_SendFault(const Telemetry_t *p_ctx, uint16_t fault_flags);
void Telemetry_SendSector(const Telemetry_t *p_ctx, uint8_t sector);

/** Non-blocking burst enqueue of all 7 telemetry frames. */
void Telemetry_SendAll(const Telemetry_t *p_ctx,
                       uint16_t speed_rpm,
                       int32_t  current_mA,
                       uint32_t vbus_mV,
                       uint8_t  state,
                       uint16_t duty_permille,
                       uint16_t fault_flags,
                       uint8_t  sector);

/** Format a signed 32-bit decimal ASCII string and enqueue non-blocking. */
void Telemetry_SendIntDecimal(const Telemetry_t *p_ctx, int32_t value);

#endif /* CORE_TELEMETRY_H */
