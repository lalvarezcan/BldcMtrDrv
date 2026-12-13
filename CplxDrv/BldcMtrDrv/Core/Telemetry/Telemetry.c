/**
 * @file    Core/Telemetry/Telemetry.c
 * @brief   Handle-based, non-blocking binary telemetry encoder implementation.
 */

#include "Telemetry.h"
#include "Telemetry_Cfg.h"
#include "BldcMtrDrv_Hal_uart.h"
#include <stddef.h>

static uint8_t Telemetry_Crc8Xor(const uint8_t *p_data, uint8_t len)
{
    uint8_t crc = 0U;
    uint8_t i;

    for (i = 0U; i < len; i++)
    {
        crc = (uint8_t)(crc ^ p_data[i]);
    }
    return crc;
}

static void Telemetry_SendFrame(const Telemetry_t *p_ctx,
                                uint8_t id,
                                const uint8_t *p_payload,
                                uint8_t dlen)
{
    uint8_t frame[5U + TELEM_CFG_MAX_PAYLOAD];
    uint8_t i;

    if ((p_ctx == NULL) || (dlen > TELEM_CFG_MAX_PAYLOAD) ||
        ((dlen > 0U) && (p_payload == NULL)))
    {
        return;
    }

    frame[0] = TELEM_CFG_FRAME_START;
    frame[1] = dlen;
    frame[2] = id;
    for (i = 0U; i < dlen; i++)
    {
        frame[3U + i] = p_payload[i];
    }
    /* CRC8 covers LEN + ID + DATA. */
    frame[3U + dlen] = Telemetry_Crc8Xor(&frame[1], (uint8_t)(2U + dlen));
    frame[4U + dlen] = TELEM_CFG_FRAME_END;

    (void)BldcMtrDrv_Hal_Uart_Write(p_ctx->port, frame, (uint16_t)(5U + dlen));
}

Hal_Status_t Telemetry_Init(Telemetry_t *p_ctx, Hal_UartPort_t port)
{
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_ctx->port = port;
    return BldcMtrDrv_Hal_Uart_Init(port);
}

void Telemetry_SendSpeed(const Telemetry_t *p_ctx, uint16_t speed_rpm)
{
    uint8_t data[2];
    data[0] = (uint8_t)(speed_rpm >> 8U);
    data[1] = (uint8_t)(speed_rpm & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_SPEED, data, 2U);
}

void Telemetry_SendCurrent(const Telemetry_t *p_ctx, int32_t current_mA)
{
    uint32_t raw = (uint32_t)current_mA;
    uint8_t  data[4];
    data[0] = (uint8_t)((raw >> 24U) & 0xFFU);
    data[1] = (uint8_t)((raw >> 16U) & 0xFFU);
    data[2] = (uint8_t)((raw >>  8U) & 0xFFU);
    data[3] = (uint8_t)( raw         & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_CURRENT, data, 4U);
}

void Telemetry_SendVbus(const Telemetry_t *p_ctx, uint32_t vbus_mV)
{
    uint8_t data[4];
    data[0] = (uint8_t)((vbus_mV >> 24U) & 0xFFU);
    data[1] = (uint8_t)((vbus_mV >> 16U) & 0xFFU);
    data[2] = (uint8_t)((vbus_mV >>  8U) & 0xFFU);
    data[3] = (uint8_t)( vbus_mV         & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_VBUS, data, 4U);
}

void Telemetry_SendState(const Telemetry_t *p_ctx, uint8_t state)
{
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_STATE, &state, 1U);
}

void Telemetry_SendDuty(const Telemetry_t *p_ctx, uint16_t duty_permille)
{
    uint8_t data[2];
    data[0] = (uint8_t)(duty_permille >> 8U);
    data[1] = (uint8_t)(duty_permille & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_DUTY, data, 2U);
}

void Telemetry_SendFault(const Telemetry_t *p_ctx, uint16_t fault_flags)
{
    uint8_t data[2];
    data[0] = (uint8_t)(fault_flags >> 8U);
    data[1] = (uint8_t)(fault_flags & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_FAULT, data, 2U);
}

void Telemetry_SendSector(const Telemetry_t *p_ctx, uint8_t sector)
{
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_SECTOR, &sector, 1U);
}

void Telemetry_SendAll(const Telemetry_t *p_ctx,
                       uint16_t speed_rpm,
                       int32_t  current_mA,
                       uint32_t vbus_mV,
                       uint8_t  state,
                       uint16_t duty_permille,
                       uint16_t fault_flags,
                       uint8_t  sector)
{
    Telemetry_SendSpeed(p_ctx, speed_rpm);
    Telemetry_SendCurrent(p_ctx, current_mA);
    Telemetry_SendVbus(p_ctx, vbus_mV);
    Telemetry_SendState(p_ctx, state);
    Telemetry_SendDuty(p_ctx, duty_permille);
    Telemetry_SendFault(p_ctx, fault_flags);
    Telemetry_SendSector(p_ctx, sector);
}

void Telemetry_SendIntDecimal(const Telemetry_t *p_ctx, int32_t value)
{
    uint8_t  buf[12];
    uint8_t  idx = 0U;
    uint8_t  start;
    uint8_t  end;
    uint32_t uval;
    uint8_t  tmp;

    if (p_ctx == NULL)
    {
        return;
    }

    if (value < 0)
    {
        buf[idx++] = (uint8_t)'-';
        uval = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        uval = (uint32_t)value;
    }

    start = idx;
    if (uval == 0U)
    {
        buf[idx++] = (uint8_t)'0';
    }
    else
    {
        while (uval > 0U)
        {
            buf[idx++] = (uint8_t)('0' + (uval % 10U));
            uval /= 10U;
        }
        end = (uint8_t)(idx - 1U);
        while (start < end)
        {
            tmp        = buf[start];
            buf[start] = buf[end];
            buf[end]   = tmp;
            start++;
            end--;
        }
    }

    (void)BldcMtrDrv_Hal_Uart_Write(p_ctx->port, buf, idx);
}
