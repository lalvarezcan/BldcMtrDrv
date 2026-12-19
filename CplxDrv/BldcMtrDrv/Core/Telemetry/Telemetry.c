/**
 * @file    Core/Telemetry/Telemetry.c
 * @brief   Handle-based, non-blocking binary telemetry encoder implementation.
 */

#include "Telemetry.h"
#include "Telemetry_Cfg.h"
#include "BldcMtrDrv_Hal_uart.h"
#include <stddef.h>

/**
 * @brief     Compute the longitudinal XOR checksum (CRC8-XOR) over a byte slice.
 * @param[in] p_data  Pointer to the input byte buffer.
 * @param[in] len     Number of bytes to XOR-accumulate.
 * @return    8-bit XOR checksum over p_data[0..len-1].
 */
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

/**
 * @brief     Assemble a binary telemetry frame and enqueue it non-blocking onto UART.
 *            Wire format: [STX][LEN][ID][DATA...][CRC8-XOR][ETX].
 * @param[in] p_ctx      Pointer to the telemetry instance handle.
 * @param[in] id         Telemetry frame identifier (TELEM_FRAME_ID_*).
 * @param[in] p_payload  Pointer to the big-endian payload bytes (may be NULL if dlen == 0).
 * @param[in] dlen       Payload length in bytes (must be <= TELEM_CFG_MAX_PAYLOAD).
 */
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

    /* Frame header: STX delimiter, payload length, and message ID. */
    frame[0] = TELEM_CFG_FRAME_START;
    frame[1] = dlen;
    frame[2] = id;
    for (i = 0U; i < dlen; i++)
    {
        frame[3U + i] = p_payload[i];
    }
    /* CRC8-XOR covers LEN + ID + DATA (bytes 1 .. 2+dlen), followed by ETX delimiter. */
    frame[3U + dlen] = Telemetry_Crc8Xor(&frame[1], (uint8_t)(2U + dlen));
    frame[4U + dlen] = TELEM_CFG_FRAME_END;

    (void)BldcMtrDrv_Hal_Uart_Write(p_ctx->port, frame, (uint16_t)(5U + dlen));
}

/**
 * @brief      Initialize a telemetry encoder instance and its underlying UART port.
 * @param[out] p_ctx  Pointer to the telemetry instance handle.
 * @param[in]  port   Logical UART port identifier.
 * @return     HAL_OK on success, HAL_ERR_PARAM if @p p_ctx is NULL, or UART init error.
 */
Hal_Status_t Telemetry_Init(Telemetry_t *p_ctx, Hal_UartPort_t port)
{
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_ctx->port = port;
    return BldcMtrDrv_Hal_Uart_Init(port);
}

/**
 * @brief     Encode and enqueue a big-endian 16-bit speed telemetry frame.
 * @param[in] p_ctx      Pointer to the telemetry instance handle.
 * @param[in] speed_rpm  Estimated mechanical rotor speed in RPM.
 */
void Telemetry_SendSpeed(const Telemetry_t *p_ctx, uint16_t speed_rpm)
{
    uint8_t data[2];
    /* Pack uint16_t in big-endian (network) byte order. */
    data[0] = (uint8_t)(speed_rpm >> 8U);
    data[1] = (uint8_t)(speed_rpm & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_SPEED, data, 2U);
}

/**
 * @brief     Encode and enqueue a big-endian 32-bit signed phase current telemetry frame.
 * @param[in] p_ctx       Pointer to the telemetry instance handle.
 * @param[in] current_mA  Signed phase current in milliamps.
 */
void Telemetry_SendCurrent(const Telemetry_t *p_ctx, int32_t current_mA)
{
    /* Cast to unsigned before shifting to avoid implementation-defined signed right-shift. */
    uint32_t raw = (uint32_t)current_mA;
    uint8_t  data[4];
    data[0] = (uint8_t)((raw >> 24U) & 0xFFU);
    data[1] = (uint8_t)((raw >> 16U) & 0xFFU);
    data[2] = (uint8_t)((raw >>  8U) & 0xFFU);
    data[3] = (uint8_t)( raw         & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_CURRENT, data, 4U);
}

/**
 * @brief     Encode and enqueue a big-endian 32-bit DC bus voltage telemetry frame.
 * @param[in] p_ctx    Pointer to the telemetry instance handle.
 * @param[in] vbus_mV  DC bus voltage in millivolts.
 */
void Telemetry_SendVbus(const Telemetry_t *p_ctx, uint32_t vbus_mV)
{
    uint8_t data[4];
    data[0] = (uint8_t)((vbus_mV >> 24U) & 0xFFU);
    data[1] = (uint8_t)((vbus_mV >> 16U) & 0xFFU);
    data[2] = (uint8_t)((vbus_mV >>  8U) & 0xFFU);
    data[3] = (uint8_t)( vbus_mV         & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_VBUS, data, 4U);
}

/**
 * @brief     Encode and enqueue an 8-bit motor FSM state telemetry frame.
 * @param[in] p_ctx  Pointer to the telemetry instance handle.
 * @param[in] state  Current motor state (Mtr_State_t).
 */
void Telemetry_SendState(const Telemetry_t *p_ctx, uint8_t state)
{
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_STATE, &state, 1U);
}

/**
 * @brief     Encode and enqueue a big-endian 16-bit PWM duty telemetry frame.
 * @param[in] p_ctx          Pointer to the telemetry instance handle.
 * @param[in] duty_permille  Active PWM duty cycle in permille (0..1000).
 */
void Telemetry_SendDuty(const Telemetry_t *p_ctx, uint16_t duty_permille)
{
    uint8_t data[2];
    data[0] = (uint8_t)(duty_permille >> 8U);
    data[1] = (uint8_t)(duty_permille & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_DUTY, data, 2U);
}

/**
 * @brief     Encode and enqueue a big-endian 16-bit fault bitmask telemetry frame.
 * @param[in] p_ctx        Pointer to the telemetry instance handle.
 * @param[in] fault_flags  Bitmask of MTR_FAULT_* flags.
 */
void Telemetry_SendFault(const Telemetry_t *p_ctx, uint16_t fault_flags)
{
    uint8_t data[2];
    data[0] = (uint8_t)(fault_flags >> 8U);
    data[1] = (uint8_t)(fault_flags & 0xFFU);
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_FAULT, data, 2U);
}

/**
 * @brief     Encode and enqueue an 8-bit commutation sector telemetry frame.
 * @param[in] p_ctx   Pointer to the telemetry instance handle.
 * @param[in] sector  Active commutation sector index (0..5).
 */
void Telemetry_SendSector(const Telemetry_t *p_ctx, uint8_t sector)
{
    Telemetry_SendFrame(p_ctx, TELEM_FRAME_ID_SECTOR, &sector, 1U);
}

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

/**
 * @brief     Convert a signed 32-bit integer to decimal ASCII without printf and enqueue it.
 * @param[in] p_ctx  Pointer to the telemetry instance handle.
 * @param[in] value  Signed 32-bit integer value to format and transmit.
 */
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
        /* Safely negate INT32_MIN (-2147483648) without signed overflow. */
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
        /* Extract decimal digits in reverse order, then reverse in-place. */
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
