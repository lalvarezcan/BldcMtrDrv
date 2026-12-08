/**
 * @file    Cfg/Telemetry_Cfg.h
 * @brief   Binary telemetry protocol constants (framing delimiters & IDs).
 *          Hardware-agnostic: baud rate and UART unit belong in Bsp/.
 */

#ifndef CFG_TELEMETRY_CFG_H
#define CFG_TELEMETRY_CFG_H

#include <stdint.h>

/** Binary framing delimiters: [STX][LEN][ID][DATA...][CRC8-XOR][ETX]. */
#define TELEM_CFG_FRAME_START    (0x02U)
#define TELEM_CFG_FRAME_END      (0x03U)
#define TELEM_CFG_MAX_PAYLOAD    (16U)

/** Telemetry frame IDs (big-endian payloads). */
#define TELEM_FRAME_ID_SPEED     (0x01U)  /**< uint16_t speed in RPM          */
#define TELEM_FRAME_ID_CURRENT   (0x02U)  /**< int32_t  phase current in mA   */
#define TELEM_FRAME_ID_VBUS      (0x03U)  /**< uint32_t bus voltage in mV     */
#define TELEM_FRAME_ID_STATE     (0x04U)  /**< uint8_t  Mtr_State_t (0..6)    */
#define TELEM_FRAME_ID_DUTY      (0x05U)  /**< uint16_t active duty (0..1000) */
#define TELEM_FRAME_ID_FAULT     (0x06U)  /**< uint16_t MTR_FAULT_* bitmask   */
#define TELEM_FRAME_ID_SECTOR    (0x07U)  /**< uint8_t  active sector (0..5)  */

#endif /* CFG_TELEMETRY_CFG_H */
