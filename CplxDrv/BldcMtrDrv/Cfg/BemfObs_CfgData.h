/**
 * @file    Cfg/BemfObs_CfgData.h
 * @brief   Extern declarations for runtime BemfObs configuration objects.
 */

#ifndef CFG_BEMFOBS_CFGDATA_H
#define CFG_BEMFOBS_CFGDATA_H

#include "BemfObs.h"

/** Default runtime BemfObs configuration (Maxon EC-i 40 @ 16 kHz, 6-step table
 *  matching Core/Ctn/Ctn.c k_Ctn_SectorTable). */
extern const BemfObs_ConfigType BemfObs_Config_Default;

/** Precomputed Fritsch-Carlson PCHIP residual advance LUT in 0.1 deg units,
 *  indexed by electrical speed (4200..23100 eRPM, step 700 eRPM; pole-pair agnostic). */
extern const uint16_t BemfObs_AdvLut_x10[BEMFOBS_ADV_LUT_LEN];

#endif /* CFG_BEMFOBS_CFGDATA_H */
