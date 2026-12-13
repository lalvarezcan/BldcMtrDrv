/**
 *  @file TLE9563.c
 *  @author Infineon
 *  @date 30.11.2022
 *	@brief TLE9563 specific device driver implementation from Infineon Technologies AG.
 *	@note  This file includes the instantiation of the TLE9563 register shadow. 
 *
 ***********************************************************************************************************************
 *
 * Copyright (c) 2022, Infineon Technologies AG
 * All rights reserved.
 *
 **********************************************************************************************************************
 */

 
#include "TLE9563.h"

/*******************************************************************************
**                        Global Variable Definitions                         **
*******************************************************************************/
static TLE9563_Type TLE9563_ram_copy;
TLE9563_Type* TLE9563 = &TLE9563_ram_copy;

