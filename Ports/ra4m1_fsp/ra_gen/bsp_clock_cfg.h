/**
 * @file    Ports/ra4m1_fsp/ra_gen/bsp_clock_cfg.h
 * @brief   RA4M1 clock tree configuration for Arduino UNO R4 Minima
 *          (48 MHz HOCO, ICLK/PCLKA/PCLKC/PCLKD = 48 MHz, PCLKB/FCLK = 24 MHz).
 *          Derived from ArduinoCore-renesas variants/MINIMA.
 */

#ifndef BSP_CLOCK_CFG_H_
#define BSP_CLOCK_CFG_H_

#define BSP_CFG_CLOCKS_SECURE        (0)
#define BSP_CFG_CLOCKS_OVERRIDE      (0)
#define BSP_CFG_XTAL_HZ              (0)                              /* No external XTAL on UNO R4 Minima */
#define BSP_CFG_PLL_SOURCE           (BSP_CLOCKS_SOURCE_CLOCK_MAIN_OSC)
#define BSP_CFG_HOCO_FREQUENCY       (4)                              /* HOCO 48 MHz */
#define BSP_CFG_PLL_DIV              (BSP_CLOCKS_PLL_DIV_4)
#define BSP_CFG_PLL_MUL              BSP_CLOCKS_PLL_MUL_12_0
#define BSP_CFG_CLOCK_SOURCE         (BSP_CLOCKS_SOURCE_CLOCK_HOCO)   /* System clock = HOCO 48 MHz */
#define BSP_CFG_ICLK_DIV             (BSP_CLOCKS_SYS_CLOCK_DIV_1)     /* ICLK  = 48 MHz */
#define BSP_CFG_PCLKA_DIV            (BSP_CLOCKS_SYS_CLOCK_DIV_1)     /* PCLKA = 48 MHz (SPI1) */
#define BSP_CFG_PCLKB_DIV            (BSP_CLOCKS_SYS_CLOCK_DIV_2)     /* PCLKB = 24 MHz */
#define BSP_CFG_PCLKC_DIV            (BSP_CLOCKS_SYS_CLOCK_DIV_1)     /* PCLKC = 48 MHz (ADC0) */
#define BSP_CFG_PCLKD_DIV            (BSP_CLOCKS_SYS_CLOCK_DIV_1)     /* PCLKD = 48 MHz (GPT0..7) */
#define BSP_CFG_FCLK_DIV             (BSP_CLOCKS_SYS_CLOCK_DIV_2)     /* FCLK  = 24 MHz */
#define BSP_CFG_CLKOUT_SOURCE        (BSP_CLOCKS_SOURCE_CLOCK_SUBCLOCK)
#define BSP_CFG_CLKOUT_DIV           (BSP_CLOCKS_SYS_CLOCK_DIV_1)
#define BSP_CFG_UCK_SOURCE           (BSP_CLOCKS_SOURCE_CLOCK_HOCO)

#endif /* BSP_CLOCK_CFG_H_ */
