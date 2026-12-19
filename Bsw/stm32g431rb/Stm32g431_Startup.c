/**
 * @file    Bsw/stm32g431rb/Stm32g431_Startup.c
 * @brief   Cortex-M4F startup, STM32G431RBT6 vector table, and 170 MHz PLL
 *          clock initialization using official STMicroelectronics CMSIS + LL.
 */

#include "stm32g4xx.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_pwr.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_system.h"
#include <stdint.h>

/* Standard CMSIS system clock variable (updated by SystemInit to 170 MHz). */
uint32_t SystemCoreClock = 16000000UL;

const uint8_t AHBPrescTable[16] = {
    0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U, 6U, 7U, 8U, 9U
};
const uint8_t APBPrescTable[8] = {
    0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U
};

extern uint32_t __StackTop;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);

/* Cortex-M4 core exception handlers */
void NMI_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)      __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)     __attribute__((weak, alias("Default_Handler")));

/* STM32G431 peripheral IRQ handlers used by BldcMtrDrv */
void EXTI4_IRQHandler(void)         __attribute__((weak, alias("Default_Handler")));
void ADC1_2_IRQHandler(void)        __attribute__((weak, alias("Default_Handler")));
void EXTI9_5_IRQHandler(void)       __attribute__((weak, alias("Default_Handler")));
void TIM1_UP_TIM16_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)          __attribute__((weak, alias("Default_Handler")));
void SPI1_IRQHandler(void)          __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void)        __attribute__((weak, alias("Default_Handler")));
void EXTI15_10_IRQHandler(void)     __attribute__((weak, alias("Default_Handler")));

typedef void (*Stm32_VecFn_t)(void);

/**
 * @brief  STM32G431RBT6 vector table placed at flash 0x08000000.
 *         Matches RM0440 Table 100 (16 core exceptions + first 48 external IRQs).
 */
__attribute__((section(".isr_vector"), used))
const Stm32_VecFn_t g_pfnVectors[16U + 48U] =
{
    (Stm32_VecFn_t)(&__StackTop), /*  0: Initial Main Stack Pointer (0x20008000) */
    Reset_Handler,                /*  1: Reset Handler                           */
    NMI_Handler,                  /*  2: NMI                                     */
    HardFault_Handler,            /*  3: Hard Fault                              */
    MemManage_Handler,            /*  4: MemManage                               */
    BusFault_Handler,             /*  5: BusFault                                */
    UsageFault_Handler,           /*  6: UsageFault                              */
    (Stm32_VecFn_t)0U,            /*  7: Reserved                                */
    (Stm32_VecFn_t)0U,            /*  8: Reserved                                */
    (Stm32_VecFn_t)0U,            /*  9: Reserved                                */
    (Stm32_VecFn_t)0U,            /* 10: Reserved                                */
    SVC_Handler,                  /* 11: SVCall                                  */
    DebugMon_Handler,             /* 12: DebugMon                                */
    (Stm32_VecFn_t)0U,            /* 13: Reserved                                */
    PendSV_Handler,               /* 14: PendSV                                  */
    SysTick_Handler,              /* 15: SysTick (1 ms OS tick)                  */

    /* External Interrupts (IRQ 0..47) */
    Default_Handler,              /* IRQ  0: WWDG                                */
    Default_Handler,              /* IRQ  1: PVD_PVM                             */
    Default_Handler,              /* IRQ  2: RTC_TAMP_LSECSS                     */
    Default_Handler,              /* IRQ  3: RTC_WKUP                            */
    Default_Handler,              /* IRQ  4: FLASH                               */
    Default_Handler,              /* IRQ  5: RCC                                 */
    Default_Handler,              /* IRQ  6: EXTI0                               */
    Default_Handler,              /* IRQ  7: EXTI1                               */
    Default_Handler,              /* IRQ  8: EXTI2                               */
    Default_Handler,              /* IRQ  9: EXTI3                               */
    EXTI4_IRQHandler,             /* IRQ 10: EXTI4 (BEMF_COMP_A / PB4)           */
    Default_Handler,              /* IRQ 11: DMA1_CH1                            */
    Default_Handler,              /* IRQ 12: DMA1_CH2                            */
    Default_Handler,              /* IRQ 13: DMA1_CH3                            */
    Default_Handler,              /* IRQ 14: DMA1_CH4                            */
    Default_Handler,              /* IRQ 15: DMA1_CH5                            */
    Default_Handler,              /* IRQ 16: DMA1_CH6                            */
    Default_Handler,              /* IRQ 17: Reserved                            */
    ADC1_2_IRQHandler,            /* IRQ 18: ADC1_2 (CSA + VBUS EOC)             */
    Default_Handler,              /* IRQ 19: USB_HP                              */
    Default_Handler,              /* IRQ 20: USB_LP                              */
    Default_Handler,              /* IRQ 21: FDCAN1_IT0                          */
    Default_Handler,              /* IRQ 22: FDCAN1_IT1                          */
    EXTI9_5_IRQHandler,           /* IRQ 23: EXTI9_5 (BEMF_COMP_C PB5, INTN PC7) */
    Default_Handler,              /* IRQ 24: TIM1_BRK_TIM15                      */
    TIM1_UP_TIM16_IRQHandler,     /* IRQ 25: TIM1_UP_TIM16 (16 kHz PWM ISR)      */
    Default_Handler,              /* IRQ 26: TIM1_TRG_COM_TIM17                  */
    Default_Handler,              /* IRQ 27: TIM1_CC                             */
    TIM2_IRQHandler,              /* IRQ 28: TIM2 (commutation countdown CCR1)   */
    Default_Handler,              /* IRQ 29: TIM3                                */
    Default_Handler,              /* IRQ 30: TIM4                                */
    Default_Handler,              /* IRQ 31: I2C1_EV                             */
    Default_Handler,              /* IRQ 32: I2C1_ER                             */
    Default_Handler,              /* IRQ 33: I2C2_EV                             */
    Default_Handler,              /* IRQ 34: I2C2_ER                             */
    SPI1_IRQHandler,              /* IRQ 35: SPI1 (TLE956x async SPI)            */
    Default_Handler,              /* IRQ 36: SPI2                                */
    Default_Handler,              /* IRQ 37: USART1                              */
    USART2_IRQHandler,            /* IRQ 38: USART2 (ST-LINK VCP Telemetry)      */
    Default_Handler,              /* IRQ 39: USART3                              */
    EXTI15_10_IRQHandler,         /* IRQ 40: EXTI15_10 (BEMF_COMP_B / PB10)      */
    Default_Handler,              /* IRQ 41: RTC_Alarm                           */
    Default_Handler,              /* IRQ 42: USBWakeUp                           */
    Default_Handler,              /* IRQ 43: TIM8_BRK                            */
    Default_Handler,              /* IRQ 44: TIM8_UP                             */
    Default_Handler,              /* IRQ 45: TIM8_TRG_COM                        */
    Default_Handler,              /* IRQ 46: TIM8_CC                             */
    Default_Handler               /* IRQ 47: Reserved                            */
};

/**
 * @brief  Configure Cortex-M4F FPU and STM32G431RB PLL to 170 MHz from HSI16
 *         via official ST LL APIs (Range 1 Boost Mode, 4 Flash WS, RM0440 §6.1.5).
 *
 * Enables CP10/CP11 FPU access, sets SCB->VTOR to flash base 0x08000000,
 * steps AHB down to /2 during the Range 1 Boost Mode transition, configures
 * 4 Flash wait states with caches/prefetch, locks the main PLL at
 * (16 MHz / 4) * 85 / 2 = 170 MHz, switches SYSCLK to PLL, and restores
 * AHB/APB1/APB2 prescalers to /1.
 */
void SystemInit(void)
{
    volatile uint32_t delay;

    /* Enable FPU CP10 and CP11 full access (bits [23:20] = 0b1111). */
    SCB->CPACR |= ((3UL << 20U) | (3UL << 22U));
    __DSB();
    __ISB();

    /* Relocate vector table explicitly to flash 0x08000000. */
    SCB->VTOR = FLASH_BASE;

    /* RM0440 §6.1.5 sequence for Range 1 Boost Mode (SYSCLK > 150 MHz):
     * 1. Divide AHB by 2 before switching to higher frequency.
     * 2. Clear PWR_CR5.R1MODE = 0 (Boost Mode).
     * 3. Configure Flash 4 WS + prefetch + instruction/data cache.
     * 4. Enable HSI16 and PLL (16 MHz / 4 * 85 / 2 = 170 MHz).
     * 5. Switch SYSCLK to PLL, wait >= 1 us, then restore AHB /1. */
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_2);

    /* Enable PWR peripheral clock and enter Range 1 Boost Mode (Vcore = 1.28 V). */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);
    LL_PWR_EnableRange1BoostMode();

    /* Program 4 Flash wait states for 170 MHz and verify latency took effect. */
    LL_FLASH_SetLatency(LL_FLASH_LATENCY_4);
    while (LL_FLASH_GetLatency() != LL_FLASH_LATENCY_4) { /* wait */ }
    LL_FLASH_EnablePrefetch();
    LL_FLASH_EnableInstCache();
    LL_FLASH_EnableDataCache();

    /* Enable internal 16 MHz RC oscillator (HSI16) and wait for HSIRDY. */
    LL_RCC_HSI_Enable();
    while (LL_RCC_HSI_IsReady() == 0U) { /* wait */ }

    /* Ensure PLL is stopped before reconfiguring M/N/R dividers. */
    LL_RCC_PLL_Disable();
    while (LL_RCC_PLL_IsReady() != 0U) { /* wait */ }

    /* Configure VCO = 16 MHz / 4 * 85 = 340 MHz; PLLR = 340 MHz / 2 = 170 MHz. */
    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSI,
                                LL_RCC_PLLM_DIV_4,
                                85U,
                                LL_RCC_PLLR_DIV_2);
    LL_RCC_PLL_EnableDomain_SYS();
    LL_RCC_PLL_Enable();
    while (LL_RCC_PLL_IsReady() == 0U) { /* wait */ }

    /* Switch SYSCLK mux to PLL and wait for SWS confirmation. */
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL) { /* wait */ }

    /* Wait >= 1 us at intermediate 85 MHz HCLK before restoring /1 */
    for (delay = 0U; delay < 300U; delay++) { __NOP(); }

    /* Restore full 170 MHz on AHB, APB1, and APB2 buses. */
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);

    SystemCoreClock = 170000000UL;
}

/**
 * @brief  Update the CMSIS SystemCoreClock global to the fixed 170 MHz SYSCLK.
 */
void SystemCoreClockUpdate(void)
{
    SystemCoreClock = 170000000UL;
}

/**
 * @brief  Default trap handler for unhandled Cortex-M4F exceptions and IRQs.
 *
 * Executes a software breakpoint for debugger attachment, then halts forever.
 */
void Default_Handler(void)
{
    /* Trigger debugger halt on unexpected exception or peripheral IRQ. */
    __BKPT(0);
    for (;;)
    {
        /* Halt in place for debugger inspection. */
    }
}

/**
 * @brief  Hardware reset entry point placed at vector table slot 1.
 *
 * Copies initialized .data from flash (_sidata) to SRAM (_sdata.._edata),
 * zero-fills .bss (_sbss.._ebss), configures the 170 MHz clock tree via
 * SystemInit(), and branches to main().
 */
void Reset_Handler(void)
{
    uint32_t *p_src = &_sidata;
    uint32_t *p_dst = &_sdata;

    /* Copy initialized static/global variables from flash LMA to SRAM VMA. */
    while (p_dst < &_edata)
    {
        *p_dst++ = *p_src++;
    }

    /* Zero-initialize uninitialized (.bss) static/global storage in SRAM. */
    p_dst = &_sbss;
    while (p_dst < &_ebss)
    {
        *p_dst++ = 0UL;
    }

    /* Configure FPU, VTOR, Flash latency, and 170 MHz PLL before C main(). */
    SystemInit();
    (void)main();

    for (;;)
    {
        /* main() is not expected to return. */
    }
}
