#include "ti_msp_dl_config.h"
#include "interrupt.h"
#include "encoder_drv.h"
#include "uart_rx.h"

/*
 * FreeRTOS SysTick 由 port 层接管；应用侧只保留 motion-v2 必需的编码器 ISR。
 */

void GROUP1_IRQHandler(void)
{
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
#if defined GPIO_ENCODER_A_PORT && defined GPIO_ENCODER_A_INT_IIDX
        case GPIO_ENCODER_A_INT_IIDX: {
            uint32_t encoder_pins =
                GPIO_ENCODER_A_PIN_LEFT_A_PIN | GPIO_ENCODER_A_PIN_LEFT_B_PIN;
            if (DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_A_PORT, encoder_pins)) {
                Encoder_OnEdgeIRQ();
            }
            break;
        }
#endif
#if defined GPIO_ENCODER_B_PORT && defined GPIO_ENCODER_B_INT_IIDX
        case GPIO_ENCODER_B_INT_IIDX: {
            uint32_t encoder_pins =
                GPIO_ENCODER_B_PIN_RIGHT_A_PIN | GPIO_ENCODER_B_PIN_RIGHT_B_PIN;
            if (DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_B_PORT, encoder_pins)) {
                Encoder_OnEdgeIRQ();
            }
            break;
        }
#endif
        default:
            break;
    }
}

#if defined TIMER_CALC_INST
void TIMA1_IRQHandler(void)
{
    DL_TimerA_clearInterruptStatus(TIMER_CALC_INST, DL_TIMERA_INTERRUPT_ZERO_EVENT);
    Encoder_OnSampleTick();
}
#endif

void UART0_IRQHandler(void)
{
    uart_rx_irq_handler();
}
