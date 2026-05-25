#include "encoder_hal.h"

#include "ti_msp_dl_config.h"

static volatile int32_t s_count[2];
static volatile uint32_t s_gpio_irq_count;
static volatile uint32_t s_sample_tick_count;

#define READ_BIT(port, pin) \
    ((DL_GPIO_readPins((port), (pin)) == (pin)) ? 0 : 1)

#define READ_A1 READ_BIT(GPIO_ENCODER_A_PORT, GPIO_ENCODER_A_PIN_LEFT_A_PIN)
#define READ_A2 READ_BIT(GPIO_ENCODER_A_PORT, GPIO_ENCODER_A_PIN_LEFT_B_PIN)
#define READ_B1 READ_BIT(GPIO_ENCODER_B_PORT, GPIO_ENCODER_B_PIN_RIGHT_A_PIN)
#define READ_B2 READ_BIT(GPIO_ENCODER_B_PORT, GPIO_ENCODER_B_PIN_RIGHT_B_PIN)

/*
 * Board wiring:
 *   encoder A connector -> physical right wheel
 *   encoder B connector -> physical left wheel
 *
 * Keep the public raw A/B helpers physical, but map HAL left/right IDs to the
 * actual wheel so the speed loop reads the feedback for the motor it drives.
 */
#define LEFT_ENCODER_PORT      GPIO_ENCODER_B_PORT
#define LEFT_ENCODER_A_PIN     GPIO_ENCODER_B_PIN_RIGHT_A_PIN
#define LEFT_ENCODER_B_PIN     GPIO_ENCODER_B_PIN_RIGHT_B_PIN
#define LEFT_ENCODER_READ_A    READ_B1
#define LEFT_ENCODER_READ_B    READ_B2

#define RIGHT_ENCODER_PORT     GPIO_ENCODER_A_PORT
#define RIGHT_ENCODER_A_PIN    GPIO_ENCODER_A_PIN_LEFT_A_PIN
#define RIGHT_ENCODER_B_PIN    GPIO_ENCODER_A_PIN_LEFT_B_PIN
#define RIGHT_ENCODER_READ_A   READ_A1
#define RIGHT_ENCODER_READ_B   READ_A2

void EncoderHal_Init(void)
{
    DL_GPIO_initDigitalInputFeatures(GPIO_ENCODER_A_PIN_LEFT_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENCODER_A_PIN_LEFT_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENCODER_B_PIN_RIGHT_A_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(GPIO_ENCODER_B_PIN_RIGHT_B_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);

    s_count[ENCODER_HAL_LEFT] = 0;
    s_count[ENCODER_HAL_RIGHT] = 0;
    s_gpio_irq_count = 0u;
    s_sample_tick_count = 0u;

    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_A_PORT,
        GPIO_ENCODER_A_PIN_LEFT_A_PIN | GPIO_ENCODER_A_PIN_LEFT_B_PIN);
    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_B_PORT,
        GPIO_ENCODER_B_PIN_RIGHT_A_PIN | GPIO_ENCODER_B_PIN_RIGHT_B_PIN);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

void EncoderHal_HandleGpioIRQ(void)
{
    const uint32_t left_pins = LEFT_ENCODER_A_PIN | LEFT_ENCODER_B_PIN;
    const uint32_t right_pins = RIGHT_ENCODER_A_PIN | RIGHT_ENCODER_B_PIN;
    const uint32_t left_status =
        DL_GPIO_getEnabledInterruptStatus(LEFT_ENCODER_PORT, left_pins);
    const uint32_t right_status =
        DL_GPIO_getEnabledInterruptStatus(RIGHT_ENCODER_PORT, right_pins);

    if ((left_status != 0u) || (right_status != 0u)) {
        ++s_gpio_irq_count;
    }

    if (left_status & LEFT_ENCODER_A_PIN) {
        DL_GPIO_clearInterruptStatus(LEFT_ENCODER_PORT, LEFT_ENCODER_A_PIN);
        s_count[ENCODER_HAL_LEFT] += (LEFT_ENCODER_READ_A ^ LEFT_ENCODER_READ_B) ? 1 : -1;
    }
    if (left_status & LEFT_ENCODER_B_PIN) {
        DL_GPIO_clearInterruptStatus(LEFT_ENCODER_PORT, LEFT_ENCODER_B_PIN);
        s_count[ENCODER_HAL_LEFT] += (LEFT_ENCODER_READ_A ^ LEFT_ENCODER_READ_B) ? -1 : 1;
    }
    if (right_status & RIGHT_ENCODER_A_PIN) {
        DL_GPIO_clearInterruptStatus(RIGHT_ENCODER_PORT, RIGHT_ENCODER_A_PIN);
        s_count[ENCODER_HAL_RIGHT] += (RIGHT_ENCODER_READ_A ^ RIGHT_ENCODER_READ_B) ? 1 : -1;
    }
    if (right_status & RIGHT_ENCODER_B_PIN) {
        DL_GPIO_clearInterruptStatus(RIGHT_ENCODER_PORT, RIGHT_ENCODER_B_PIN);
        s_count[ENCODER_HAL_RIGHT] += (RIGHT_ENCODER_READ_A ^ RIGHT_ENCODER_READ_B) ? -1 : 1;
    }
}

int32_t EncoderHal_GetCount(encoder_hal_id_t id)
{
    return s_count[id];
}

uint8_t EncoderHal_GetRawA1(void)
{
    return (DL_GPIO_readPins(GPIO_ENCODER_A_PORT, GPIO_ENCODER_A_PIN_LEFT_A_PIN) ==
            GPIO_ENCODER_A_PIN_LEFT_A_PIN)
        ? 1u
        : 0u;
}

uint8_t EncoderHal_GetRawA2(void)
{
    return (DL_GPIO_readPins(GPIO_ENCODER_A_PORT, GPIO_ENCODER_A_PIN_LEFT_B_PIN) ==
            GPIO_ENCODER_A_PIN_LEFT_B_PIN)
        ? 1u
        : 0u;
}

uint8_t EncoderHal_GetRawB1(void)
{
    return (DL_GPIO_readPins(GPIO_ENCODER_B_PORT, GPIO_ENCODER_B_PIN_RIGHT_A_PIN) ==
            GPIO_ENCODER_B_PIN_RIGHT_A_PIN)
        ? 1u
        : 0u;
}

uint8_t EncoderHal_GetRawB2(void)
{
    return (DL_GPIO_readPins(GPIO_ENCODER_B_PORT, GPIO_ENCODER_B_PIN_RIGHT_B_PIN) ==
            GPIO_ENCODER_B_PIN_RIGHT_B_PIN)
        ? 1u
        : 0u;
}

uint32_t EncoderHal_GetGpioIrqCount(void)
{
    return s_gpio_irq_count;
}

uint32_t EncoderHal_GetSampleTickCount(void)
{
    return s_sample_tick_count;
}

void EncoderHal_OnSampleTick(void)
{
    ++s_sample_tick_count;
}
