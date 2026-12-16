#include "i2cRecover.h"

// About 5 us at 64 MHz: a 100 kHz-ish bit-banged clock. Slaves accept any slower clock, so it need not be exact
static void halfBit(void) { for (volatile uint32_t i = 0; i < 80u; i++) {} }

HAL_StatusTypeDef i2cRecover(I2C_HandleTypeDef *i2c, GPIO_TypeDef *port, uint16_t scl, uint16_t sda, uint8_t af, uint32_t pull)
{
    HAL_I2C_DeInit(i2c);

    // Drive the pins by hand, open drain, both released
    HAL_GPIO_WritePin(port, scl | sda, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = { .Pin = scl | sda, .Mode = GPIO_MODE_OUTPUT_OD, .Pull = pull, .Speed = GPIO_SPEED_FREQ_LOW };
    HAL_GPIO_Init(port, &gpio);
    halfBit();

    // A slave stuck mid-byte lets SDA go within 9 clocks
    for (uint8_t i = 0; i < 9 && HAL_GPIO_ReadPin(port, sda) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET); halfBit();
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);   halfBit();
    }

    // START then STOP (SDA falls, then rises, with SCL high) so every slave goes back to idle
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET); halfBit();
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);   halfBit();

    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Alternate = af;
    HAL_GPIO_Init(port, &gpio);
    return HAL_I2C_Init(i2c);
}
