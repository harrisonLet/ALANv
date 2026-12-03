#pragma once
#include "system.h"

// Frees an I2C bus that a sensor holds stuck (SDA low after a glitch or a reset in the middle of a read), then sets
// the peripheral up again with the settings already in i2c->Init. Takes well under 1 ms. A driver calls it after
// I2C_RECOVER_AFTER failed transfers in a row.
#define I2C_RECOVER_AFTER 5u
HAL_StatusTypeDef i2cRecover(I2C_HandleTypeDef *i2c, GPIO_TypeDef *port, uint16_t scl, uint16_t sda, uint8_t af, uint32_t pull);
