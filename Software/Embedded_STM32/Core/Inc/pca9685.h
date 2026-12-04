#ifndef PCA9685_H
#define PCA9685_H

#include "stm32f1xx_hal.h"

/* 7-bit address 0x40 (A0..A5 not bridged), shifted for HAL. */
#define PCA9685_ADDR      (0x40 << 1)

/* Nominal internal oscillator. Many cheap modules run at 25..27 MHz:
 * if servos sit slightly off, measure the PWM period and adjust this. */
#define PCA9685_OSC_HZ    25000000UL

HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c, uint16_t freq_hz);
/* Pulse width in microseconds on channel 0..15. */
HAL_StatusTypeDef PCA9685_SetPulseUs(uint8_t channel, uint16_t pulse_us);
/* Channel fully off: the servo goes limp. */
HAL_StatusTypeDef PCA9685_SetOff(uint8_t channel);
HAL_StatusTypeDef PCA9685_AllOff(void);

#endif /* PCA9685_H */
