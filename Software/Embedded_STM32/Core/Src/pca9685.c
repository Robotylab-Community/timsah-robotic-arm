#include "pca9685.h"

#define REG_MODE1        0x00
#define REG_MODE2        0x01
#define REG_LED0_ON_L    0x06
#define REG_ALL_OFF_H    0xFD
#define REG_PRESCALE     0xFE

#define MODE1_RESTART    0x80
#define MODE1_AI         0x20   /* register auto-increment */
#define MODE1_SLEEP      0x10
#define MODE2_OUTDRV     0x04   /* totem-pole outputs */
#define LED_FULL         0x10   /* bit 4 of ON_H / OFF_H */

#define I2C_TIMEOUT_MS   10

static I2C_HandleTypeDef *bus;
static uint32_t prescale_plus_1 = 122;   /* 50 Hz at 25 MHz */

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(bus, PCA9685_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_Init(I2C_HandleTypeDef *hi2c, uint16_t freq_hz)
{
  HAL_StatusTypeDef st;
  bus = hi2c;

  st = HAL_I2C_IsDeviceReady(bus, PCA9685_ADDR, 3, I2C_TIMEOUT_MS);
  if (st != HAL_OK) return st;

  /* prescale = round(osc / (4096 * freq)) - 1; only writable while asleep. */
  prescale_plus_1 = (PCA9685_OSC_HZ + 2048UL * freq_hz) / (4096UL * freq_hz);
  if (prescale_plus_1 < 4) prescale_plus_1 = 4;
  if (prescale_plus_1 > 256) prescale_plus_1 = 256;

  if ((st = write_reg(REG_MODE1, MODE1_SLEEP | MODE1_AI)) != HAL_OK) return st;
  if ((st = write_reg(REG_PRESCALE, (uint8_t)(prescale_plus_1 - 1))) != HAL_OK) return st;
  if ((st = write_reg(REG_MODE2, MODE2_OUTDRV)) != HAL_OK) return st;
  if ((st = PCA9685_AllOff()) != HAL_OK) return st;
  if ((st = write_reg(REG_MODE1, MODE1_AI)) != HAL_OK) return st;
  HAL_Delay(1);   /* oscillator needs 500 us after leaving sleep */
  return write_reg(REG_MODE1, MODE1_AI | MODE1_RESTART);
}

HAL_StatusTypeDef PCA9685_SetPulseUs(uint8_t channel, uint16_t pulse_us)
{
  if (channel > 15) return HAL_ERROR;
  /* One tick = (prescale + 1) / osc seconds. */
  uint32_t ticks = (uint32_t)pulse_us * (PCA9685_OSC_HZ / 1000UL) / (prescale_plus_1 * 1000UL);
  if (ticks > 4095) ticks = 4095;
  uint8_t data[4] = {0, 0, (uint8_t)(ticks & 0xFF), (uint8_t)(ticks >> 8)};
  return HAL_I2C_Mem_Write(bus, PCA9685_ADDR, REG_LED0_ON_L + 4 * channel,
                           I2C_MEMADD_SIZE_8BIT, data, 4, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_SetOff(uint8_t channel)
{
  if (channel > 15) return HAL_ERROR;
  uint8_t data[4] = {0, 0, 0, LED_FULL};
  return HAL_I2C_Mem_Write(bus, PCA9685_ADDR, REG_LED0_ON_L + 4 * channel,
                           I2C_MEMADD_SIZE_8BIT, data, 4, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef PCA9685_AllOff(void)
{
  return write_reg(REG_ALL_OFF_H, LED_FULL);
}
