/**
 * @file lsm6_driver.c
 * @brief
 * @author Mathieu Pardoux, 2025
 */

#include "lsm6_driver.h"
#include "main.h"

// --- HELPER FUNCTIONS ---
static inline void lsm6_cs_low(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
}

static inline void lsm6_cs_high(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
}

static LSM6_Status lsm6_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & 0x7F, val };

    lsm6_cs_low();
    if (HAL_SPI_Transmit(&hspi2, tx, 2, 20) != HAL_OK) {
        lsm6_cs_high();
        return LSM6_ERROR;
    }
    lsm6_cs_high();
    return LSM6_OK;
}

static LSM6_Status lsm6_read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t tx[2] = { 0x80u | (reg & 0x7Fu), 0x00 };
    uint8_t rx[2] = { 0 };

    lsm6_cs_low();
    if (HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, 20) != HAL_OK) {
        lsm6_cs_high();
        return LSM6_ERROR;
    }
    lsm6_cs_high();

    *val = rx[1];
    return LSM6_OK;
}

LSM6_Status lsm6_check_whoami(void)
{
    uint8_t tx[2] = {
        (uint8_t)(0x80u | (LSM6_REG_WHO_AM_I & 0x7Fu)),
        0x00
    };
    uint8_t rx[2] = { 0 };

    lsm6_cs_low();
    if (HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, 20) != HAL_OK) {
        lsm6_cs_high();
        return LSM6_ERROR;
    }
    lsm6_cs_high();

    uint8_t whoami = rx[1];
    return (whoami == LSM6_WHO_AM_I_VAL) ? LSM6_OK : LSM6_ERROR;
}

LSM6_Status lsm6_configure(LSM6_Mode mode)
{
    uint8_t ctrl1 = 0;
    uint8_t ctrl2 = 0;

    if (lsm6_read_reg(LSM6_REG_CTRL1, &ctrl1) != LSM6_OK) return LSM6_ERROR;
    if (lsm6_read_reg(LSM6_REG_CTRL2, &ctrl2) != LSM6_OK) return LSM6_ERROR;

    // Power down the sensor
    ctrl1 &= ~0x0Fu;
    ctrl2 &= ~0x0Fu;

    if (lsm6_write_reg(LSM6_REG_CTRL1, ctrl1) != LSM6_OK) return LSM6_ERROR;
    if (lsm6_write_reg(LSM6_REG_CTRL2, ctrl2) != LSM6_OK) return LSM6_ERROR;

    // Configure mode + ODR
    switch (mode) {

    case LSM6_HIGH_MODE:
        // 15Hz gyro and accelerometer
        ctrl1 = (uint8_t)((0x0u << 4) | 0x04u);
        ctrl2 = (uint8_t)((0x0u << 4) | 0x04u);
        if (lsm6_write_reg(LSM6_REG_CTRL1, ctrl1) != LSM6_OK) return LSM6_ERROR;
        if (lsm6_write_reg(LSM6_REG_CTRL2, ctrl2) != LSM6_OK) return LSM6_ERROR;
        return LSM6_OK;

    case LSM6_SLEEP_MODE:
      // Turn accelerometer ON in low power, gyro OFF 
      ctrl1 = (uint8_t)((0x4u << 4) | 0x03u); // 0x44
      ctrl2 = 0x00u;
      if (lsm6_write_reg(LSM6_REG_CTRL1, ctrl1) != LSM6_OK) return LSM6_ERROR;
      if (lsm6_write_reg(LSM6_REG_CTRL2, ctrl2) != LSM6_OK) return LSM6_ERROR;

      uint8_t ff_ths = 0x03u;
      uint8_t ff_dur_6bits = 1u;

      // Enables basic interrupts (bit 1 50h at INTERRUPTS_ENABLE)
      uint8_t fn_en = 0;
      if (lsm6_read_reg(0x50, &fn_en) != LSM6_OK) return LSM6_ERROR;
      fn_en |= (1u << 7);
      if (lsm6_write_reg(0x50, fn_en) != LSM6_OK) return LSM6_ERROR;

      // Program WAKE_UP_DUR (5Ch)
      uint8_t wud = 0;
      if (lsm6_read_reg(0x5C, &wud) != LSM6_OK) return LSM6_ERROR;
      if (ff_dur_6bits & 0x20u) wud |=  (1u << 7);  // FF_DUR_5
      else                      wud &= ~(1u << 7);
      if (lsm6_write_reg(0x5C, wud) != LSM6_OK) return LSM6_ERROR;

      // Free fall complete configuration 
      uint8_t ff = 0;
      uint8_t ff_dur_lo5 = (uint8_t)(ff_dur_6bits & 0x1Fu);
      ff = (uint8_t)((ff_dur_lo5 << 3) & 0xF8u) | (ff_ths & 0x07u);
      if (lsm6_write_reg(0x5D, ff) != LSM6_OK) return LSM6_ERROR; 

      // Route free-fall to INT1
      uint8_t md1 = 0;
      if (lsm6_read_reg(0x5E, &md1) != LSM6_OK) return LSM6_ERROR;
      md1 |= (1u << 4); // 0x5E table order shows INT1_FF is bit 4
      if (lsm6_write_reg(0x5E, md1) != LSM6_OK) return LSM6_ERROR;
      return LSM6_OK;

    default:
        return LSM6_ERROR;
    }


    return LSM6_OK;
}

static inline int16_t iabs16(int16_t v) { return (v < 0) ? (uint16_t)(-v) : (uint16_t)v; }

LSM6_Status lsm6_read(LSM6_Data *data)
{
    uint8_t tx[15] = { (uint8_t)(0x80 | LSM6_REG_OUTX_L_G) };
    uint8_t rx[15] = {0};

    // remaining bytes are dummy clocks
    for (int i = 1; i < 15; i++) tx[i] = 0x00;

    lsm6_cs_low();
    if (HAL_SPI_TransmitReceive(&hspi2, tx , rx, 15, 20) != HAL_OK) {
        lsm6_cs_high();
        return LSM6_ERROR;
    }
    lsm6_cs_high();

    // rx[0] is garbage (shifted out during address phase)
    const uint8_t *d = &rx[1];

    data->gx = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    data->gy = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    data->gz = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
    data->ax = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
    data->ay = (int16_t)((uint16_t)d[8] | ((uint16_t)d[9] << 8));
    data->az = (int16_t)((uint16_t)d[10] | ((uint16_t)d[11] << 8));

    data->a_amp = iabs16(data->ax) + iabs16(data->ay) + iabs16(data->az);
    data->g_amp = iabs16(data->gx) + iabs16(data->gy) + iabs16(data->gz);

    return LSM6_OK;
}