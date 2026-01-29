/**
 * @file stts22h_driver.h
 * @brief STTS22H Temperature Sensor Driver
 * @author Philipp Schilk, 2023
 */
#ifndef LSM6_DRIVER_H_
#define LSM6_DRIVER_H_

#include <stdbool.h>
#include <stdint.h>
#define TODO 0 // This stops from 'TODO's in the code from throwing compiler errors.

// ===== Registers =============================================================

// WHO_AM_I (R) at 0x0F, fixed value 0x71
#define LSM6_REG_WHO_AM_I   0x0F
#define LSM6_WHO_AM_I_VAL   0x71
// Common control regs
#define LSM6_REG_CTRL1      0x10
#define LSM6_REG_CTRL2      0x11
#define LSM6_REG_CTRL3      0x12
// Data registers (gyro starts at 0x22, accel at 0x28)
// Each measure is a 16bit signed integer e.g. 0x22 (low byte) 0x23 (high byte)
// From 0x22 pitch (X), 0x24 roll (Y), 0x26 yaw (Z)
#define LSM6_REG_OUTX_L_G   0x22
// From 0x28 Z acc, Y, X
#define LSM6_REG_OUTZ_L_A   0x28

#define LSM6_CTRL3_IF_INC  (1 << 2)

#define LSM6_A_THRESH 14000
#define LSM6_G_THRESH 70000
// ===== Types =================================================================

typedef enum {
  LSM6_OK = 0,
  LSM6_ERROR = 1,
} LSM6_Status;

typedef enum {
  LSM6_HIGH_MODE,
  LSM6_SLEEP_MODE,
} LSM6_Mode;

typedef enum {
  HIGH_STATE,
  SLEEP_STATE,
  
} LSM6_state;

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    uint16_t a_amp, g_amp;
} LSM6_Data;
// ===== Functions =============================================================
LSM6_Status lsm6_check_whoami(void);
LSM6_Status lsm6_configure(LSM6_Mode mode);
LSM6_Status lsm6_read_imu_raw(LSM6_Data *data); 
LSM6_Status lsm6_read_accel_raw(int16_t *ax, int16_t *ay, int16_t *az); 
LSM6_Status lsm6_read_gyro_raw(int16_t *gx, int16_t *gy, int16_t *gz);


#endif /* LSM6_DRIVER_H_ */
