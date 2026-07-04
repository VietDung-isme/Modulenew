/**
 * imu_sensor.h — LSM6DS3 driver header cho EFR32MG24 GSDK
 */

#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include <stdint.h>
#include "sl_status.h"
#include "imu_app.h"

// ── Struct du lieu doc tu sensor ────────────────────────────
typedef struct {
  float ax, ay, az;   // g
  float gx, gy, gz;   // dps
} lsm6ds3_data_t;

// ── Struct gyro offset (bu phan mem) ────────────────────────
typedef struct {
  float gx, gy, gz;
} gyro_offset_t;

// ── Struct dai dien 1 IMU ────────────────────────────────────
typedef struct {
  uint8_t      addr;
  gyro_offset_t goff;
} lsm6ds3_t;

// ── API ──────────────────────────────────────────────────────
sl_status_t lsm6ds3_init(lsm6ds3_t *dev, uint8_t i2c_addr);
sl_status_t lsm6ds3_enable_gyro_hpf(lsm6ds3_t *dev);
sl_status_t lsm6ds3_set_accel_hw_offset(lsm6ds3_t *dev,
                                          float ox, float oy, float oz);
sl_status_t lsm6ds3_read_all(lsm6ds3_t *dev, lsm6ds3_data_t *out);
sl_status_t lsm6ds3_read_temp(lsm6ds3_t *dev, float *temp_c);

#endif
