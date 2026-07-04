/**
 * ============================================================
 * imu_sensor.c — LSM6DS3 driver cho EFR32MG24 GSDK
 * Su dung:  sl_i2cspm (I2CSPM driver cua Silicon Labs)
 * ============================================================
 * CHANGELOG (cac bug da sua):
 *
 * [FIX 1] i2c_read_reg: dung bien reg_buf local thay vi &reg
 *         (tranh pointer vao tham so stack, an toan hon voi DMA)
 *
 * [FIX 2] lsm6ds3_init: in WHO_AM_I truoc khi check de debug;
 *         chap nhan ca 0x69 (LSM6DS3) va 0x6C (LSM6DSO variant)
 *
 * [FIX 3] lsm6ds3_init: sua dung sc |= sai sau khi sc != OK —
 *         dung bien rieng cho tung write, tra loi ro rang hon
 *
 * [FIX 4] lsm6ds3_read_all: cast (uint8_t) truoc khi shift <<8
 *         tranh undefined behavior khi raw[x] co bit7=1 (int promotion)
 *
 * [FIX 5] ACCEL_SENS chinh xac: 0.122 mg/LSB = 0.000122f g/LSB (giu nguyen,
 *         da dung) — them comment ro rang de khong nham voi ±2g (0.000061f)
 * ============================================================
 */

#include "imu_sensor.h"
#include "imu_app.h"
#include "sl_i2cspm.h"
#include "sl_sleeptimer.h"
#include "app_log.h"
#include <math.h>
#include <string.h>
#include <stddef.h>
#include "sl_i2cspm_instances.h"

// ── I2CSPM instance — doi ten neu can thiet ─────────────────
// Mo file sl_i2cspm_instances.h de xem dung ten gi
// Vi du: sl_i2cspm_mikroe, sl_i2cspm_sensor, sl_i2cspm_inst0
#define IMU_I2C   sl_i2cspm_mikroe

// ────────────────────────────────────────────────────────────
//  I2C Write: [addr_W] [reg] [val]
// ────────────────────────────────────────────────────────────
static sl_status_t i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
  I2C_TransferSeq_TypeDef seq;
  uint8_t buf[2] = { reg, val };

  seq.addr        = (uint16_t)(addr << 1);
  seq.flags       = I2C_FLAG_WRITE;
  seq.buf[0].data = buf;
  seq.buf[0].len  = 2;
  seq.buf[1].data = NULL;
  seq.buf[1].len  = 0;

  if (I2CSPM_Transfer(IMU_I2C, &seq) == i2cTransferDone) {
    return SL_STATUS_OK;
  }
  return SL_STATUS_FAIL;
}

// ────────────────────────────────────────────────────────────
//  I2C Read: [addr_W] [reg] → [addr_R] [data x len]
//  [FIX 1] Dung reg_buf local, khong lay &reg (tham so stack)
// ────────────────────────────────────────────────────────────
static sl_status_t i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len)
{
  I2C_TransferSeq_TypeDef seq;
  uint8_t reg_buf = reg;  // FIX 1: bien local, an toan voi DMA

  seq.addr        = (uint16_t)(addr << 1);
  seq.flags       = I2C_FLAG_WRITE_READ;
  seq.buf[0].data = &reg_buf;
  seq.buf[0].len  = 1;
  seq.buf[1].data = data;
  seq.buf[1].len  = len;

  if (I2CSPM_Transfer(IMU_I2C, &seq) == i2cTransferDone) {
    return SL_STATUS_OK;
  }
  return SL_STATUS_FAIL;
}

// ────────────────────────────────────────────────────────────
//  LSM6DS3 Init
//  [FIX 2] In WHO_AM_I truoc khi check de de debug
//  [FIX 3] Xu ly loi ro rang tung buoc, khong dung sc |= sau fail
// ────────────────────────────────────────────────────────────
sl_status_t lsm6ds3_init(lsm6ds3_t *dev, uint8_t i2c_addr)
{
  dev->addr = i2c_addr;
  memset(&dev->goff, 0, sizeof(dev->goff));

  // --- Kiem tra WHO_AM_I ---
  uint8_t who = 0;
  sl_status_t sc = i2c_read_reg(dev->addr, REG_WHO_AM_I, &who, 1);

  // FIX 2: In ra du lieu thu duoc truoc khi check
  app_log_info("[IMU 0x%02X] WHO_AM_I = 0x%02X (mong: 0x69)\r\n", dev->addr, who);

  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] I2C doc WHO_AM_I that bai — kiem tra day SDA/SCL va ten IMU_I2C\r\n", dev->addr);
    return SL_STATUS_FAIL;
  }

  // FIX 2: Chap nhan 0x69 (LSM6DS3) va 0x6C (LSM6DSO)
  if (who != 0x69 && who != 0x6C) {
    app_log_error("[IMU 0x%02X] WHO_AM_I sai (0x%02X). 0x00=I2C fail, 0xFF=khong co thiet bi\r\n",
                  dev->addr, who);
    return SL_STATUS_FAIL;
  }

  // FIX 3: Kiem tra tung write rieng biet
  // CTRL1_XL: ODR=104Hz, FS=±4g, BW=200Hz → 0x48
  sc = i2c_write_reg(dev->addr, REG_CTRL1_XL, 0x48);
  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] Ghi CTRL1_XL that bai\r\n", dev->addr);
    return SL_STATUS_FAIL;
  }

  // CTRL2_G: ODR=104Hz, FS=±500dps → 0x44
  sc = i2c_write_reg(dev->addr, REG_CTRL2_G, 0x44);
  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] Ghi CTRL2_G that bai\r\n", dev->addr);
    return SL_STATUS_FAIL;
  }

  // Cho sensor on dinh sau khi config
  sl_sleeptimer_delay_millisecond(20);

  app_log_info("[IMU 0x%02X] Init OK — CTRL1_XL=0x48, CTRL2_G=0x44\r\n", dev->addr);
  return SL_STATUS_OK;
}

// ────────────────────────────────────────────────────────────
//  HPF Gyro — CTRL7_G bit6=HP_G_EN, bit5:4=HPM=00 (16mHz)
// ────────────────────────────────────────────────────────────
sl_status_t lsm6ds3_enable_gyro_hpf(lsm6ds3_t *dev)
{
  uint8_t val = 0;
  sl_status_t sc = i2c_read_reg(dev->addr, REG_CTRL7_G, &val, 1);
  if (sc != SL_STATUS_OK) return sc;

  val |=  0x40;   // set   HP_G_EN   (bit 6)
  val &= ~0x30;   // clear HPM1:0    (bit 5:4) → 16mHz cutoff

  sc = i2c_write_reg(dev->addr, REG_CTRL7_G, val);
  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] Ghi CTRL7_G HPF that bai\r\n", dev->addr);
    return sc;
  }

  app_log_info("[IMU 0x%02X] HPF Gyro bat (cutoff 16mHz)\r\n", dev->addr);
  return SL_STATUS_OK;
}

// ────────────────────────────────────────────────────────────
//  Hardware Offset Accel — USR_OFF_W=1 → 0.015625 g/LSB
// ────────────────────────────────────────────────────────────
sl_status_t lsm6ds3_set_accel_hw_offset(lsm6ds3_t *dev, float ox, float oy, float oz)
{
  // Bat USR_OFF_W (bit 3 cua CTRL6_C) de dung do phan giai lon hon
  uint8_t ctrl6 = 0;
  sl_status_t sc = i2c_read_reg(dev->addr, REG_CTRL6_C, &ctrl6, 1);
  if (sc != SL_STATUS_OK) return sc;

  sc = i2c_write_reg(dev->addr, REG_CTRL6_C, ctrl6 | 0x08);
  if (sc != SL_STATUS_OK) return sc;

  // Chuyen offset (g) → LSB (1 LSB = 0.015625 g), clamp [-128, +127]
  const float LSB = 0.015625f;
  int8_t xL = (ox < -2.0f)      ? -128 : (ox > 1.984375f)  ? 127 : (int8_t)(-ox / LSB);
  int8_t yL = (oy < -2.0f)      ? -128 : (oy > 1.984375f)  ? 127 : (int8_t)(-oy / LSB);
  int8_t zL = (oz < -2.0f)      ? -128 : (oz > 1.984375f)  ? 127 : (int8_t)(-oz / LSB);

  sc  = i2c_write_reg(dev->addr, REG_X_OFS_USR, (uint8_t)xL);
  sc |= i2c_write_reg(dev->addr, REG_Y_OFS_USR, (uint8_t)yL);
  sc |= i2c_write_reg(dev->addr, REG_Z_OFS_USR, (uint8_t)zL);

  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] Ghi accel HW offset that bai\r\n", dev->addr);
    return SL_STATUS_FAIL;
  }

  app_log_info("[IMU 0x%02X] Accel HW offset set: X=%+.4f Y=%+.4f Z=%+.4f g\r\n",
               dev->addr, ox, oy, oz);
  return SL_STATUS_OK;
}

// ────────────────────────────────────────────────────────────
//  Doc 6 truc raw (accel + gyro) — 12 byte lien tiep
//  [FIX 4] Cast (uint8_t) truoc khi shift de tranh sign-extension bug
// ────────────────────────────────────────────────────────────
sl_status_t lsm6ds3_read_all(lsm6ds3_t *dev, lsm6ds3_data_t *out)
{
  uint8_t raw[12];

  // Doc 12 byte lien tiep bat dau tu OUTX_L_G (0x22)
  // Thu tu: GX_L GX_H GY_L GY_H GZ_L GZ_H AX_L AX_H AY_L AY_H AZ_L AZ_H
  sl_status_t sc = i2c_read_reg(dev->addr, REG_OUTX_L_G, raw, 12);
  if (sc != SL_STATUS_OK) {
    app_log_error("[IMU 0x%02X] Doc raw data that bai\r\n", dev->addr);
    return sc;
  }

  // FIX 4: Cast sang (uint8_t) truoc khi shift <<8
  // Neu khong cast: raw[x] la uint8_t nhung (raw[x] << 8) se bi integer promotion
  // thanh int, neu bit7=1 se bi sign-extend sai ket qua khi OR voi byte thap
  int16_t gx_raw = (int16_t)(((uint8_t)raw[1]  << 8) | (uint8_t)raw[0]);
  int16_t gy_raw = (int16_t)(((uint8_t)raw[3]  << 8) | (uint8_t)raw[2]);
  int16_t gz_raw = (int16_t)(((uint8_t)raw[5]  << 8) | (uint8_t)raw[4]);
  int16_t ax_raw = (int16_t)(((uint8_t)raw[7]  << 8) | (uint8_t)raw[6]);
  int16_t ay_raw = (int16_t)(((uint8_t)raw[9]  << 8) | (uint8_t)raw[8]);
  int16_t az_raw = (int16_t)(((uint8_t)raw[11] << 8) | (uint8_t)raw[10]);

  // Do nhay cam theo datasheet LSM6DS3:
  //   Gyro  ±500  dps  → 17.5  mdps/LSB = 0.0175  dps/LSB
  //   Accel ±4    g    → 0.122 mg/LSB   = 0.000122 g/LSB
  // (Neu dung ±2g thi ACCEL_SENS = 0.000061f, ±8g = 0.000244f)
  const float GYRO_SENS  = 0.0175f;    // dps/LSB tai FS=±500dps  (CTRL2_G=0x44)
  const float ACCEL_SENS = 0.000122f;  // g/LSB   tai FS=±4g      (CTRL1_XL=0x48)

  out->gx = (float)gx_raw * GYRO_SENS;
  out->gy = (float)gy_raw * GYRO_SENS;
  out->gz = (float)gz_raw * GYRO_SENS;
  out->ax = (float)ax_raw * ACCEL_SENS;
  out->ay = (float)ay_raw * ACCEL_SENS;
  out->az = (float)az_raw * ACCEL_SENS;

  // Debug: bo comment dong duoi de kiem tra gia tri raw khi can
 // app_log_info("[IMU 0x%02X] AX=%.3f AY=%.3f AZ=%.3f GX=%.2f GY=%.2f GZ=%.2f\r\n",
  //dev->addr, out->ax, out->ay, out->az, out->gx, out->gy, out->gz);

  return SL_STATUS_OK;
}

// ────────────────────────────────────────────────────────────
//  Doc nhiet do chip (OUT_TEMP_L = 0x20)
//  Cong thuc: T(°C) = raw/16 + 25
// ────────────────────────────────────────────────────────────
sl_status_t lsm6ds3_read_temp(lsm6ds3_t *dev, float *temp_c)
{
  uint8_t raw[2];
  sl_status_t sc = i2c_read_reg(dev->addr, 0x20, raw, 2);
  if (sc != SL_STATUS_OK) return sc;

  int16_t t_raw = (int16_t)(((uint8_t)raw[1] << 8) | (uint8_t)raw[0]);
  *temp_c = (float)t_raw / 16.0f + 25.0f;
  return SL_STATUS_OK;
}