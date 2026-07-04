/**
 * ============================================================
 * imu_app.h — EFR32MG24 GSDK
 * 1x LSM6DS3 (IMU) + FSR-402 + BLE GATT Server
 * Chuyen tu ESP32 Arduino sang Silicon Labs GSDK
 * ============================================================
 * Yeu cau Software Components trong Simplicity Studio:
 * - Bluetooth > OTA DFU (tuy chon)
 * - Bluetooth > GATT > Custom GATT (them 1 characteristic: sensor_data)
 * - Platform > Driver > I2CSPM
 * - Platform > Peripheral > IADC   (them moi - doc FSR-402)
 * - Platform > Service > NVM3
 * - Platform > Service > Sleeptimer
 * - Platform > Driver > Button (tuy chon)
 * - Services > IO Stream > USART (de debug)
 * - app_log (de dung app_log_info)
 * ============================================================
 */
#ifndef IMU_APP_H
#define IMU_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "sl_bluetooth.h"

// ── GATT Attribute handles ───────────────────────────────────
// Cac gia tri nay duoc sinh ra tu file gatt_db.btconf
// Sau khi tao GATT trong Simplicity Studio, thay bang gia tri thuc
// Tim trong file gatt_db.h sau khi build
// [SUA] Chi con 1 characteristic du lieu (IMU + FSR gop chung 1 JSON)
#define GATTDB_SENSOR_CHAR gattdb_sensor_data // placeholder
#define GATTDB_GPS_CHAR    gattdb_gps_setpoint // placeholder

// ── Cau hinh chân I2C (chinh theo board thuc te) ────────────
// xG24 Dev Kit (BRD2601B):
// I2C0: SDA = PC5 (pin 11), SCL = PC6 (pin 13)
// xG24 Explorer Kit (BRD2703A):
// I2C0: SDA = PA6, SCL = PA7
// Board tu thiet ke: chinh theo schematic
#define IMU_I2C_INSTANCE I2C0
#define IMU_SDA_PORT     gpioPortB
#define IMU_SDA_PIN      5
#define IMU_SCL_PORT     gpioPortB
#define IMU_SCL_PIN      4

// ── Chan button calibrate ────────────────────────────────────
// xG24 Dev Kit: BTN0 = PB2, BTN1 = PB3
#define BTN_PORT gpioPortB
#define BTN_PIN  2

// ── Dia chi I2C cua LSM6DS3 ──────────────────────────────────
// [SUA] Chi con 1 IMU -> dung 1 dia chi (SDO noi GND hoac 3.3V tuy board)
#define IMU_ADDR 0x6A // SDO -> GND

// ── Thanh ghi LSM6DS3 ────────────────────────────────────────
#define REG_WHO_AM_I    0x0F
#define REG_CTRL1_XL    0x10
#define REG_CTRL2_G     0x11
#define REG_CTRL6_C     0x15
#define REG_CTRL7_G     0x16
#define REG_OUTX_L_G    0x22
#define REG_OUTX_L_XL   0x28
#define REG_X_OFS_USR   0x73
#define REG_Y_OFS_USR   0x74
#define REG_Z_OFS_USR   0x75

// ── NVM3 Keys (thay the Preferences) ────────────────────────
// NVM3 dung key 20-bit (0x00000 - 0xFFFFF)
// Dat vung rieng tranh xung dot voi stack BLE
// [SUA] Chi con 1 IMU -> chi con 1 key offset
#define NVM3_KEY_IMU_BASE 0x10000UL // 6 float: ax,ay,az,gx,gy,gz
#define NVM3_KEY_VALID    0x10020UL // flag kiem tra da calib chua

// ── Timer handle ─────────────────────────────────────────────
// Simplicity Studio soft timer slot (0-15)
#define TIMER_IMU_READ       0 // doc IMU + FSR moi SEND_INTERVAL ms
#define TIMER_FILTER_UPDATE  1 // cap nhat filter nhanh hon

// ── Cau hinh tham so ─────────────────────────────────────────
#define SEND_INTERVAL_MS    200  // gui BLE moi 200ms
#define FILTER_INTERVAL_MS  10   // cap nhat comp filter moi 10ms
#define ALPHA               0.96f
#define CALIB_SAMPLES       200
#define TARE_SAMPLES        100
#define DEAD_ZONE_DEG       0.3f
#define RAW_ACCEL_DZ        0.1f
#define RAW_GYRO_DZ         0.2f
#define HEEL_STRIKE_THR     1.8f
#define STEP_DEBOUNCE_MS    250
#define USER_HEIGHT_M       1.74f
#define STRIDE_COEFF        0.415f

// ── API functions ─────────────────────────────────────────────
void imu_app_init(void);
void imu_app_on_bt_event(sl_bt_msg_t *evt);
void imu_app_process_action(void);

#ifdef __cplusplus
}
#endif

#endif // IMU_APP_H