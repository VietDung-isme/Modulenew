/**
 * ============================================================
 * fsr_sensor.h — EFR32MG24 GSDK
 * Doc 4x FSR-402 (4 vi tri khac nhau) qua IADC SCAN MODE
 * Bang calib dung DIEN AP (mV) thay vi ma ADC tho
 * ============================================================
 * Moi FSR mac theo mach chia ap rieng:
 *
 *      VDD (3.3V)
 *        |
 *      FSR-402 (vi tri i)
 *        |
 *        +------> Chan IADC (fsrPosInputs[i])
 *        |
 *      R_pulldown (10k, xem FSR_PULLDOWN_OHM)
 *        |
 *       GND
 *
 * IADC scan mode cho phep quet lien tiep 4 kenh trong 1 lan
 * trigger (iadcCmdStartScan) - nhanh va gon hon 4 lan single mode.
 *
 * Yeu cau Software Components trong Simplicity Studio:
 * - Platform > Peripheral > IADC
 * ============================================================
 */
#ifndef FSR_SENSOR_H
#define FSR_SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "em_iadc.h"

// ── So luong FSR ──────────────────────────────────────────────────
#define NUM_FSR_SENSORS 4

// ── Chan ADC cho tung FSR (chinh theo board thuc te) ──────────────
// [QUAN TRONG] Chon 4 chan analog-capable con trong tren BRD2703A,
// doi chieu lai voi schematic / EXP header thuc te cua ban.
// Vi du dat ten theo vi tri gan (giay/de giay):
//   FSR1 = got chan (heel)
//   FSR2 = ngon cai (big toe)
//   FSR3 = canh ngoai ban chan (lateral)
//   FSR4 = giua ban chan (midfoot)
#define FSR1_POS_INPUT  iadcPosInputPortBPin0
#define FSR2_POS_INPUT  iadcPosInputPortCPin5
#define FSR3_POS_INPUT  iadcPosInputPortCPin6
#define FSR4_POS_INPUT  iadcPosInputPortCPin7
#define FSR_NEG_INPUT   iadcNegInputGnd

// ── Thong so mach chia ap (dung chung cho ca 4 kenh) ──────────────
#define FSR_VDD_MV        3300.0f
#define FSR_PULLDOWN_OHM  10000.0f
#define FSR_ADC_MAX_CODE  4095.0f

// ── API ───────────────────────────────────────────────────────────

// Khoi tao IADC scan mode cho 4 kenh FSR. Goi 1 lan trong app_init.
void fsr_init(void);

// Trigger 1 lan scan va doc raw ADC (0..4095) cho ca 4 kenh.
// raws[0..3] tuong ung FSR1..FSR4 (theo thu tu khai bao o tren).
void fsr_read_raw_all(uint32_t raws[NUM_FSR_SENSORS]);

// Doc dien ap (mV) tai diem chia ap cho ca 4 kenh.
// Dung ham nay khi ban muon tu kiem tra/do dac Vout thuc te.
void fsr_read_voltage_all(float volts_mv[NUM_FSR_SENSORS]);

// Tra bang calib (theo DIEN AP mV) -> luc, cho ca 4 kenh.
// Moi kenh dung 1 bang calib RIENG (xem fsrCalibTable1..4[] trong
// fsr_sensor.c) vi 4 vi tri co dac tinh tiep xuc/chiu luc khac nhau.
void fsr_read_force_all(float forces[NUM_FSR_SENSORS]);

// Tra ve luc cho 1 kenh cu the (idx = 0..3).
float fsr_read_force(uint8_t idx);

#ifdef __cplusplus
}
#endif

#endif // FSR_SENSOR_H