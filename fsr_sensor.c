/**
 * ============================================================
 * fsr_sensor.c — EFR32MG24 GSDK
 * Doc 4x FSR-402 qua IADC scan mode
 * Bang calib DUNG DIEN AP (mV) thay vi ma ADC tho, moi kenh 1 bang rieng
 * ============================================================
 * [SUA] Doi tu bang {adc_raw, force} sang {voltage_mv, force}.
 * Ly do: khi calib bang dong ho do dien ap (hoac ghi Vout do duoc),
 * so lieu ban co san la Volt/mV - dung truc tiep, khong can quy doi
 * qua lai giua Volt va ma ADC, tranh sai so lam tron/reference khac nhau.
 * ============================================================
 */
#include "fsr_sensor.h"
#include "em_device.h"
#include "em_cmu.h"
#include "em_iadc.h"

// ── Bang calib RIENG cho tung vi tri, tinh theo DIEN AP (mV) ───────
// Cot 1: dien ap Vout do duoc tai diem chia ap (mV)
// Cot 2: luc tuong ung (g, hoac don vi ban dung khi calib)
// [QUAN TRONG] Bang phai sap xep TANG DAN theo voltage_mv.
// Thay cac gia tri duoi day bang so lieu calib THUC TE cua ban.
typedef struct {
  float voltage_mv;
  float force;
} fsr_calib_point_t;

// FSR1 - vi du: got chan (heel) — SO LIEU MAU, THAY BANG DU LIEU THUC TE
static const fsr_calib_point_t fsrCalibTable1[] = {
  {   30.0f,    0.0f },
  {  830.0f,  100.0f },
  { 1380.0f,  200.0f },
  { 2060.0f,  500.0f },
  { 2540.0f, 1000.0f },
  { 2870.0f, 2000.0f },
  { 3170.0f, 5000.0f },
};

// FSR2 - vi du: ngon cai (big toe) — SO LIEU MAU, THAY BANG DU LIEU THUC TE
static const fsr_calib_point_t fsrCalibTable2[] = {
  {   30.0f,    0.0f },
  {  830.0f,  100.0f },
  { 1380.0f,  200.0f },
  { 2060.0f,  500.0f },
  { 2540.0f, 1000.0f },
  { 2870.0f, 2000.0f },
  { 3170.0f, 5000.0f },
};

// FSR3 - vi du: canh ngoai ban chan (lateral) — SO LIEU MAU
static const fsr_calib_point_t fsrCalibTable3[] = {
  {   30.0f,    0.0f },
  {  830.0f,  100.0f },
  { 1380.0f,  200.0f },
  { 2060.0f,  500.0f },
  { 2540.0f, 1000.0f },
  { 2870.0f, 2000.0f },
  { 3170.0f, 5000.0f },
};

// FSR4 - vi du: giua ban chan (midfoot) — SO LIEU MAU
static const fsr_calib_point_t fsrCalibTable4[] = {
  {   30.0f,    0.0f },
  {  830.0f,  100.0f },
  { 1380.0f,  200.0f },
  { 2060.0f,  500.0f },
  { 2540.0f, 1000.0f },
  { 2870.0f, 2000.0f },
  { 3170.0f, 5000.0f },
};

// [QUAN TRONG] 4 bang tren dang giong nhau chi de chay duoc mau.
// Hay thay tung bang bang du lieu calib rieng ma ban do cho tung vi tri.

typedef struct {
  const fsr_calib_point_t *table;
  uint32_t size;
} fsr_calib_ref_t;

static const fsr_calib_ref_t fsrCalibRefs[NUM_FSR_SENSORS] = {
  { fsrCalibTable1, sizeof(fsrCalibTable1) / sizeof(fsr_calib_point_t) },
  { fsrCalibTable2, sizeof(fsrCalibTable2) / sizeof(fsr_calib_point_t) },
  { fsrCalibTable3, sizeof(fsrCalibTable3) / sizeof(fsr_calib_point_t) },
  { fsrCalibTable4, sizeof(fsrCalibTable4) / sizeof(fsr_calib_point_t) },
};

static const IADC_PosInput_t fsrPosInputs[NUM_FSR_SENSORS] = {
  FSR1_POS_INPUT, FSR2_POS_INPUT, FSR3_POS_INPUT, FSR4_POS_INPUT
};

void fsr_init(void)
{
  IADC_Init_t       init           = IADC_INIT_DEFAULT;
  IADC_AllConfigs_t initAllConfigs = IADC_ALLCONFIGS_DEFAULT;
  IADC_InitScan_t   initScan       = IADC_INITSCAN_DEFAULT;
  IADC_ScanTable_t  scanTable      = IADC_SCANTABLE_DEFAULT;

  CMU_ClockEnable(cmuClock_IADC0, true);
  CMU_ClockSelectSet(cmuClock_IADCCLK, cmuSelect_FSRCO); // 20 MHz

  init.warmup = iadcWarmupNormal;

  IADC_init(IADC0, &init, &initAllConfigs);

  // Trigger scan bang lenh phan mem (iadcCmdStartScan), khong dung timer
  initScan.dataValidLevel = iadcFifoCfgDvl4; // bao FIFO valid khi du 4 mau
  initScan.triggerAction  = iadcTriggerActionOnce;
  initScan.triggerSelect  = iadcTriggerSelImmediate;
  initScan.showId         = true; // can id de biet ket qua thuoc kenh nao

  for (uint32_t i = 0; i < NUM_FSR_SENSORS; i++) {
    scanTable.entries[i].posInput      = fsrPosInputs[i];
    scanTable.entries[i].negInput      = FSR_NEG_INPUT;
    scanTable.entries[i].includeInScan = true;
  }

  IADC_initScan(IADC0, &initScan, &scanTable);
}

void fsr_read_raw_all(uint32_t raws[NUM_FSR_SENSORS])
{
  for (uint32_t i = 0; i < NUM_FSR_SENSORS; i++) {
    raws[i] = 0;
  }

  IADC_command(IADC0, iadcCmdStartScan);

  // Cho du 4 ket qua trong FIFO (co timeout tranh treo neu loi cau hinh)
  uint32_t guard = 200000;
  while ((IADC_getScanFifoCnt(IADC0) < NUM_FSR_SENSORS) && guard--) {
  }
  if (guard == 0) {
    return; // timeout - raws giu nguyen gia tri 0
  }

  for (uint32_t i = 0; i < NUM_FSR_SENSORS; i++) {
    IADC_Result_t res = IADC_pullScanFifoResult(IADC0);
    if (res.id < NUM_FSR_SENSORS) {
      raws[res.id] = (uint32_t)res.data; // sap xep dung theo id kenh
    }
  }
}

void fsr_read_voltage_all(float volts_mv[NUM_FSR_SENSORS])
{
  uint32_t raws[NUM_FSR_SENSORS];
  fsr_read_raw_all(raws);

  for (uint32_t i = 0; i < NUM_FSR_SENSORS; i++) {
    volts_mv[i] = ((float)raws[i] * FSR_VDD_MV) / FSR_ADC_MAX_CODE;
  }
}

// [SUA] Tra bang calib theo DIEN AP (mV), rieng cho tung kenh idx
static float fsr_lookup_by_voltage(float voltage_mv, uint8_t idx)
{
  const fsr_calib_point_t *tbl = fsrCalibRefs[idx].table;
  uint32_t n = fsrCalibRefs[idx].size;

  if (voltage_mv <= tbl[0].voltage_mv) {
    return tbl[0].force;
  }
  if (voltage_mv >= tbl[n - 1].voltage_mv) {
    return tbl[n - 1].force;
  }

  for (uint32_t i = 0; i < n - 1; i++) {
    float lo = tbl[i].voltage_mv;
    float hi = tbl[i + 1].voltage_mv;

    if (voltage_mv >= lo && voltage_mv <= hi) {
      float ratio = (voltage_mv - lo) / (hi - lo);
      return tbl[i].force + ratio * (tbl[i + 1].force - tbl[i].force);
    }
  }
  return 0.0f;
}

void fsr_read_force_all(float forces[NUM_FSR_SENSORS])
{
  float volts_mv[NUM_FSR_SENSORS];
  fsr_read_voltage_all(volts_mv);  // [SUA] doc dien ap thay vi raw

  for (uint32_t i = 0; i < NUM_FSR_SENSORS; i++) {
    forces[i] = fsr_lookup_by_voltage(volts_mv[i], (uint8_t)i);
  }
}

float fsr_read_force(uint8_t idx)
{
  if (idx >= NUM_FSR_SENSORS) return 0.0f;

  float forces[NUM_FSR_SENSORS];
  fsr_read_force_all(forces);
  return forces[idx];
}