/**
 * ============================================================
 * imu_app.c — EFR32MG24 GSDK
 * ============================================================
 * CHANGELOG (ban 4 FSR):
 * [SUA 1] Rut gon tu 2 IMU xuong con 1 IMU (imu1/fs1/gait1 -> imu/fs/gait)
 * [SUA 2] Them fsr_sensor.h - doc 4x FSR-402 qua IADC scan mode + calib
 * [SUA 3] Gop du lieu 4 FSR vao chung JSON voi IMU, gui tren 1
 *         characteristic duy nhat (GATTDB_SENSOR_CHAR)
 * [SUA 4] Bo toan bo bien/logic lien quan IMU2 (seqIMU2, fs2, gait2,
 *         imu2_notify_en, NVM3_KEY_IMU2_BASE, GATTDB_IMU2_CHAR)
 *
 * Cac fix goc van giu nguyen:
 * [FIX 1] Tach build_frame (chi tinh) va flush_frame (log + BLE)
 * [FIX 2] Deadzone ap day du: accel, gyro, roll, pitch, yaw
 * [FIX 3] Khong doc IMU 2 lan - dung lai du lieu da doc trong
 *         update_filter (luu vao filter_state_t.last_data)
 * [FIX 4] flush_frame kiem tra notify_en truoc khi gui - tranh loi
 *         0x1D (SL_STATUS_INVALID_STATE) khi client chua subscribe CCCD
 * ============================================================
 */
#include "imu_app.h"
#include "imu_sensor.h"
#include "fsr_sensor.h"     // [SUA 2] module doc 4x FSR-402
#include "gatt_db.h"
#include "sl_bluetooth.h"
#include "sl_sleeptimer.h"
#include "sl_button.h"
#include "nvm3_default.h"
#include "app_log.h"
#include "app_assert.h"
#include "em_gpio.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ── Structs ──────────────────────────────────────────────────
typedef struct {
  float roll, pitch, yaw;
  float tareRoll, tarePitch, tareYaw;
  uint32_t lastTick;
  bool initialized;

  // [FIX 3] Luu lai du lieu sensor doc duoc de dung lai, khong doc lan 2
  lsm6ds3_data_t last_data;
  bool last_data_valid;
} filter_state_t;

typedef struct {
  float lat, lon;
  bool valid;
} gps_origin_t;

typedef struct {
  uint32_t stepCount;
  float azPrev;
  bool inStance;
  uint32_t lastStepTick;
  uint32_t stepTimes[8];
  int stepTimeIdx;
  bool stepTimesFull;
  float cadenceBPM;
  float speedMS;
  float speedKMH;
  float distanceM;
  float landAngle;
  float heelG;
} gait_state_t;

// [FIX 1] Struct chua ket qua da tinh cua IMU + 4 FSR, cho den khi flush
typedef struct {
  uint32_t seq;
  uint32_t ts;
  float ax, ay, az;
  float gx, gy, gz;
  float roll, pitch, yaw;
  uint32_t stepCount;
  float cadenceBPM, speedKMH, distanceM;
  float landAngle, heelG;
  float dx, dy;
  float temp_c;
  float fsr[NUM_FSR_SENSORS]; // [SUA 2] luc tai 4 vi tri FSR-402
  bool gps_set;
  char buf[320];
  int buf_len;
} imu_frame_t;

// ── Bien toan cuc ────────────────────────────────────────────
// [SUA 1] Chi con 1 IMU
static lsm6ds3_t imu;
static filter_state_t fs;
static gps_origin_t gpsOrigin;
static gait_state_t gait;
static uint32_t seqIMU = 0;
static uint8_t ble_connection = 0xFF;
static bool ble_connected = false;
static bool sensor_notify_en = false; // [FIX 4] track CCCD subscribe

static sl_sleeptimer_timer_handle_t timer_send;
static sl_sleeptimer_timer_handle_t timer_filter;
static bool send_flag = false;
static bool filter_flag = false;
static uint32_t ticks_per_ms = 0;

// ── Tien ich thoi gian ──────────────────────────────────────
static inline uint32_t get_ms(void) {
  if (ticks_per_ms == 0) return 0;
  return sl_sleeptimer_get_tick_count() / ticks_per_ms;
}

// ── Dead zone ────────────────────────────────────────────────
static inline float apply_dead_zone(float v) {
  return fabsf(v) < DEAD_ZONE_DEG ? 0.0f : v;
}
static inline float apply_accel_dz(float v) {
  return fabsf(v) < RAW_ACCEL_DZ ? 0.0f : v;
}
static inline float apply_gyro_dz(float v) {
  return fabsf(v) < RAW_GYRO_DZ ? 0.0f : v;
}
static inline float apply_accel_dz_z(float v) {
  if (fabsf(v - 1.0f) < RAW_ACCEL_DZ) return 1.0f;
  if (fabsf(v + 1.0f) < RAW_ACCEL_DZ) return -1.0f;
  return v;
}

// ── NVM3 ─────────────────────────────────────────────────────
typedef struct {
  float ax, ay, az, gx, gy, gz;
} nvm3_offset_t;

static void nvm3_save_offset(uint32_t base_key, nvm3_offset_t *off) {
  Ecode_t ec = nvm3_writeData(nvm3_defaultHandle, base_key,
                               off, sizeof(nvm3_offset_t));
  if (ec != ECODE_NVM3_OK) {
    app_log_error("[NVM3] Ghi that bai, key=0x%05lX ec=0x%lX\r\n",
                   base_key, ec);
  }
}

static bool nvm3_load_offset(uint32_t base_key, nvm3_offset_t *off) {
  uint32_t type;
  size_t len;
  Ecode_t ec = nvm3_getObjectInfo(nvm3_defaultHandle, base_key,
                                   &type, &len);
  if (ec != ECODE_NVM3_OK || len != sizeof(nvm3_offset_t)) return false;
  ec = nvm3_readData(nvm3_defaultHandle, base_key,
                      off, sizeof(nvm3_offset_t));
  return (ec == ECODE_NVM3_OK);
}

// ── Complementary Filter ─────────────────────────────────────
// [FIX 3] Luu last_data vao fs de build_frame dung lai, khong doc sensor lan 2
static void update_filter(lsm6ds3_t *dev, filter_state_t *fs) {
  lsm6ds3_data_t d;
  if (lsm6ds3_read_all(dev, &d) != SL_STATUS_OK) {
    fs->last_data_valid = false;
    return;
  }

  fs->last_data = d;
  fs->last_data_valid = true;

  float gx = d.gx - dev->goff.gx;
  float gy = d.gy - dev->goff.gy;
  float gz = d.gz - dev->goff.gz;

  uint32_t now = get_ms();

  if (!fs->initialized) {
    fs->roll  = atan2f(d.ay, d.az) * 180.0f / (float)M_PI;
    fs->pitch = atan2f(-d.ax, sqrtf(d.ay*d.ay + d.az*d.az))
                * 180.0f / (float)M_PI;
    fs->yaw = 0.0f;
    fs->lastTick = now;
    fs->initialized = true;
    return;
  }

  float dt = (float)(now - fs->lastTick) / 1000.0f;
  fs->lastTick = now;
  if (dt <= 0.0f || dt > 0.5f) return;

  float accRoll = atan2f(d.ay, d.az) * 180.0f / (float)M_PI;
  float accPitch = atan2f(-d.ax, sqrtf(d.ay*d.ay + d.az*d.az))
                   * 180.0f / (float)M_PI;

  fs->roll  = ALPHA*(fs->roll + gx*dt) + (1.0f-ALPHA)*accRoll;
  fs->pitch = ALPHA*(fs->pitch + gy*dt) + (1.0f-ALPHA)*accPitch;
  fs->yaw  += gz * dt;
}

// ── Gait Analysis ────────────────────────────────────────────
static void update_gait(gait_state_t *g, float az, float pitch) {
  uint32_t now = get_ms();

  bool heelStrike = (g->azPrev < HEEL_STRIKE_THR)
                    && (az >= HEEL_STRIKE_THR)
                    && (now - g->lastStepTick >= STEP_DEBOUNCE_MS);

  if (heelStrike) {
    g->stepCount++;
    g->landAngle = pitch;
    g->heelG = az;

    g->stepTimes[g->stepTimeIdx] = now;
    g->stepTimeIdx = (g->stepTimeIdx + 1) % 8;
    if (g->stepTimeIdx == 0) g->stepTimesFull = true;

    int count = g->stepTimesFull ? 8 : g->stepTimeIdx;
    if (count >= 2) {
      uint32_t oldest = now, newest = 0;
      for (int i = 0; i < count; i++) {
        if (g->stepTimes[i] < oldest) oldest = g->stepTimes[i];
        if (g->stepTimes[i] > newest) newest = g->stepTimes[i];
      }
      float avgInterval = (float)(newest - oldest) / (count - 1);
      if (avgInterval > 0.0f) {
        float footCadence = 60000.0f / avgInterval;
        g->cadenceBPM = footCadence * 2.0f;

        float stepLen = STRIDE_COEFF * USER_HEIGHT_M;
        g->speedMS = (stepLen * g->cadenceBPM) / 60.0f;
        g->speedKMH = g->speedMS * 3.6f;

        g->distanceM += (stepLen * 2.0f);
      }
    }
    g->lastStepTick = now;
  }
  g->azPrev = az;
}

// ── Tare ─────────────────────────────────────────────────────
static void tare_filter(filter_state_t *fs, const char *label) {
  app_log_info("[Tare] %s...\r\n", label);
  float sr=0, sp=0, sy=0;
  for (int i = 0; i < TARE_SAMPLES; i++) {
    sr += fs->roll; sp += fs->pitch; sy += fs->yaw;
    sl_sleeptimer_delay_millisecond(10);
  }
  fs->tareRoll  = sr / TARE_SAMPLES;
  fs->tarePitch = sp / TARE_SAMPLES;
  fs->tareYaw   = sy / TARE_SAMPLES;
  app_log_info("[Tare] %s: roll=%.2f pitch=%.2f yaw=%.2f\r\n",
               label, fs->tareRoll, fs->tarePitch, fs->tareYaw);
}

static void tare_all(void) {
  app_log_info("\n=== Tare ===\r\n");
  tare_filter(&fs, "IMU");
  app_log_info("============\r\n\n");
}

static void gait_reset(gait_state_t *g) {
  memset(g, 0, sizeof(gait_state_t));
  g->azPrev = 1.0f;
}

// ── Calibration ──────────────────────────────────────────────
static void calibrate_imu(lsm6ds3_t *dev, const char *label, uint32_t nvm3_key) {
  app_log_info("\n[Calib] %s - giu yen...\r\n", label);
  float sax=0,say=0,saz=0,sgx=0,sgy=0,sgz=0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    lsm6ds3_data_t d;
    if (lsm6ds3_read_all(dev, &d) == SL_STATUS_OK) {
      sax+=d.ax; say+=d.ay; saz+=d.az;
      sgx+=d.gx; sgy+=d.gy; sgz+=d.gz;
    }
    sl_sleeptimer_delay_millisecond(5);
  }
  float ax = sax/CALIB_SAMPLES, ay = say/CALIB_SAMPLES;
  float az = saz/CALIB_SAMPLES - 1.0f;
  float gx = sgx/CALIB_SAMPLES;
  float gy = sgy/CALIB_SAMPLES;
  float gz = sgz/CALIB_SAMPLES;

  lsm6ds3_set_accel_hw_offset(dev, ax, ay, az);
  dev->goff.gx = gx; dev->goff.gy = gy; dev->goff.gz = gz;

  app_log_info(" -> Gyro SW offset: X=%+.3f Y=%+.3f Z=%+.3f dps\r\n", gx, gy, gz);

  nvm3_offset_t off = { ax, ay, az, gx, gy, gz };
  nvm3_save_offset(nvm3_key, &off);
  app_log_info("[Calib] %s xong!\r\n", label);
}

static bool load_offset(lsm6ds3_t *dev, const char *label, uint32_t nvm3_key) {
  nvm3_offset_t off;
  if (!nvm3_load_offset(nvm3_key, &off)) {
    app_log_info("[NVM3] %s: chua co offset\r\n", label);
    return false;
  }
  lsm6ds3_set_accel_hw_offset(dev, off.ax, off.ay, off.az);
  dev->goff.gx = off.gx;
  dev->goff.gy = off.gy;
  dev->goff.gz = off.gz;
  app_log_info("[NVM3] %s: load OK\r\n", label);
  return true;
}

// ── GPS JSON parser ──────────────────────────────────────────
static bool parse_gps_json(const uint8_t *data, size_t len, float *lat, float *lon) {
  char buf[64] = {0};
  if (len >= sizeof(buf)) return false;
  memcpy(buf, data, len);

  char *p_lat = strstr(buf, "\"lat\":");
  char *p_lon = strstr(buf, "\"lon\":");
  if (!p_lat || !p_lon) return false;

  *lat = strtof(p_lat + 6, NULL);
  *lon = strtof(p_lon + 6, NULL);

  return (fabsf(*lat) <= 90.0f && fabsf(*lon) <= 180.0f
          && (*lat != 0.0f || *lon != 0.0f));
}

// ── [FIX 1+2][SUA 2] Build frame: tinh tat ca (IMU + 4 FSR), ap deadzone ──
static void build_frame(lsm6ds3_t *dev, uint32_t *seq,
                         filter_state_t *fs, gait_state_t *g,
                         imu_frame_t *frame)
{
  (*seq)++;
  frame->seq = *seq;
  frame->ts = get_ms();

  // [FIX 3] Dung lai du lieu tu update_filter, khong doc sensor lan nua
  if (!fs->last_data_valid) {
    frame->buf_len = 0;
    return;
  }

  lsm6ds3_data_t d = fs->last_data;

  // [FIX 2] Deadzone: accel
  frame->ax = apply_accel_dz(d.ax);
  frame->ay = apply_accel_dz(d.ay);
  frame->az = apply_accel_dz_z(d.az);

  // [FIX 2] Deadzone: gyro (tru offset truoc)
  frame->gx = apply_gyro_dz(d.gx - dev->goff.gx);
  frame->gy = apply_gyro_dz(d.gy - dev->goff.gy);
  frame->gz = apply_gyro_dz(d.gz - dev->goff.gz);

  // [FIX 2] Deadzone: roll, pitch, yaw (tru tare truoc)
  frame->roll  = apply_dead_zone(fs->roll  - fs->tareRoll);
  frame->pitch = apply_dead_zone(fs->pitch - fs->tarePitch);
  frame->yaw   = apply_dead_zone(fs->yaw   - fs->tareYaw);

  // Gait dung az goc (chua deadzone) va pitch da deadzone
  update_gait(g, d.az, frame->pitch);
  frame->stepCount  = g->stepCount;
  frame->cadenceBPM = g->cadenceBPM;
  frame->speedKMH   = g->speedKMH;
  frame->distanceM  = g->distanceM;
  frame->landAngle  = g->landAngle;
  frame->heelG      = g->heelG;

  frame->dx = 0.0f;
  frame->dy = 0.0f;
  frame->gps_set = gpsOrigin.valid;

  lsm6ds3_read_temp(dev, &frame->temp_c);

  // [SUA 2] Doc 4 FSR-402 cung luc (IADC scan mode), tra bang calib -> luc
fsr_read_force_all(frame->fsr);

  // Build JSON vao buf - them 4 truong fsr1..fsr4
  frame->buf_len = snprintf(frame->buf, sizeof(frame->buf),
    "{"
    "\"seq\":%lu,\"ts\":%lu,"
    "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
    "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
    "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
    "\"step\":%lu,\"cad\":%.1f,\"spd\":%.2f,"
    "\"dist\":%.2f,\"la\":%.1f,\"hg\":%.2f,"
    "\"dx\":%.2f,\"dy\":%.2f,\"gps\":%s,\"t\":%.1f,"
    "\"fsr1\":%.1f,\"fsr2\":%.1f,\"fsr3\":%.1f,\"fsr4\":%.1f"
    "}",
    (unsigned long)frame->seq, (unsigned long)frame->ts,
    frame->ax, frame->ay, frame->az,
    frame->gx, frame->gy, frame->gz,
    frame->roll, frame->pitch, frame->yaw,
    (unsigned long)frame->stepCount,
    frame->cadenceBPM, frame->speedKMH,
    frame->distanceM, frame->landAngle, frame->heelG,
    frame->dx, frame->dy,
    frame->gps_set ? "true" : "false",
    frame->temp_c,
    frame->fsr[0], frame->fsr[1], frame->fsr[2], frame->fsr[3]
  );
}

// ── [FIX 1+4] Flush: log + gui BLE ──────────────────────────
static void flush_frame(lsm6ds3_t *dev, imu_frame_t *frame,
                         uint16_t char_handle, bool notify_en) {
  if (frame->buf_len <= 0) return;

  app_log_info("[SENSOR 0x%02X] %s\r\n", dev->addr, frame->buf);

  app_log_info("[BLE] Check: connected=%d notify_en=%d buf_len=%d\r\n",
               ble_connected, notify_en, frame->buf_len);

  // [FIX 4] Chi gui notify khi da ket noi VA client da subscribe CCCD
  if (ble_connected && notify_en) {
    sl_status_t sc = sl_bt_gatt_server_send_notification(
      ble_connection, char_handle,
      (size_t)frame->buf_len, (uint8_t*)frame->buf
    );
    if (sc != SL_STATUS_OK) {
      app_log_warning("[BLE] Notify that bai 0x%02X: 0x%lX\r\n", dev->addr, sc);
    }
  }
}

// ── Sleeptimer callbacks ──────────────────────────────────────
static void on_timer_send(sl_sleeptimer_timer_handle_t *h, void *data) {
  (void)h; (void)data;
  send_flag = true;
}
static void on_timer_filter(sl_sleeptimer_timer_handle_t *h, void *data) {
  (void)h; (void)data;
  filter_flag = true;
}

// ── Button check ─────────────────────────────────────────────
typedef enum { BTN_NONE, BTN_TARE_ACTION, BTN_CALIB_ACTION } btn_action_t;

static btn_action_t check_button(void) {
  if (GPIO_PinInGet(BTN_PORT, BTN_PIN) != 0) return BTN_NONE;

  uint32_t t = get_ms();
  while (GPIO_PinInGet(BTN_PORT, BTN_PIN) == 0) {
    if (get_ms() - t > 2000) {
      while (GPIO_PinInGet(BTN_PORT, BTN_PIN) == 0)
        sl_sleeptimer_delay_millisecond(10);
      return BTN_CALIB_ACTION;
    }
    sl_sleeptimer_delay_millisecond(20);
  }
  return BTN_TARE_ACTION;
}

// ────────────────────────────────────────────────────────────
void imu_app_init(void) {
  ticks_per_ms = sl_sleeptimer_get_timer_frequency() / 1000;

  GPIO_PinModeSet(BTN_PORT, BTN_PIN, gpioModeInputPull, 1);

  app_log_info("============================================\r\n");
  app_log_info(" LSM6DS3 (IMU) + 4x FSR-402 + BLE - EFR32MG24 GSDK\r\n");
  app_log_info(" Raw Dead Zone + GPS Set Point + Gait\r\n");
  app_log_info("============================================\r\n\n");

  app_log_info("IMU (0x%02X)... ", IMU_ADDR);
  imu.addr = IMU_ADDR;
  if (lsm6ds3_init(&imu, IMU_ADDR) != SL_STATUS_OK) {
    app_log_error("THAT BAI!\r\n");
    return;
  }
  app_log_info("OK\r\n");
  lsm6ds3_enable_gyro_hpf(&imu);

  // [SUA 2] Khoi tao IADC scan mode cho 4 kenh FSR-402
  app_log_info("4x FSR-402 (IADC scan)... ");
fsr_init();
  app_log_info("OK\r\n");

  app_log_info("\n--- Offset ---\r\n");
  bool ok = load_offset(&imu, "IMU", NVM3_KEY_IMU_BASE);
  if (!ok) {
    app_log_info("Chua co offset - calibrate...\r\n");
    app_log_info("Dung thang, giu yen 3 giay...\r\n");
    sl_sleeptimer_delay_millisecond(3000);
    calibrate_imu(&imu, "IMU", NVM3_KEY_IMU_BASE);
  }

  memset(&fs, 0, sizeof(fs));
  update_filter(&imu, &fs);
  sl_sleeptimer_delay_millisecond(500);
  tare_all();

  gait_reset(&gait);

  sl_sleeptimer_start_periodic_timer_ms(
      &timer_send, SEND_INTERVAL_MS,
      on_timer_send, NULL, 0,
      SL_SLEEPTIMER_NO_HIGH_PRECISION_HF_CLOCKS_REQUIRED_FLAG);

  sl_sleeptimer_start_periodic_timer_ms(
      &timer_filter, FILTER_INTERVAL_MS,
      on_timer_filter, NULL, 0,
      SL_SLEEPTIMER_NO_HIGH_PRECISION_HF_CLOCKS_REQUIRED_FLAG);

  app_log_info("\nSan sang! Cho ket noi BLE...\r\n\n");
}

// ────────────────────────────────────────────────────────────
void imu_app_process_action(void) {
  if (filter_flag) {
    filter_flag = false;
    update_filter(&imu, &fs);
  }

  if (send_flag) {
    send_flag = false;

    // [FIX 1][SUA 2] Tinh IMU + 4 FSR truoc
    imu_frame_t frame;
    build_frame(&imu, &seqIMU, &fs, &gait, &frame);

    // [FIX 1+4] Log + gui BLE
    flush_frame(&imu, &frame, GATTDB_SENSOR_CHAR, sensor_notify_en);
  }

  btn_action_t act = check_button();
  if (act == BTN_TARE_ACTION) {
    tare_all();
    gait_reset(&gait);
    app_log_info("[Gait] Reset dem buoc\r\n");
  } else if (act == BTN_CALIB_ACTION) {
    app_log_info("Calibrate - dung thang, giu yen 3 giay...\r\n");
    sl_sleeptimer_delay_millisecond(3000);
    calibrate_imu(&imu, "IMU", NVM3_KEY_IMU_BASE);
    fs.initialized = false;
    update_filter(&imu, &fs);
    tare_all();
  }
}

// ────────────────────────────────────────────────────────────
void imu_app_on_bt_event(sl_bt_msg_t *evt) {
  switch (SL_BT_MSG_ID(evt->header)) {
    case sl_bt_evt_system_boot_id: {
      uint16_t mtu_out;
      sl_bt_gatt_server_set_max_mtu(247, &mtu_out);
      app_log_info("[BLE] Max MTU set: %d\r\n", mtu_out);

      sl_status_t sc;
      uint8_t adv_handle;
      sc = sl_bt_advertiser_create_set(&adv_handle);
      app_assert_status(sc);
      sc = sl_bt_legacy_advertiser_generate_data(
          adv_handle, sl_bt_advertiser_general_discoverable);
      app_assert_status(sc);
      sc = sl_bt_legacy_advertiser_start(
          adv_handle, sl_bt_legacy_advertiser_connectable);
      app_assert_status(sc);
      app_log_info("[BLE] Advertising bat dau\r\n");
      break;
    }

    case sl_bt_evt_connection_opened_id: {
      ble_connection = evt->data.evt_connection_opened.connection;
      ble_connected = true;
      app_log_info("[BLE] Ket noi! handle=%d\r\n", ble_connection);

      uint16_t mtu = 0;
      sl_bt_gatt_server_get_mtu(ble_connection, &mtu);
      app_log_info("[BLE] Ket noi! handle=%d MTU=%d\r\n", ble_connection, mtu);
      break;
    }

    case sl_bt_evt_connection_closed_id: {
      ble_connected = false;
      sensor_notify_en = false; // [FIX 4] reset notify flag khi mat ket noi
      app_log_info("[BLE] Ngat ket noi, restart advertising\r\n");

      uint8_t adv_handle;
      sl_bt_advertiser_create_set(&adv_handle);
      sl_bt_legacy_advertiser_generate_data(
          adv_handle, sl_bt_advertiser_general_discoverable);
      sl_bt_legacy_advertiser_start(
          adv_handle, sl_bt_legacy_advertiser_connectable);
      break;
    }

    case sl_bt_evt_gatt_server_characteristic_status_id: {
      uint16_t handle = evt->data.evt_gatt_server_characteristic_status.characteristic;
      uint8_t status  = evt->data.evt_gatt_server_characteristic_status.client_config_flags;

      if (handle == GATTDB_SENSOR_CHAR) {
        sensor_notify_en = (status & sl_bt_gatt_notification);
        app_log_info("[BLE] Sensor notify: %s\r\n", sensor_notify_en ? "bat" : "tat");
      }
      break;
    }

    case sl_bt_evt_gatt_server_attribute_value_id: {
      uint16_t handle = evt->data.evt_gatt_server_attribute_value.attribute;
      uint8_t *data = evt->data.evt_gatt_server_attribute_value.value.data;
      size_t len = evt->data.evt_gatt_server_attribute_value.value.len;

      if (handle == GATTDB_GPS_CHAR) {
        float lat, lon;
        if (parse_gps_json(data, len, &lat, &lon)) {
          gpsOrigin.lat = lat;
          gpsOrigin.lon = lon;
          gpsOrigin.valid = true;
          app_log_info("[GPS] Set point: lat=%.6f lon=%.6f\r\n", lat, lon);
        } else {
          app_log_warning("[GPS] Parse loi\r\n");
        }
      }
      break;
    }

    default:
      break;
  }
}