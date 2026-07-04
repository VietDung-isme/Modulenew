#include "imu_app.h"


void app_init(void) {
  imu_app_init();           // thay setup()
}

void app_process_action(void) {
  imu_app_process_action(); // thay loop()
}


void sl_bt_on_event(sl_bt_msg_t *evt) {
  imu_app_on_bt_event(evt); // xu ly BLE events
}
