#include "ble_spp_component.h"
#include "console_config.h"
#include "console_manager.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "sys/fcntl.h"
#include <stdio.h>
#include <string.h>

int ble_spp_console_write_function(const char *data, size_t size) {
  if (ble_spp_is_service_ready()) {
    ble_spp_printf("%.*s", size, data);
    return size;
  }
  return 0;
}

static void main_ble_input_handler(const uint8_t *data, uint16_t len) {
  ESP_LOGD("MAIN_BLE_HANDLER", "Received data from BLE: %.*s (len: %d)", len,
           (const char *)data, len);

  // Set the console's active output target to BLE for this command
  console_set_active_output_target(CONSOLE_OUTPUT_TARGET_BLE);

  // Inject the command into the console
  console_inject_input((const char *)data, len);

  // Revert the console's active output target back to UART after processing the
  // command
  /* console_set_active_output_target(CONSOLE_OUTPUT_TARGET_UART); */
}

void app_main(void) {
  int i = 0; // Moved initialization here
  // Initialize Console Manager

  ESP_ERROR_CHECK(console_manager_init());
  ESP_ERROR_CHECK(console_manager_add_output(ble_spp_console_write_function));

  // Initialize BLE SPP Component
  ESP_ERROR_CHECK(ble_spp_component_init());

  setup_console();

  ble_spp_set_input_callback(main_ble_input_handler);

  printf("Hello from main app_main!\n");
  printf("Hello from main app_main!\n");
  printf("Hello from main app_main! %d\n", i);
  printf("Hello from main app_main!\n");
  printf("Hello from main app_main!\n");

  return;

  while (1) {
    printf("Test %d\n", i++);
    ESP_LOGI("MAIN", "TEST LOG");
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
