#include "ble_spp_component.h"
#include "console_config.h"
#include "console_manager.h"
#include "dc_motor_driver.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "rc_receiver.h" // Include the new RC receiver component
#include "sys/fcntl.h"
#include <stdio.h>
#include <string.h>

// Define GPIOs for RC channels
#define RC_THROTTLE_GPIO GPIO_NUM_36
#define RC_STEERING_GPIO GPIO_NUM_39

static const char *TAG = "MAIN";

// RC Receiver channel handles
rc_receiver_channel_t *throttle_channel;
rc_receiver_channel_t *steering_channel;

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

// Simple mapping function (needs to be defined or included from esp_common.h)
// For simplicity, let's define it here. In a real project, it might be in a
// utility header.
long esp_map_range(long x, long in_min, long in_max, long out_min,
                   long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Simple CLAMP macro
#ifndef CLAMP
#define CLAMP(x, low, high)                                                    \
  (((x) > (high)) ? (high) : (((x) < (low)) ? (low) : (x)))
#endif

// Task to read RC signals, mix them, and control motors
void motor_control_task(void *pvParameters) {
  ESP_LOGI(TAG, "Motor control task started.");
  uint32_t throttle_us, steering_us;
  int left_motor_speed, right_motor_speed;

  // Pulse width values (e.g., 1000us to 2000us)
  const uint32_t MIN_PULSE_US = 1000;
  const uint32_t MAX_PULSE_US = 2000;
  const uint32_t MID_PULSE_US = 1500;

  // Motor speed range (e.g., -100 to 100)
  const int MIN_MOTOR_SPEED = -100;
  const int MAX_MOTOR_SPEED = 100;

  while (1) {
    throttle_us = rc_receiver_get_pulse_width(throttle_channel);
    steering_us = rc_receiver_get_pulse_width(steering_channel);

    ESP_LOGD(TAG, "TH: %d, ST: %d", throttle_us, steering_us);

    // Map throttle_us from [MIN_PULSE_US, MAX_PULSE_US] to [MIN_MOTOR_SPEED,
    // MAX_MOTOR_SPEED] Neutral throttle is MID_PULSE_US (0 motor speed)
    int throttle_val = 0;
    if (throttle_us >= MIN_PULSE_US && throttle_us <= MAX_PULSE_US) {
      throttle_val = (int)esp_map_range(throttle_us, MIN_PULSE_US, MAX_PULSE_US,
                                        MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);
    } else {
      // Handle out-of-range or no signal case, default to stop
      throttle_val = 0;
    }

    // Map steering_us from [MIN_PULSE_US, MAX_PULSE_US] to [MIN_MOTOR_SPEED,
    // MAX_MOTOR_SPEED] Neutral steering is MID_PULSE_US (0 motor speed
    // adjustment)
    int steering_val = 0;
    if (steering_us >= MIN_PULSE_US && steering_us <= MAX_PULSE_US) {
      steering_val = (int)esp_map_range(steering_us, MIN_PULSE_US, MAX_PULSE_US,
                                        MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);
    } else {
      // Handle out-of-range or no signal case, default to no steering
      steering_val = 0;
    }

    // Signal mixing for tank drive or direct throttle
    if (dc_motor_get_mixing_enable()) {
      // Tank drive mixing:
      // Left wheel speed decreases with right steering, increases with left steering
      // Right wheel speed decreases with left steering, increases with right steering
      left_motor_speed = throttle_val + steering_val;
      right_motor_speed = throttle_val - steering_val;
    } else {
      // Mixing disabled: Both motors follow throttle directly, steering ignored
      left_motor_speed = throttle_val;
      right_motor_speed = throttle_val;
    }

    // Clamp motor speeds to the valid range
    left_motor_speed =
        CLAMP(left_motor_speed, MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);
    right_motor_speed =
        CLAMP(right_motor_speed, MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);

    // Apply speeds to motors
    dc_motor_driver_set_speeds(left_motor_speed, right_motor_speed);

    ESP_LOGI(
        TAG,
        "Throttle: %lu us (%d), Steering: %lu us (%d) -> Left: %d, Right: %d",
        throttle_us, throttle_val, steering_us, steering_val, left_motor_speed,
        right_motor_speed);

    vTaskDelay(pdMS_TO_TICKS(50)); // Run every 50ms
  }
}

void app_main(void) {
  // Initialize Console Manager
  ESP_ERROR_CHECK(console_manager_init());
  ESP_ERROR_CHECK(console_manager_add_output(ble_spp_console_write_function));

  // Initialize BLE SPP Component
  ESP_ERROR_CHECK(ble_spp_component_init());

  setup_console();

  /* return; */

  ble_spp_set_input_callback(main_ble_input_handler);

  dc_motor_driver_init();

  /* return; */

  // Initialize RC receiver channels
  throttle_channel = rc_receiver_init_channel(RC_THROTTLE_GPIO);
  if (throttle_channel == NULL) {
    ESP_LOGE(TAG, "Failed to initialize throttle RC channel on GPIO %d",
             RC_THROTTLE_GPIO);
    return; // Handle error appropriately
  }
  /* return; */

  steering_channel = rc_receiver_init_channel(RC_STEERING_GPIO);
  if (steering_channel == NULL) {
    ESP_LOGE(TAG, "Failed to initialize steering RC channel on GPIO %d",
             RC_STEERING_GPIO);
    return; // Handle error appropriately
  }

  // Create tasks for RC receiver
  xTaskCreate(rc_receiver_task, "rc_throttle_task", 4096, throttle_channel, 5,
              NULL);
  xTaskCreate(rc_receiver_task, "rc_steering_task", 4096, steering_channel, 5,
              NULL);

  // Create motor control task
  xTaskCreate(motor_control_task, "motor_control_task", 4096, NULL, 6, NULL);

  return;
}
