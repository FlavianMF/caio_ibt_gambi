#include "dc_motor_driver.h"

#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include "esp_log.h"
#include "esp_system.h"
#include "soc/mcpwm_periph.h"

#include "nvs.h"
#include "nvs_flash.h"

// Pins to be used in the robot
#define MR_A_IN1 4  // EN pin
#define MR_A_IN2 16 // PWM Forward
#define MR_B_IN1 17 // EN pin
#define MR_B_IN2 5  // PWM Backward

#define ML_A_IN1 27 // PWM Forward
#define ML_A_IN2 26 // EN pin
#define ML_C_IN1 32 // EN pin
#define ML_C_IN2 19 // PWM Backward (shared with MR_B_IN2 in prompt)

#define DC_MOTOR_NVS_MEMORY "dc_motors"

static const char TAG[] = "dc_motor_driver";

TaskHandle_t dc_motor_task_handler = NULL;
QueueHandle_t dc_motor_queue = NULL;

typedef enum {
  DC_MOTOR_COMMAND_SET_SPEED_TARGET,
  DC_MOTOR_COMMAND_CINEMATIC_MOVEMENT,
} dc_motor_commands_t;

typedef struct {
  dc_motor_commands_t command;
  void *params;
} dc_motor_command_t;

typedef struct {
  int16_t linear_speed;
  int16_t angular_speed;
} dc_motor_cinematic_params_t;

static dc_motor_driver_config_t dc_drive_config;

int32_t map_value(int32_t x, int32_t in_min, int32_t in_max, int32_t out_min,
                  int32_t out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

static float ramp_linear(float current, float target, const void *cfg) {
  const ramp_config_t *config = (const ramp_config_t *)cfg;
  float delta = target - current;
  bool braking = dc_drive_config.break_on_stop && target == 0;

  float step = (delta > 0 ? config->max_accel : config->max_decel) *
               (config->interval_ms / 1000.0f);

  if (braking) {
    step *= 1.5f; // accelerate braking ramp
  }

  if (fabsf(delta) <= step) {
    return target;
  }

  return current + (delta > 0 ? step : -step);
}

static float ramp_exponential(float current, float target, const void *cfg) {
  const ramp_config_t *config = (const ramp_config_t *)cfg;
  float next = current + (target - current) * config->exponential_factor;
  // If approximation is less than 1 unit, finalize
  if (fabsf(target - next) < 1.0f) {
    return target;
  }
  return next;
}

// Function to control an individual DC motor side using 2-PWM and 2-EN logic
static void set_motor_speed(dc_motor_t *motor, int16_t speed) {
  // Logic for IBT-2 / BTS7960 style drivers:
  // - Forward: EN_F=HIGH, EN_B=HIGH, PWM_F=duty, PWM_B=0
  // - Backward: EN_F=HIGH, EN_B=HIGH, PWM_F=0, PWM_B=duty
  // - Stop: EN_F=LOW, EN_B=LOW, PWM_F=0, PWM_B=0

  float duty = fabsf((float)speed);

  if (speed > 0) { // Forward
    // Enable both halves of the bridge
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_A,
                   100.0f); // EN_A High
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_A,
                   100.0f); // EN_B High

    // Set Forward PWM (Motor A OPR_B), disable Backward PWM (Motor B OPR_B)
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_B,
                   duty);
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_B,
                   0.0f);
  } else if (speed < 0) { // Backward
    // Enable both halves of the bridge
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_A,
                   100.0f); // EN_A High
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_A,
                   100.0f); // EN_B High

    // Disable Forward PWM, set Backward PWM
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_B,
                   0.0f);
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_B,
                   duty);
  } else { // Stop
    // Disable both EN pins
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_A,
                   0.0f);
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_A,
                   0.0f);

    // Set both PWMs to 0
    mcpwm_set_duty(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_B,
                   0.0f);
    mcpwm_set_duty(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_B,
                   0.0f);
  }

  // Apply duty mode to all channels
  mcpwm_set_duty_type(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_A,
                      MCPWM_DUTY_MODE_0);
  mcpwm_set_duty_type(motor->motor_a.unit, motor->motor_a.timer, MCPWM_OPR_B,
                      MCPWM_DUTY_MODE_0);
  mcpwm_set_duty_type(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_A,
                      MCPWM_DUTY_MODE_0);
  mcpwm_set_duty_type(motor->motor_b.unit, motor->motor_b.timer, MCPWM_OPR_B,
                      MCPWM_DUTY_MODE_0);
}

void dc_motor_driver_set_speeds(int16_t left_speed, int16_t right_speed) {
  left_speed *= dc_drive_config.motors[LEFT_MOTOR_INDEX].offset;
  right_speed *= dc_drive_config.motors[RIGHT_MOTOR_INDEX].offset;

  left_speed *= dc_drive_config.motors[LEFT_MOTOR_INDEX].direction;
  right_speed *= dc_drive_config.motors[RIGHT_MOTOR_INDEX].direction;

  // Apply speed to motors
  set_motor_speed(&dc_drive_config.motors[LEFT_MOTOR_INDEX], left_speed);
  set_motor_speed(&dc_drive_config.motors[RIGHT_MOTOR_INDEX], right_speed);
}

static void process_dc_motor_command(dc_motor_command_t *command) {
  switch (command->command) {
  case DC_MOTOR_COMMAND_SET_SPEED_TARGET:
    // Not used directly in this implementation, cinematic movement sets targets
    break;
  case DC_MOTOR_COMMAND_CINEMATIC_MOVEMENT:
    dc_motor_cinematic_params_t *params =
        (dc_motor_cinematic_params_t *)command->params;

    dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed =
        params->linear_speed - params->angular_speed;
    dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed =
        params->linear_speed + params->angular_speed;

    // Clamp speeds to max_speed
    if (dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed >
        dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed)
      dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed =
          dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed;
    else if (dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed <
             dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed * -1)
      dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed =
          dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed * -1;

    if (dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed >
        dc_drive_config.motors[RIGHT_MOTOR_INDEX].max_speed)
      dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed =
          dc_drive_config.motors[RIGHT_MOTOR_INDEX].max_speed;
    else if (dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed <
             dc_drive_config.motors[RIGHT_MOTOR_INDEX].max_speed * -1)
      dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed =
          dc_drive_config.motors[RIGHT_MOTOR_INDEX].max_speed * -1;

    ESP_LOGD(TAG,
             "Linear speed: %d, Angular speed: %d, Left target speed: %d, "
             "Right target speed: %d",
             params->linear_speed, params->angular_speed,
             dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed,
             dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed);
    break;
  default:
    ESP_LOGE(TAG, "Unknown DC motor command");
    break;
  }
}

static void dc_motor_driver_task_code(void *pvParameters) {
  dc_motor_command_t dc_motor_command;

  const TickType_t tick_period =
      pdMS_TO_TICKS(dc_drive_config.ramp_config.interval_ms);
  TickType_t last_wake_tick = xTaskGetTickCount();

  // Ensure motors are stopped at startup
  dc_motor_driver_set_speeds(0, 0);
  vTaskDelay(pdMS_TO_TICKS(50)); // Give some time for motors to settle

  while (true) {
    if (xQueueReceive(dc_motor_queue, &dc_motor_command, 0) == pdTRUE) {
      process_dc_motor_command(&dc_motor_command);

      if (dc_motor_command.params != NULL)
        free(dc_motor_command.params);
    }

    // Only update speeds if targets are not reached
    if (!((dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed ==
           dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed) &&
          (dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed ==
           dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed))) {
      dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed =
          dc_drive_config.ramp_func(
              dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed,
              dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed,
              &dc_drive_config.ramp_config);
      dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed =
          dc_drive_config.ramp_func(
              dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed,
              dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed,
              &dc_drive_config.ramp_config);

      dc_motor_driver_set_speeds(
          dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed,
          dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed);
    } else {
      // ESP_LOGD(TAG, "Motors at target speed. Left: %d, Right: %d",
      //          dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed,
      //          dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed);
    }

    vTaskDelayUntil(&last_wake_tick, tick_period);
  }

  vTaskDelete(NULL);
}

void dc_motor_driver_init(void) {
  ESP_LOGI(TAG,
           "Initializing DC motor driver with 4-PWM control (EN/PWM logic)...");

  // MCPWM configuration for PWM generation
  mcpwm_config_t pwm_config = {
      .frequency = 1000, // PWM frequency 1000Hz
      .cmpr_a = 0,       // Initial duty cycle for A
      .cmpr_b = 0,       // Initial duty cycle for B
      .counter_mode = MCPWM_UP_COUNTER,
      .duty_mode = MCPWM_DUTY_MODE_0,
  };

  // Initialize MCPWM for Right Motor Side (Unit 0)
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_1, &pwm_config);

  // Mapping for Right Side: OPR_A = EN, OPR_B = PWM
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, MR_A_IN1); // EN F
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, MR_A_IN2); // PWM F
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, MR_B_IN1); // EN B
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, MR_B_IN2); // PWM B

  // Initialize MCPWM for Left Motor Side (Unit 1)
  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_0, &pwm_config);
  mcpwm_init(MCPWM_UNIT_1, MCPWM_TIMER_1, &pwm_config);

  // Mapping for Left Side: Normalized so OPR_A = EN, OPR_B = PWM
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0A, ML_A_IN2); // EN F
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM0B, ML_A_IN1); // PWM F
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1A, ML_C_IN1); // EN B
  mcpwm_gpio_init(MCPWM_UNIT_1, MCPWM1B, ML_C_IN2); // PWM B

  // Default configuration for Right Side
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].current_speed = 0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].target_speed = 0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].max_speed = 100;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].direction = 1; // Default forward
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].offset = 1.0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].a_in1_pin = MR_A_IN1;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].a_in2_pin = MR_A_IN2;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].b_in1_pin = MR_B_IN1;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].b_in2_pin = MR_B_IN2;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].motor_a.unit = MCPWM_UNIT_0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].motor_a.timer = MCPWM_TIMER_0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].motor_b.unit = MCPWM_UNIT_0;
  dc_drive_config.motors[RIGHT_MOTOR_INDEX].motor_b.timer = MCPWM_TIMER_1;

  // Default configuration for Left Side
  dc_drive_config.motors[LEFT_MOTOR_INDEX].current_speed = 0;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].target_speed = 0;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed = 100;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].direction = 1; // Default forward
  dc_drive_config.motors[LEFT_MOTOR_INDEX].offset = 1.0;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].a_in1_pin = ML_A_IN1;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].a_in2_pin = ML_A_IN2;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].b_in1_pin = ML_C_IN1;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].b_in2_pin = ML_C_IN2;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].motor_a.unit = MCPWM_UNIT_1;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].motor_a.timer = MCPWM_TIMER_0;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].motor_b.unit = MCPWM_UNIT_1;
  dc_drive_config.motors[LEFT_MOTOR_INDEX].motor_b.timer = MCPWM_TIMER_1;

  // Default ramp configuration
  dc_drive_config.ramp_config.max_accel =
      50; // Default acceleration (units/sec)
  dc_drive_config.ramp_config.max_decel =
      50; // Default deceleration (units/sec)
  dc_drive_config.ramp_config.interval_ms = 20; // Update interval in ms
  dc_drive_config.ramp_config.exponential_factor = 0.1;
  dc_drive_config.ramp_config.profile = RAMP_PROFILE_EXPONENTIAL;
  dc_drive_config.ramp_func = ramp_exponential;

  dc_drive_config.break_on_stop = false;
  dc_drive_config.debug_drive = false;
  dc_drive_config.mixing_enable = true;

  // NVS initialization and loading (simplified for DC motors)
  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(DC_MOTOR_NVS_MEMORY, NVS_READONLY, &nvs_handle);
  if (err != ESP_OK) {
    ESP_LOGW(
        TAG,
        "Error opening NVS handle for DC motors: %s. Using default configs.",
        esp_err_to_name(err));
  } else {
    float stored_factor;
    size_t required_size = sizeof(stored_factor);
    if (nvs_get_blob(nvs_handle, "exp", &stored_factor, &required_size) ==
        ESP_OK) {
      dc_drive_config.ramp_config.exponential_factor = stored_factor;
    }

    int stored_accel;
    required_size = sizeof(stored_accel);
    if (nvs_get_blob(nvs_handle, "max_accel", &stored_accel, &required_size) ==
        ESP_OK) {
      dc_drive_config.ramp_config.max_accel = stored_accel;
      dc_drive_config.ramp_config.max_decel = stored_accel;
    }

    int16_t stored_dir;
    required_size = sizeof(stored_dir);
    if (nvs_get_blob(nvs_handle, "lt_mt_dir", &stored_dir, &required_size) ==
        ESP_OK) {
      dc_drive_config.motors[LEFT_MOTOR_INDEX].direction = stored_dir;
    }
    required_size = sizeof(stored_dir);
    if (nvs_get_blob(nvs_handle, "rt_mt_dir", &stored_dir, &required_size) ==
        ESP_OK) {
      dc_drive_config.motors[RIGHT_MOTOR_INDEX].direction = stored_dir;
    }

    uint8_t stored_mix;
    required_size = sizeof(stored_mix);
    if (nvs_get_blob(nvs_handle, "mix_en", &stored_mix, &required_size) ==
        ESP_OK) {
      dc_drive_config.mixing_enable = (bool)stored_mix;
    }

    nvs_close(nvs_handle);
  }

  // Set ramp function based on loaded factor
  if (dc_drive_config.ramp_config.exponential_factor < 0.010 &&
      dc_drive_config.ramp_config.exponential_factor > -0.009) {
    ESP_LOGI(TAG, "factor %f, linear profile",
             dc_drive_config.ramp_config.exponential_factor);
    dc_drive_config.ramp_config.profile = RAMP_PROFILE_LINEAR;
    dc_drive_config.ramp_func = ramp_linear;
  } else {
    ESP_LOGI(TAG, "factor %f, exponential profile",
             dc_drive_config.ramp_config.exponential_factor);
    dc_drive_config.ramp_config.profile = RAMP_PROFILE_EXPONENTIAL;
    dc_drive_config.ramp_func = ramp_exponential;
  }

  dc_motor_queue = xQueueCreate(5, sizeof(dc_motor_command_t));
  if (dc_motor_queue == NULL) {
    ESP_LOGE(TAG, "Failed to create DC motor queue");
    esp_restart();
  }

  xTaskCreate(dc_motor_driver_task_code, "dc_motor_task", 4096, NULL, 6,
              &dc_motor_task_handler);

  ESP_LOGI(TAG, "DC motor driver initialized and task created.");
}

void dc_motor_driver_cinematic(int16_t linear_speed, int16_t angular_speed) {
  dc_motor_command_t command;

  dc_motor_cinematic_params_t *params = (dc_motor_cinematic_params_t *)malloc(
      sizeof(dc_motor_cinematic_params_t));
  if (params == NULL) {
    ESP_LOGE(TAG, "Failed to allocate memory for cinematic params");
    return;
  }

  params->linear_speed = linear_speed;
  params->angular_speed = angular_speed;

  command.command = DC_MOTOR_COMMAND_CINEMATIC_MOVEMENT;
  command.params = params;

  if (xQueueSend(dc_motor_queue, &command, portMAX_DELAY) != pdTRUE) {
    ESP_LOGE(TAG, "Failed to send cinematic command to queue");
    free(params); // Free memory if queue send fails
  }
}

void dc_motor_set_exponential_factor(float factor) {
  dc_drive_config.ramp_config.exponential_factor = factor;

  if (factor < 0.010 && factor > -0.009) {
    ESP_LOGI(TAG, "factor %f, linear profile", factor);
    dc_drive_config.ramp_config.profile = RAMP_PROFILE_LINEAR;
    dc_drive_config.ramp_func = ramp_linear;
  } else {
    ESP_LOGI(TAG, "factor %f, exponential profile", factor);
    dc_drive_config.ramp_config.profile = RAMP_PROFILE_EXPONENTIAL;
    dc_drive_config.ramp_func = ramp_exponential;
  }

  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(DC_MOTOR_NVS_MEMORY, NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in opening NVS: %s", esp_err_to_name(err));
    return;
  }
  err = nvs_set_blob(nvs_handle, "exp", &factor, sizeof(factor));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in setting NVS: %s", esp_err_to_name(err));
  }
  nvs_close(nvs_handle);
}

void dc_motor_get_exponential_factor(float *factor) {
  *factor = dc_drive_config.ramp_config.exponential_factor;
}

void dc_motor_set_max_accel(int max_accel) {
  if (max_accel <= 0) {
    ESP_LOGE(TAG, "Invalid max accel, must be > 0, received %d", max_accel);
    return;
  }
  dc_drive_config.ramp_config.max_accel = max_accel;
  dc_drive_config.ramp_config.max_decel = max_accel;

  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(DC_MOTOR_NVS_MEMORY, NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in opening NVS: %s", esp_err_to_name(err));
    return;
  }
  err = nvs_set_blob(nvs_handle, "max_accel",
                     &dc_drive_config.ramp_config.max_accel,
                     sizeof(dc_drive_config.ramp_config.max_accel));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in setting NVS: %s", esp_err_to_name(err));
  }
  nvs_close(nvs_handle);
}

int dc_motor_get_max_accel(void) {
  return (int)dc_drive_config.ramp_config.max_accel;
}

void dc_motor_set_motor_direction(int16_t motor_index,
                                  int16_t motor_direction) {
  if (motor_index < LEFT_MOTOR_INDEX || motor_index > RIGHT_MOTOR_INDEX) {
    ESP_LOGE(TAG, "Invalid motor index, must be 0 or 1, received %d",
             motor_index);
    return;
  }

  if (motor_direction != 1 && motor_direction != -1) {
    ESP_LOGE(TAG, "Invalid motor direction, must be -1 or 1, received %d",
             motor_direction);
    return;
  }

  dc_drive_config.motors[motor_index].direction = motor_direction;

  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(DC_MOTOR_NVS_MEMORY, NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in opening NVS: %s", esp_err_to_name(err));
    return;
  }
  if (motor_index == LEFT_MOTOR_INDEX) {
    err = nvs_set_blob(nvs_handle, "lt_mt_dir", &motor_direction,
                       sizeof(motor_direction));
  } else // RIGHT_MOTOR_INDEX
  {
    err = nvs_set_blob(nvs_handle, "rt_mt_dir", &motor_direction,
                       sizeof(motor_direction));
  }
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in setting NVS: %s", esp_err_to_name(err));
  }
  nvs_close(nvs_handle);
}

void dc_motor_get_motor_direction(int16_t motor_index,
                                  int16_t *motor_direction) {
  if (motor_index < LEFT_MOTOR_INDEX || motor_index > RIGHT_MOTOR_INDEX) {
    ESP_LOGE(TAG, "Invalid motor index, must be 0 or 1, received %d",
             motor_index);
    *motor_direction = 0; // Indicate error
    return;
  }
  *motor_direction = dc_drive_config.motors[motor_index].direction;
}

void dc_motor_set_break_on_stop(bool enable) {
  dc_drive_config.break_on_stop = enable;
}

bool dc_motor_get_break_on_stop(void) { return dc_drive_config.break_on_stop; }

void dc_motor_set_mixing_enable(bool enable) {
  dc_drive_config.mixing_enable = enable;

  nvs_handle_t nvs_handle;
  esp_err_t err = nvs_open(DC_MOTOR_NVS_MEMORY, NVS_READWRITE, &nvs_handle);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in opening NVS: %s", esp_err_to_name(err));
    return;
  }
  uint8_t stored_mix = (uint8_t)enable;
  err = nvs_set_blob(nvs_handle, "mix_en", &stored_mix, sizeof(stored_mix));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Error in setting NVS: %s", esp_err_to_name(err));
  }
  nvs_close(nvs_handle);
}

bool dc_motor_get_mixing_enable(void) { return dc_drive_config.mixing_enable; }

void dc_motor_forward() {
  dc_motor_driver_cinematic(
      dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed,
      0); // Assuming max_speed is the linear speed for full forward
}

void dc_motor_backward() {
  dc_motor_driver_cinematic(-dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed,
                            0);
}

void dc_motor_left() {
  // For left turn, linear speed 0, angular speed positive
  dc_motor_driver_cinematic(0,
                            dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed);
}

void dc_motor_right() {
  // For right turn, linear speed 0, angular speed negative
  dc_motor_driver_cinematic(
      0, -dc_drive_config.motors[LEFT_MOTOR_INDEX].max_speed);
}

void dc_motor_stop() { dc_motor_driver_cinematic(0, 0); }
