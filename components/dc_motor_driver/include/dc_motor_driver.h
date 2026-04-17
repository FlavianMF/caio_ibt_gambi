#ifndef DC_MOTOR_DRIVER_H
#define DC_MOTOR_DRIVER_H

#include "driver/mcpwm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Motor indices
#define LEFT_MOTOR_INDEX 0
#define RIGHT_MOTOR_INDEX 1

// Ramp profiles
typedef enum {
  RAMP_PROFILE_LINEAR,
  RAMP_PROFILE_EXPONENTIAL,
} ramp_profile_t;

// Ramp configuration structure
typedef struct {
  float max_accel;
  float max_decel;
  uint32_t interval_ms;
  float exponential_factor;
  ramp_profile_t profile;
} ramp_config_t;

// MCPWM pin configuration structure
typedef struct {
  mcpwm_unit_t unit;
  mcpwm_timer_t timer;
} motor_pwm_obj_t;

// Individual motor configuration structure
typedef struct {
  int16_t current_speed;
  int16_t target_speed;
  int16_t max_speed;
  int16_t direction; // 1 for forward, -1 for backward
  float offset;      // Speed offset/scaling factor
  
  // H-bridge pins (4 pins for 2 motors per side)
  int a_in1_pin;
  int a_in2_pin;
  int b_in1_pin;
  int b_in2_pin;
  
  motor_pwm_obj_t motor_a;
  motor_pwm_obj_t motor_b;
} dc_motor_t;

// Main drive configuration structure
typedef struct {
  dc_motor_t motors[2];
  ramp_config_t ramp_config;
  float (*ramp_func)(float current, float target, const void *cfg);
  bool break_on_stop;
  bool debug_drive;
  float wheel_diameter;
  float wheel_distance;
  bool mixing_enable;
} dc_motor_driver_config_t;

// Function prototypes
void dc_motor_driver_init(void);
void dc_motor_driver_set_speeds(int16_t left_speed, int16_t right_speed);
void dc_motor_driver_cinematic(int16_t linear_speed, int16_t angular_speed);

void dc_motor_set_exponential_factor(float factor);
void dc_motor_get_exponential_factor(float *factor);

void dc_motor_set_max_accel(int max_accel);
int dc_motor_get_max_accel(void);

void dc_motor_set_motor_direction(int16_t motor_index, int16_t motor_direction);
void dc_motor_get_motor_direction(int16_t motor_index,
                                  int16_t *motor_direction);

void dc_motor_set_break_on_stop(bool enable);
bool dc_motor_get_break_on_stop(void);

void dc_motor_set_mixing_enable(bool enable);
bool dc_motor_get_mixing_enable(void);

void dc_motor_forward(void);
void dc_motor_backward(void);
void dc_motor_left(void);
void dc_motor_right(void);
void dc_motor_stop(void);

#ifdef __cplusplus
}
#endif

#endif // DC_MOTOR_DRIVER_H
