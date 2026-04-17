#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "argtable3/argtable3.h"
#include "esp_console.h"
#include "esp_log.h"

#include "cmd_dc_motor.h"
#include "dc_motor_driver.h"

static const char *TAG = "cmd_dc_motor";

// Argument structures for commands
static struct {
  struct arg_str *factor;
  struct arg_end *end;
} motor_exp_args;

static struct {
  struct arg_int *accel;
  struct arg_end *end;
} motor_accel_args;

static struct {
  struct arg_int *index;
  struct arg_int *direction;
  struct arg_end *end;
} motor_dir_args;

static struct {
  struct arg_lit *enable;
  struct arg_lit *disable;
  struct arg_end *end;
} motor_break_args;

static struct {
  struct arg_lit *enable;
  struct arg_lit *disable;
  struct arg_end *end;
} motor_mix_args;

static struct {
  struct arg_int *linear;
  struct arg_int *angular;
  struct arg_end *end;
} motor_move_args;

// --- Command Handlers ---

static int motor_status_command(int argc, char **argv) {
  float exp_factor;
  int max_accel;
  int16_t left_dir, right_dir;
  bool break_on_stop;
  bool mixing_enabled;

  dc_motor_get_exponential_factor(&exp_factor);
  max_accel = dc_motor_get_max_accel();
  dc_motor_get_motor_direction(LEFT_MOTOR_INDEX, &left_dir);
  dc_motor_get_motor_direction(RIGHT_MOTOR_INDEX, &right_dir);
  break_on_stop = dc_motor_get_break_on_stop();
  mixing_enabled = dc_motor_get_mixing_enable();

  printf("DC Motor Driver Status:\n");
  printf("  Exponential Factor: %.3f\n", exp_factor);
  printf("  Max Acceleration/Deceleration: %d\n", max_accel);
  printf("  Left Motor Direction: %d\n", left_dir);
  printf("  Right Motor Direction: %d\n", right_dir);
  printf("  Break on Stop: %s\n", break_on_stop ? "Enabled" : "Disabled");
  printf("  Signal Mixing: %s\n", mixing_enabled ? "Enabled" : "Disabled");
  return 0;
}

static int motor_mix_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_mix_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_mix_args.end, argv[0]);
    return 1;
  }
  if (motor_mix_args.enable->count) {
    dc_motor_set_mixing_enable(true);
    ESP_LOGI(TAG, "Signal mixing enabled");
  } else if (motor_mix_args.disable->count) {
    dc_motor_set_mixing_enable(false);
    ESP_LOGI(TAG, "Signal mixing disabled");
  } else {
    ESP_LOGE(TAG, "Missing enable/disable argument for signal mixing.");
    return 1;
  }
  return 0;
}

static int motor_exp_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_exp_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_exp_args.end, argv[0]);
    return 1;
  }
  if (motor_exp_args.factor->count > 0) {
    float factor = atof(motor_exp_args.factor->sval[0]);
    dc_motor_set_exponential_factor(factor);
    ESP_LOGI(TAG, "Exponential factor set to %.3f", factor);
  } else {
    ESP_LOGE(
        TAG,
        "Missing exponential factor argument. Use 'motor_exp -f <factor>'");
    return 1;
  }
  return 0;
}

static int motor_accel_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_accel_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_accel_args.end, argv[0]);
    return 1;
  }
  if (motor_accel_args.accel->count > 0) {
    int accel = motor_accel_args.accel->ival[0];
    dc_motor_set_max_accel(accel);
    ESP_LOGI(TAG, "Max acceleration set to %d", accel);
  } else {
    ESP_LOGE(TAG, "Missing acceleration value argument.");
    return 1;
  }
  return 0;
}

static int motor_dir_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_dir_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_dir_args.end, argv[0]);
    return 1;
  }
  if (motor_dir_args.index->count > 0 && motor_dir_args.direction->count > 0) {
    int motor_index = motor_dir_args.index->ival[0];
    int motor_direction = motor_dir_args.direction->ival[0];
    dc_motor_set_motor_direction(motor_index, (int16_t)motor_direction);
    ESP_LOGI(TAG, "Motor %d direction set to %d", motor_index, motor_direction);
  } else {
    ESP_LOGE(TAG, "Missing motor index or direction argument.");
    return 1;
  }
  return 0;
}

static int motor_break_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_break_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_break_args.end, argv[0]);
    return 1;
  }
  if (motor_break_args.enable->count) {
    dc_motor_set_break_on_stop(true);
    ESP_LOGI(TAG, "Break on stop enabled");
  } else if (motor_break_args.disable->count) {
    dc_motor_set_break_on_stop(false);
    ESP_LOGI(TAG, "Break on stop disabled");
  } else {
    ESP_LOGE(TAG, "Missing enable/disable argument for break on stop.");
    return 1;
  }
  return 0;
}

static int motor_move_command(int argc, char **argv) {
  int nerrors = arg_parse(argc, argv, (void **)&motor_move_args);
  if (nerrors != 0) {
    arg_print_errors(stderr, motor_move_args.end, argv[0]);
    return 1;
  }
  if (motor_move_args.linear->count > 0 && motor_move_args.angular->count > 0) {
    int linear_speed = motor_move_args.linear->ival[0];
    int angular_speed = motor_move_args.angular->ival[0];
    dc_motor_driver_cinematic(linear_speed, angular_speed);
    ESP_LOGI(TAG, "Cinematic move: linear=%d, angular=%d", linear_speed,
             angular_speed);
  } else {
    ESP_LOGE(TAG, "Missing linear or angular speed argument.");
    return 1;
  }
  return 0;
}

static int motor_forward_command(int argc, char **argv) {
  dc_motor_forward();
  ESP_LOGI(TAG, "Motor forward command sent");
  return 0;
}

static int motor_backward_command(int argc, char **argv) {
  dc_motor_backward();
  ESP_LOGI(TAG, "Motor backward command sent");
  return 0;
}

static int motor_left_command(int argc, char **argv) {
  dc_motor_left();
  ESP_LOGI(TAG, "Motor left command sent");
  return 0;
}

static int motor_right_command(int argc, char **argv) {
  dc_motor_right();
  ESP_LOGI(TAG, "Motor right command sent");
  return 0;
}

static int motor_stop_command(int argc, char **argv) {
  dc_motor_stop();
  ESP_LOGI(TAG, "Motor stop command sent");
  return 0;
}

// --- Register Commands ---

void register_dc_motor_commands(void) {
  motor_exp_args.factor = arg_str0("f", "factor", "<factor>",
                                   "Exponential factor for ramp (0.0 to 1.0)");
  motor_exp_args.end = arg_end(20);
  const esp_console_cmd_t exp_cmd = {.command = "motor_exp",
                                     .help =
                                         "Set DC motor exponential ramp factor",
                                     .hint = NULL,
                                     .func = &motor_exp_command,
                                     .argtable = &motor_exp_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&exp_cmd));

  motor_accel_args.accel =
      arg_int0("a", "accel", "<value>", "Max acceleration/deceleration value");
  motor_accel_args.end = arg_end(20);
  const esp_console_cmd_t accel_cmd = {
      .command = "motor_accel",
      .help = "Set DC motor max acceleration/deceleration",
      .hint = NULL,
      .func = &motor_accel_command,
      .argtable = &motor_accel_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&accel_cmd));

  motor_dir_args.index =
      arg_int0("i", "index", "<0|1>", "Motor index (0 for left, 1 for right)");
  motor_dir_args.direction =
      arg_int0("d", "direction", "<-1|1>",
               "Motor direction (-1 for reverse, 1 for forward)");
  motor_dir_args.end = arg_end(20);
  const esp_console_cmd_t dir_cmd = {.command = "motor_dir",
                                     .help = "Set DC motor direction",
                                     .hint = NULL,
                                     .func = &motor_dir_command,
                                     .argtable = &motor_dir_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&dir_cmd));

  motor_break_args.enable = arg_lit0(NULL, "enable", "Enable break on stop");
  motor_break_args.disable = arg_lit0(NULL, "disable", "Disable break on stop");
  motor_break_args.end = arg_end(20);
  const esp_console_cmd_t break_cmd = {.command = "motor_break",
                                       .help =
                                           "Configure break on stop behavior",
                                       .hint = NULL,
                                       .func = &motor_break_command,
                                       .argtable = &motor_break_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&break_cmd));

  motor_mix_args.enable = arg_lit0(NULL, "enable", "Enable signal mixing (tank drive)");
  motor_mix_args.disable = arg_lit0(NULL, "disable", "Disable signal mixing (linear drive)");
  motor_mix_args.end = arg_end(20);
  const esp_console_cmd_t mix_cmd = {.command = "motor_mix",
                                     .help = "Configure RC signal mixing behavior",
                                     .hint = NULL,
                                     .func = &motor_mix_command,
                                     .argtable = &motor_mix_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&mix_cmd));

  const esp_console_cmd_t status_cmd = {.command = "motor_status",
                                        .help =
                                            "Display DC motor driver status",
                                        .hint = NULL,
                                        .func = &motor_status_command,
                                        .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&status_cmd));

  motor_move_args.linear = arg_int0("l", "linear", "<speed>",
                                    "Linear speed component (-100 to 100)");
  motor_move_args.angular = arg_int0("a", "angular", "<speed>",
                                     "Angular speed component (-100 to 100)");
  motor_move_args.end = arg_end(20);
  const esp_console_cmd_t move_cmd = {
      .command = "motor_move",
      .help = "Set DC motor cinematic movement (linear, angular)",
      .hint = NULL,
      .func = &motor_move_command,
      .argtable = &motor_move_args};
  ESP_ERROR_CHECK(esp_console_cmd_register(&move_cmd));

  const esp_console_cmd_t forward_cmd = {.command = "motor_forward",
                                         .help =
                                             "Move motors forward at max speed",
                                         .hint = NULL,
                                         .func = &motor_forward_command,
                                         .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&forward_cmd));

  const esp_console_cmd_t backward_cmd = {
      .command = "motor_backward",
      .help = "Move motors backward at max speed",
      .hint = NULL,
      .func = &motor_backward_command,
      .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&backward_cmd));

  const esp_console_cmd_t left_cmd = {
      .command = "motor_left",
      .help = "Turn motors left at max angular speed",
      .hint = NULL,
      .func = &motor_left_command,
      .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&left_cmd));

  const esp_console_cmd_t right_cmd = {
      .command = "motor_right",
      .help = "Turn motors right at max angular speed",
      .hint = NULL,
      .func = &motor_right_command,
      .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&right_cmd));

  const esp_console_cmd_t stop_cmd = {.command = "motor_stop",
                                      .help = "Stop all motor movement",
                                      .hint = NULL,
                                      .func = &motor_stop_command,
                                      .argtable = NULL};
  ESP_ERROR_CHECK(esp_console_cmd_register(&stop_cmd));

  ESP_LOGI(TAG, "DC motor console commands registered.");
}
