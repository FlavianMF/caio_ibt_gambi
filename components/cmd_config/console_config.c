#include "console_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h" // Required for esp_log_set_vprintf
#include "esp_vfs_fat.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdarg.h> // Required for va_list
#include <string.h> // Required for memset/memcpy

#include "cmd_system.h"
#include "cmd_dc_motor.h"
#include "esp_console.h"

#include "console_settings.h"
#include "linenoise/linenoise.h"

#define HISTORY_PATH NULL
#define PROMPT_STR CONFIG_IDF_TARGET

static const char TAG[] = "console";

TaskHandle_t console_task = NULL;

#define MAX_EXTRA_VPRINTF_SINKS 5
static console_vprintf_callback_t
    s_extra_vprintf_callbacks[MAX_EXTRA_VPRINTF_SINKS];
static int s_extra_vprintf_callback_count = 0;

static vprintf_like_t s_original_vprintf =
    NULL; // To store the system's original vprintf function
static console_output_target_t s_active_output_target =
    CONSOLE_OUTPUT_TARGET_UART; // Default to UART

void console_set_extra_vprintf_callback(console_vprintf_callback_t callback) {
  if (callback == NULL) {
    s_extra_vprintf_callback_count = 0;
    memset(s_extra_vprintf_callbacks, 0, sizeof(s_extra_vprintf_callbacks));
    return;
  }

  if (s_extra_vprintf_callback_count >= MAX_EXTRA_VPRINTF_SINKS) {
    ESP_LOGE(TAG, "Cannot register more vprintf callbacks, array is full.");
    return;
  }

  if (s_extra_vprintf_callback_count == 0) {
    s_extra_vprintf_callbacks[s_extra_vprintf_callback_count++] =
        s_original_vprintf;
  }

  s_extra_vprintf_callbacks[s_extra_vprintf_callback_count++] = callback;
}

// Custom vprintf handler that routes output based on s_active_output_target
int custom_vprintf_handler(const char *format, va_list args) {
  va_list args_copy;
  int ret = 0;

  // Route to BLE callback if active target is BLE and callback is registered
  // The user requested: "responda por onde a mensagem veio, se da serial,
  // responde na serial, se no bluetooth, responde no bluetooth" This implies
  // exclusive output to the source if it's not UART.
  /* if (s_active_output_target == CONSOLE_OUTPUT_TARGET_BLE &&
   * s_extra_vprintf_callback_count > 0) { */
  if (s_extra_vprintf_callback_count > 0) {
    for (int i = 0; i < s_extra_vprintf_callback_count; ++i) {
      va_copy(args_copy, args);
      ret = s_extra_vprintf_callbacks[i](format, args_copy);
      va_end(args_copy);
    }
  } else if (s_original_vprintf) { // Otherwise, route to original vprintf
                                   // (UART)
    va_copy(args_copy, args);
    ret = s_original_vprintf(format, args_copy);
    va_end(args_copy);
  }
  return ret;
}

void console_set_active_output_target(console_output_target_t target) {
  s_active_output_target = target;
  ESP_LOGD(TAG, "Active console output target set to: %s",
           (target == CONSOLE_OUTPUT_TARGET_UART ? "UART" : "BLE"));
}

void console_send_response_vprintf(const char *format, va_list args) {
  // This function now simply calls vprintf, which will be our custom handler.
  vprintf(format, args);
}

void console_send_response_printf(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vprintf(format, args); // Calls our custom handler
  va_end(args);
}

void console_task_code(void *pvParameters) {

  /* Initialize console output periheral (UART, USB_OTG, USB_JTAG) */
  initialize_console_peripheral();

  /* Initialize linenoise library and esp_console*/
  initialize_console_library(HISTORY_PATH);

  const char *prompt = setup_prompt(PROMPT_STR ">");

  esp_console_register_help_command();

  // Registering the console utils
  register_system_common();
  register_dc_motor_commands();

  printf("\n"
         "This is an example of ESP-IDF console component.\n"
         "Type 'help' to get the list of commands.\n"
         "Use UP/DOWN arrows to navigate through command history.\n"
         "Press TAB when typing command name to auto-complete.\n"
         "Ctrl+C will terminate the console environment.\n");

  if (linenoiseIsDumbMode()) {
    printf("\n"
           "Your terminal application does not support escape sequences.\n"
           "Line editing and history features are disabled.\n"
           "On Windows, try using Windows Terminal or Putty instead.\n");
  }

  while (1) {
    /* Get a line using linenoise.
     * The line is returned when ENTER is pressed.
     */
    char *line = linenoise(prompt);

#if CONFIG_CONSOLE_IGNORE_EMPTY_LINES
    if (line == NULL) { /* Ignore empty lines */
      continue;
      ;
    }
#else
    if (line == NULL) { /* Break on EOF or error */
      break;
    }
#endif // CONFIG_CONSOLE_IGNORE_EMPTY_LINES

    /* Add the command to the history if not empty*/
    if (strlen(line) > 0) {
      linenoiseHistoryAdd(line);
#if CONFIG_CONSOLE_STORE_HISTORY
      /* Save command history to filesystem */
      linenoiseHistorySave(HISTORY_PATH);
#endif // CONFIG_CONSOLE_STORE_HISTORY
    }

    // Set output target to UART for commands initiated via UART console
    console_set_active_output_target(CONSOLE_OUTPUT_TARGET_UART);

    /* Try to run the command */
    int ret;
    esp_err_t err = esp_console_run(line, &ret);
    if (err == ESP_ERR_NOT_FOUND) {
      printf("Unrecognized command\n");
    } else if (err == ESP_ERR_INVALID_ARG) {
      // command was empty
    } else if (err == ESP_OK && ret != ESP_OK) {
      printf("Command returned non-zero error code: 0x%x (%s)\n", ret,
             esp_err_to_name(ret));
    } else if (err != ESP_OK) {
      printf("Internal error: %s\n", esp_err_to_name(err));
    }
    /* linenoise allocates line buffer on the heap, so need to free it */
    linenoiseFree(line);
  }

  ESP_LOGE(TAG, "Error or end-of-input, terminating console");
  esp_console_deinit();
}

void console_inject_input(const char *data, size_t len) {
  if (data == NULL || len == 0) {
    ESP_LOGW(TAG, "console_inject_input received NULL or empty data.");
    return;
  }

  ESP_LOGD(TAG, "console_inject_input received: %.*s (len: %d)", len, data,
           len);

  // Allocate a buffer to hold the command string plus a null terminator
  // We will remove any trailing newlines before passing to esp_console_run.
  char *cmd_buf = (char *)malloc(len + 1); // +1 for null terminator
  if (cmd_buf == NULL) {
    ESP_LOGE(TAG, "Failed to allocate memory for console input buffer.");
    return;
  }

  memcpy(cmd_buf, data, len);
  cmd_buf[len] = '\0'; // Ensure null termination

  // Remove any trailing newline (LF) or carriage return (CR)
  // esp_console_run expects the command without these.
  while (len > 0 && (cmd_buf[len - 1] == '\n' || cmd_buf[len - 1] == '\r')) {
    cmd_buf[--len] = '\0';
  }

  if (len == 0) {
    ESP_LOGD(
        TAG,
        "Injected command became empty after stripping newlines. Ignoring.");
    free(cmd_buf);
    return;
  }

  ESP_LOGD(TAG, "Passing to esp_console_run: '%s' (len: %d)", cmd_buf, len);

  int ret;
  esp_err_t err = esp_console_run(cmd_buf, &ret);
  if (err == ESP_ERR_NOT_FOUND) {
    ESP_LOGW(TAG, "Unrecognized command: %s", cmd_buf);
    printf("Unrecognized command\n");
  } else if (err == ESP_ERR_INVALID_ARG) {
    ESP_LOGD(TAG, "Command was empty or invalid argument: %s", cmd_buf);
  } else if (err == ESP_OK && ret != ESP_OK) {
    ESP_LOGE(TAG,
             "Command returned non-zero error code: 0x%x (%s). Command: %s",
             ret, esp_err_to_name(ret), cmd_buf);
    printf("Command returned non-zero error code: 0x%x (%s)\n", ret,
           esp_err_to_name(ret));
  } else if (err != ESP_OK) {
    ESP_LOGE(TAG, "Internal error running command: %s. Command: %s",
             esp_err_to_name(err), cmd_buf);
    printf("Internal error: %s\n", esp_err_to_name(err));
  } else {
    ESP_LOGI(TAG, "Command executed successfully. Command: %s", cmd_buf);
  }

  free(cmd_buf);
}

esp_err_t setup_console(void) {
  ESP_LOGI(TAG, "Setuping console...");

  // Store the original vprintf function and set our custom handler
  /* s_original_vprintf = esp_log_set_vprintf(&custom_vprintf_handler); */

  xTaskCreatePinnedToCore(console_task_code, "console", 1024 * 4, NULL, 10,
                          &console_task, 0);

  ESP_LOGI(TAG, "Console task created");

  return ESP_OK;
}

// Modified initialize_console_library to set the custom vprintf handler
void initialize_console_library(const char *history_path) {

  /* Initialize the console */
  esp_console_config_t console_config = {
      .max_cmdline_args = CONSOLE_MAX_CMDLINE_ARGS,
      .max_cmdline_length = CONSOLE_MAX_CMDLINE_LENGTH,
#if CONFIG_LOG_COLORS
      .hint_color = atoi(LOG_COLOR_CYAN)
#endif
  };
  ESP_ERROR_CHECK(esp_console_init(&console_config));

  /* Configure linenoise line completion library */
  /* Enable multiline editing. If not set, long commands will scroll within
   * single line.
   */
  linenoiseSetMultiLine(1);

  /* Tell linenoise where to get command completions and hints */
  linenoiseSetCompletionCallback(&esp_console_get_completion);
  linenoiseSetHintsCallback((linenoiseHintsCallback *)&esp_console_get_hint);

  /* Set command history size */
  linenoiseHistorySetMaxLen(100);

  /* Set command maximum length */
  linenoiseSetMaxLineLen(console_config.max_cmdline_length);

  /* Don't return empty lines */
  linenoiseAllowEmpty(false);

#if CONFIG_CONSOLE_STORE_HISTORY
  /* Load command history from filesystem */
  linenoiseHistoryLoad(history_path);
#endif // CONFIG_CONSOLE_STORE_HISTORY

  /* Figure out if the terminal supports escape sequences */
  const int probe_status = linenoiseProbe();
  if (probe_status) { /* zero indicates success */
    linenoiseSetDumbMode(1);
  }
}
