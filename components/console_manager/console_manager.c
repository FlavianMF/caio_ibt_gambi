#include "console_manager.h"
#include "driver/uart.h" // New include for UART driver
#include "esp_log.h"
#include "esp_vfs.h" // For VFS functions
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h" // For mutex
#include "sys/fcntl.h"       // For O_WRONLY
#include <stdio.h>           // For fclose, fopen, setvbuf
#include <string.h>          // For strlen

#define TAG "ConsoleMgr"
#define CONSOLE_UART_NUM UART_NUM_0 // New define for UART port
#define MAX_OUTPUT_FUNCS 5 // Maximum number of registered output functions
#define CONSOLE_VFS_PATH "/dev/myconsole" // Path for the custom VFS console

// Static function to handle UART output
static int s_uart_output_handler(const char *data, size_t size) {
  return uart_write_bytes(CONSOLE_UART_NUM, (const char *)data, size);
}

static console_write_func_t s_output_funcs[MAX_OUTPUT_FUNCS];
static size_t s_num_output_funcs = 0;
static SemaphoreHandle_t s_console_manager_mutex = NULL;
static bool s_initialized = false;

// --- VFS functions for redirecting stdout ---

static int s_cm_vfs_write(int fd, const void *data, size_t size) {
  return console_manager_write_bytes((const char *)data, size);
}

static int s_cm_vfs_open(const char *path, int flags, int mode) {
  // Just return a dummy file descriptor. In a real scenario, this would manage
  // resources. We are simulating a file descriptor that we can write to.
  return 100; // Arbitrary file descriptor
}

static int s_cm_vfs_close(int fd) {
  // Do nothing for this simple example
  return 0;
}

// --- Internal VFS setup function ---

static esp_err_t s_console_manager_setup_vfs_stdout(void) {
  // 1. Define esp_vfs_t structure
  esp_vfs_t custom_vfs = {
      .flags = ESP_VFS_FLAG_DEFAULT,
      .write = &s_cm_vfs_write,
      .open = &s_cm_vfs_open,
      .close = &s_cm_vfs_close,
      .fstat = NULL,  // Not implemented for this example
      .stat = NULL,   // Not implemented for this example
      .link = NULL,   // Not implemented for this example
      .unlink = NULL, // Not implemented for this example
      .rename = NULL, // Not implemented for this example
  };

  // 2. Register custom VFS
  ESP_ERROR_CHECK(esp_vfs_register(CONSOLE_VFS_PATH, &custom_vfs, NULL));

  // 3. Redirect stdout
  // Close the current stdout stream
  fclose(stdout);
  // Open the custom VFS path and associate it with stdout
  stdout = fopen(CONSOLE_VFS_PATH, "w");
  if (stdout == NULL) {
    ESP_LOGE(TAG, "Failed to redirect stdout to %s", CONSOLE_VFS_PATH);
    return ESP_FAIL;
  } else {
    ESP_LOGI(TAG, "Stdout redirected to %s", CONSOLE_VFS_PATH);
    // Set stdout to be unbuffered
    setvbuf(stdout, NULL, _IONBF, 0);
  }
  return ESP_OK;
}

esp_err_t console_manager_init(void) {
  if (s_initialized) {
    ESP_LOGW(TAG, "Console manager already initialized.");
    return ESP_FAIL;
  }

  s_console_manager_mutex = xSemaphoreCreateMutex();
  if (s_console_manager_mutex == NULL) {
    ESP_LOGE(TAG, "Failed to create mutex.");
    return ESP_ERR_NO_MEM;
  }

  s_num_output_funcs = 0;
  for (int i = 0; i < MAX_OUTPUT_FUNCS; i++) {
    s_output_funcs[i] = NULL;
  }

  // 1. Initialize UART driver for default output
  uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_APB,
  };
  uart_driver_install(CONSOLE_UART_NUM, 256, 0, 0, NULL, 0);
  uart_param_config(CONSOLE_UART_NUM, &uart_config);
  uart_set_pin(CONSOLE_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

  // Register UART output handler with Console Manager first
  s_initialized = true;
  ESP_ERROR_CHECK(console_manager_add_output(s_uart_output_handler));
  ESP_ERROR_CHECK(s_console_manager_setup_vfs_stdout()); // Call VFS setup

  ESP_LOGI(TAG, "Console manager initialized.");
  return ESP_OK;
}

esp_err_t console_manager_add_output(console_write_func_t write_func) {
  if (!s_initialized) {
    ESP_LOGE(
        TAG,
        "Console manager not initialized. Call console_manager_init() first.");
    return ESP_FAIL;
  }
  if (write_func == NULL) {
    ESP_LOGE(TAG, "Attempted to add NULL write_func.");
    return ESP_ERR_INVALID_ARG;
  }

  esp_err_t ret = ESP_FAIL;
  if (xSemaphoreTake(s_console_manager_mutex, portMAX_DELAY) == pdTRUE) {
    if (s_num_output_funcs < MAX_OUTPUT_FUNCS) {
      s_output_funcs[s_num_output_funcs++] = write_func;
      ret = ESP_OK;
      ESP_LOGD(TAG, "Added output function. Total: %d", s_num_output_funcs);
    } else {
      ESP_LOGE(TAG, "Maximum number of output functions reached (%d).",
               MAX_OUTPUT_FUNCS);
      ret = ESP_ERR_NO_MEM;
    }
    xSemaphoreGive(s_console_manager_mutex);
  } else {
    ESP_LOGE(TAG, "Failed to take mutex in add_output.");
  }
  return ret;
}

int console_manager_write_bytes(const char *data, size_t size) {
  if (!s_initialized) {
    ESP_LOGE(
        TAG,
        "Console manager not initialized. Call console_manager_init() first.");
    return -1;
  }
  if (data == NULL || size == 0) {
    return 0; // Nothing to write
  }

  int bytes_written_to_any_output = 0;
  if (xSemaphoreTake(s_console_manager_mutex, portMAX_DELAY) == pdTRUE) {
    for (size_t i = 0; i < s_num_output_funcs; i++) {
      if (s_output_funcs[i] != NULL) {
        int res = s_output_funcs[i](data, size);
        if (res > 0) {
          bytes_written_to_any_output = res; // At least one succeeded
        } else if (res < 0) {
          ESP_LOGW(TAG, "Output function at index %d returned error.", i);
        }
      }
    }
    xSemaphoreGive(s_console_manager_mutex);
  } else {
    ESP_LOGE(TAG, "Failed to take mutex in write_bytes.");
    return -1;
  }
  return bytes_written_to_any_output;
}
