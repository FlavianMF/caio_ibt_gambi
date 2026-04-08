/*
 * SPDX-FileCopyrightText: 2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* FreeRTOS includes */
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

/*
 * DEFINES
 ****************************************************************************************
 */
// #define SUPPORT_HEARTBEAT
// #define SPP_DEBUG_MODE

#define SPP_DATA_MAX_LEN (512)
#define SPP_CMD_MAX_LEN (20)
#define SPP_STATUS_MAX_LEN (20)
#define SPP_DATA_BUFF_MAX_LEN (2 * 1024)

// Custom tag for the component
#define BLE_SPP_COMP_TAG "BLE_SPP_COMP"

typedef struct {
  uint8_t *data;
  uint16_t len;
} spp_recv_data_t;

extern QueueHandle_t spp_recv_data_queue;
void spp_recv_data_task(void *pvParameters);
int ble_spp_printf(const char *format, ...);
int ble_spp_vprintf_callback(const char *format,
                             va_list args); // New declaration
esp_err_t ble_spp_component_init(void);

// Function to handle incoming BLE data, used by ble_spp_set_input_callback
typedef void (*ble_spp_input_callback_t)(const uint8_t *data, uint16_t len);

/**
 * @brief Sets a callback function to be called when incoming BLE data is
 * received. This decouples the BLE component from the console component.
 * @param callback The function to set as the input callback. Pass NULL to
 * disable.
 */
void ble_spp_set_input_callback(ble_spp_input_callback_t callback);

esp_err_t ble_spp_is_connected(bool *connected);
bool ble_spp_is_service_ready(void); // New declaration

/// Attributes State Machine
enum {
  SPP_IDX_SVC,

  SPP_IDX_SPP_DATA_RECV_CHAR,
  SPP_IDX_SPP_DATA_RECV_VAL,

  SPP_IDX_SPP_DATA_NOTIFY_CHAR,
  SPP_IDX_SPP_DATA_NTY_VAL,
  SPP_IDX_SPP_DATA_NTF_CFG,

  SPP_IDX_SPP_COMMAND_CHAR,
  SPP_IDX_SPP_COMMAND_VAL,

  SPP_IDX_SPP_STATUS_CHAR,
  SPP_IDX_SPP_STATUS_VAL,
  SPP_IDX_SPP_STATUS_CFG,

#ifdef SUPPORT_HEARTBEAT
  SPP_IDX_SPP_HEARTBEAT_CHAR,
  SPP_IDX_SPP_HEARTBEAT_VAL,
  SPP_IDX_SPP_HEARTBEAT_CFG,
#endif

  SPP_IDX_NB,
};
