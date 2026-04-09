#include "rc_receiver.h"

#include "esp_log.h"
#include "esp_err.h"
#include <string.h> // For memset
#include <stdlib.h> // For malloc

static const char TAG[] = "RC_RECEIVER";

// Callback function for RMT RX done event
static bool rc_rx_done_callback(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *user_data)
{
    BaseType_t high_task_wakeup = pdFALSE;
    rc_receiver_channel_t *rc_channel = (rc_receiver_channel_t *)user_data;

    // Send the received RMT symbols to the parser task
    // It's important to copy the data if the queue is going to process it later,
    // as edata->received_symbols might be overwritten by the RMT driver.
    // For now, we'll just send the event data directly.
    xQueueSendFromISR(rc_channel->receive_queue, edata, &high_task_wakeup);

    return high_task_wakeup == pdTRUE;
}

rc_receiver_channel_t* rc_receiver_init_channel(int gpio_num)
{
    rc_receiver_channel_t *rc_channel = (rc_receiver_channel_t *)malloc(sizeof(rc_receiver_channel_t));
    if (rc_channel == NULL) {
        ESP_LOGE(TAG, "Failed to allocate memory for RC receiver channel");
        return NULL;
    }
    memset(rc_channel, 0, sizeof(rc_receiver_channel_t));

    rc_channel->gpio_num = gpio_num;
    rc_channel->receive_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    if (rc_channel->receive_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create receive queue for GPIO %d", gpio_num);
        free(rc_channel);
        return NULL;
    }

    rmt_rx_channel_config_t rx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1 * 1000 * 1000, // 1 MHz tick resolution, i.e., 1 tick = 1 µs
        .mem_block_symbols = 64,
        .gpio_num = gpio_num,
        .flags.invert_in = false,
        .flags.with_dma = false,
    };

    if (rmt_new_rx_channel(&rx_chan_config, &rc_channel->rx_channel) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create RMT RX channel for GPIO %d", gpio_num);
        vQueueDelete(rc_channel->receive_queue);
        free(rc_channel);
        return NULL;
    }

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = rc_rx_done_callback,
    };
    if (rmt_rx_register_event_callbacks(rc_channel->rx_channel, &cbs, rc_channel) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register RMT RX event callbacks for GPIO %d", gpio_num);
        rmt_del_channel(rc_channel->rx_channel);
        vQueueDelete(rc_channel->receive_queue);
        free(rc_channel);
        return NULL;
    }

    if (rmt_enable(rc_channel->rx_channel) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable RMT channel for GPIO %d", gpio_num);
        rmt_del_channel(rc_channel->rx_channel);
        vQueueDelete(rc_channel->receive_queue);
        free(rc_channel);
        return NULL;
    }

    ESP_LOGI(TAG, "RC Receiver channel initialized on GPIO %d", gpio_num);
    return rc_channel;
}

void rc_receiver_task(void *pvParameters)
{
    rc_receiver_channel_t *rc_channel = (rc_receiver_channel_t *)pvParameters;
    if (rc_channel == NULL) {
        ESP_LOGE(TAG, "RC Receiver task received NULL parameters");
        vTaskDelete(NULL);
    }

    rmt_receive_config_t receive_config = {
        .signal_range_min_ns = 1000,        // 1us
        .signal_range_max_ns = 2500000,     // 2.5ms (max for standard RC usually 2ms, but give some buffer)
    };
    rmt_symbol_word_t raw_symbols[64]; // Enough for a single pulse

    while (1) {
        // Start RMT reception
        if (rmt_receive(rc_channel->rx_channel, raw_symbols, sizeof(raw_symbols), &receive_config) == ESP_OK) {
            rmt_rx_done_event_data_t data;
            // Wait for data to be received
            if (xQueueReceive(rc_channel->receive_queue, &data, pdMS_TO_TICKS(100))) { // 100ms timeout
                rmt_symbol_word_t *symbols = data.received_symbols;
                if (data.num_symbols > 0) {
                    uint32_t duration_us = symbols[0].duration0; // Assuming a single pulse
                    // Update the pulse width
                    rc_channel->pulse_width_us = duration_us;
                    ESP_LOGD(TAG, "GPIO %d: Pulse received: %lu us", rc_channel->gpio_num, duration_us);
                } else {
                    ESP_LOGW(TAG, "GPIO %d: Received RMT event with no symbols", rc_channel->gpio_num);
                }
            } else {
                // Timeout, no pulse received within the period, might indicate signal loss
                // Keep the last known pulse_width_us, or set to a default/fail-safe value if needed.
                // For now, we just log it.
                ESP_LOGD(TAG, "GPIO %d: RMT receive timed out, no pulse detected.", rc_channel->gpio_num);
            }
        } else {
            ESP_LOGE(TAG, "GPIO %d: Error starting RMT receive", rc_channel->gpio_num);
            vTaskDelay(pdMS_TO_TICKS(100)); // Delay before trying again
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // Small delay to yield to other tasks
    }
}

uint32_t rc_receiver_get_pulse_width(rc_receiver_channel_t* channel_handle)
{
    if (channel_handle == NULL) {
        return 0; // Or some error indicator
    }
    return channel_handle->pulse_width_us;
}