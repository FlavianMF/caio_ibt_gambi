/**
 * @file rc_receiver.h
 * @author Flavian Melquiades (flavian.melquiades@gmail.com)
 * @brief
 * @version 0.1
 * @date 2025-03-31
 *
 * @copyright Copyright (c) 2025
 *
 */
#ifndef __RC_RECEIVER_H__
#define __RC_RECEIVER_H__

#include "driver/rmt_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef struct {
    rmt_channel_handle_t rx_channel;
    QueueHandle_t receive_queue;
    volatile uint32_t pulse_width_us; // Stores the latest received pulse width in microseconds
    int gpio_num;
} rc_receiver_channel_t;

/**
 * @brief Initializes an RC receiver channel on a specified GPIO.
 *
 * @param gpio_num The GPIO number to configure for RMT reception.
 * @return A pointer to an initialized rc_receiver_channel_t structure, or NULL on failure.
 */
rc_receiver_channel_t* rc_receiver_init_channel(int gpio_num);

/**
 * @brief Starts the RMT reception task for a given RC receiver channel.
 *
 * @param pvParameters Pointer to the rc_receiver_channel_t structure.
 */
void rc_receiver_task(void *pvParameters);

/**
 * @brief Gets the latest pulse width received on an RC receiver channel.
 *
 * @param channel_handle Pointer to the rc_receiver_channel_t structure.
 * @return The latest pulse width in microseconds, or 0 if no pulse has been received.
 */
uint32_t rc_receiver_get_pulse_width(rc_receiver_channel_t* channel_handle);


#endif // __RC_RECEIVER_H__