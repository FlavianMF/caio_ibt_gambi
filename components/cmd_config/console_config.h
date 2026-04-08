#ifndef CONSOLE_CONFIG_H__
#define CONSOLE_CONFIG_H__

#include "esp_err.h"
#include <stdarg.h> // Required for va_list

/**
 * @brief Function signature for an extra vprintf callback.
 *        Callbacks registered with this will receive all vprintf output.
 * @param format The format string.
 * @param args The va_list of arguments.
 * @return The number of characters written, or a negative value on error.
 */
typedef int (*console_vprintf_callback_t)(const char *format, va_list args);

/**
 * @brief Sets an extra vprintf callback function.
 *        This function will be called in addition to the standard vprintf.
 * @param callback The function to set as the extra vprintf callback. Pass NULL to disable.
 */
void console_set_extra_vprintf_callback(console_vprintf_callback_t callback);

typedef enum {
    CONSOLE_OUTPUT_TARGET_UART,
    CONSOLE_OUTPUT_TARGET_BLE
} console_output_target_t;

/**
 * @brief Sets the active output target for console printf-like functions.
 *        This directs where subsequent console output will go.
 * @param target The desired output target (UART or BLE).
 */
void console_set_active_output_target(console_output_target_t target);




/**
 * @brief Sends formatted output to the console (UART and any extra registered callback).
 *        This function is intended for command results and does not add ESP_LOG tags.
 * @param format The format string.
 * @param args The va_list of arguments.
 */
void console_send_response_vprintf(const char *format, va_list args);

/**
 * @brief Sends formatted output to the console (UART and any extra registered callback).
 *        This function is intended for command results and does not add ESP_LOG tags.
 * @param format The format string.
 * @param ... Variable arguments according to the format string.
 */
void console_send_response_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

/**
 * @brief Injects a string of data as input into the console.
 * @param data The string to inject.
 * @param len The length of the string.
 */
void console_inject_input(const char *data, size_t len);

esp_err_t setup_console(void);

#endif // CONSOLE_CONFIG_H__
