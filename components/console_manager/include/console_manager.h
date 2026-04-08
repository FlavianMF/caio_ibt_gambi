#ifndef CONSOLE_MANAGER_H
#define CONSOLE_MANAGER_H

#include "esp_err.h"
#include <stddef.h> // For size_t

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Type definition for a console output function.
 *        These functions receive raw byte data to be written to an output.
 *
 * @param data Pointer to the data to be written.
 * @param size Number of bytes to write.
 * @return The number of bytes successfully written, or -1 on error.
 */
typedef int (*console_write_func_t)(const char *data, size_t size);

/**
 * @brief Initializes the console manager component.
 *        This must be called before adding any output functions or writing data.
 *
 * @return
 *    - ESP_OK on success.
 *    - ESP_ERR_NO_MEM if memory allocation fails.
 *    - ESP_FAIL if initialization has already occurred.
 */
esp_err_t console_manager_init(void);

/**
 * @brief Adds a console output function to the manager.
 *        All data written via console_manager_write_bytes will be passed to
 *        registered functions.
 *
 * @param write_func The function to register.
 * @return
 *    - ESP_OK on success.
 *    - ESP_ERR_INVALID_ARG if write_func is NULL.
 *    - ESP_ERR_NO_MEM if no more slots are available for output functions.
 *    - ESP_FAIL if the console manager has not been initialized.
 */
esp_err_t console_manager_add_output(console_write_func_t write_func);

/**
 * @brief Writes raw byte data through all registered console output functions.
 *
 * @param data Pointer to the data to be written.
 * @param size Number of bytes to write.
 * @return The number of bytes successfully written to at least one output,
 *         or -1 if no outputs are registered or an error occurs.
 */
int console_manager_write_bytes(const char *data, size_t size);

#ifdef __cplusplus
}
#endif

#endif // CONSOLE_MANAGER_H
