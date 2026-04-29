#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int i2c_port;
    int sda_io_num;
    int scl_io_num;
    uint32_t scl_speed_hz;
    uint8_t i2c_address_7bit;
    uint8_t enable_internal_pullup;
    void *existing_bus;
} htu21d_sensor_config_t;

esp_err_t htu21d_sensor_init(const htu21d_sensor_config_t *cfg);
esp_err_t htu21d_sensor_deinit(void);
esp_err_t htu21d_sensor_read_temperature(float *temperature);
esp_err_t htu21d_sensor_read_humidity(float *humidity);
bool htu21d_sensor_is_initialized(void);

#ifdef __cplusplus
}
#endif
