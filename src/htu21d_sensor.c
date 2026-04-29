#include "htu21d_sensor.h"

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HTU21D_CMD_SOFT_RESET         0xFE
#define HTU21D_CMD_TRIGGER_TEMP       0xF3
#define HTU21D_CMD_TRIGGER_HUMIDITY   0xF5
#define HTU21D_TEMP_CONV_DELAY_MS     85
#define HTU21D_HUM_CONV_DELAY_MS      30
#define HTU21D_I2C_TIMEOUT_MS         100

static i2c_master_bus_handle_t s_i2c_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static bool s_initialized = false;
static bool s_owns_i2c_bus = false;

static uint8_t htu21d_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x31);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

static esp_err_t htu21d_send_command(uint8_t cmd)
{
    if (!s_dev_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    return i2c_master_transmit(s_dev_handle, &cmd, sizeof(cmd), HTU21D_I2C_TIMEOUT_MS);
}

static esp_err_t htu21d_read_raw(uint8_t command, uint32_t delay_ms, uint16_t *raw_value)
{
    if (!raw_value) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = htu21d_send_command(command);
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(delay_ms));

    uint8_t response[3] = {0};
    ret = i2c_master_receive(s_dev_handle, response, sizeof(response), HTU21D_I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        return ret;
    }

    if (htu21d_crc8(response, 2) != response[2]) {
        return ESP_ERR_INVALID_CRC;
    }

    *raw_value = ((uint16_t)response[0] << 8) | response[1];
    *raw_value &= 0xFFFC;
    return ESP_OK;
}

esp_err_t htu21d_sensor_init(const htu21d_sensor_config_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_OK;
    }

    i2c_master_bus_handle_t bus_handle = (i2c_master_bus_handle_t)cfg->existing_bus;
    s_owns_i2c_bus = false;

    if (bus_handle == NULL) {
        i2c_master_bus_config_t bus_cfg = {0};
        bus_cfg.i2c_port = cfg->i2c_port;
        bus_cfg.sda_io_num = cfg->sda_io_num;
        bus_cfg.scl_io_num = cfg->scl_io_num;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = cfg->enable_internal_pullup ? 1 : 0;

        esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle);
        if (err != ESP_OK) {
            return err;
        }
        s_owns_i2c_bus = true;
    }

    i2c_device_config_t dev_cfg = {0};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = cfg->i2c_address_7bit;
    dev_cfg.scl_speed_hz = cfg->scl_speed_hz;

    esp_err_t ret = i2c_master_bus_add_device(bus_handle, &dev_cfg, &s_dev_handle);
    if (ret != ESP_OK) {
        if (s_owns_i2c_bus) {
            i2c_del_master_bus(bus_handle);
        }
        s_owns_i2c_bus = false;
        return ret;
    }

    s_i2c_bus_handle = bus_handle;

    ret = htu21d_send_command(HTU21D_CMD_SOFT_RESET);
    if (ret != ESP_OK) {
        htu21d_sensor_deinit();
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
    s_initialized = true;
    return ESP_OK;
}

esp_err_t htu21d_sensor_deinit(void)
{
    if (s_dev_handle) {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    if (s_owns_i2c_bus && s_i2c_bus_handle) {
        i2c_del_master_bus(s_i2c_bus_handle);
    }

    s_i2c_bus_handle = NULL;
    s_owns_i2c_bus = false;
    s_initialized = false;
    return ESP_OK;
}

esp_err_t htu21d_sensor_read_temperature(float *temperature)
{
    if (!temperature) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || !s_dev_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t raw = 0;
    esp_err_t ret = htu21d_read_raw(HTU21D_CMD_TRIGGER_TEMP, HTU21D_TEMP_CONV_DELAY_MS, &raw);
    if (ret != ESP_OK) {
        return ret;
    }

    *temperature = -46.85f + (175.72f * ((float)raw / 65536.0f));
    return ESP_OK;
}

esp_err_t htu21d_sensor_read_humidity(float *humidity)
{
    if (!humidity) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || !s_dev_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t raw = 0;
    esp_err_t ret = htu21d_read_raw(HTU21D_CMD_TRIGGER_HUMIDITY, HTU21D_HUM_CONV_DELAY_MS, &raw);
    if (ret != ESP_OK) {
        return ret;
    }

    float rh = -6.0f + (125.0f * ((float)raw / 65536.0f));
    if (rh < 0.0f) {
        rh = 0.0f;
    } else if (rh > 100.0f) {
        rh = 100.0f;
    }

    *humidity = rh;
    return ESP_OK;
}

bool htu21d_sensor_is_initialized(void)
{
    return s_initialized;
}
