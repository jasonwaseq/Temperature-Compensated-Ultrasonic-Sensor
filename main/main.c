#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "hal/cpu_hal.h"

#define TAG "RCWL1601"

#define TRIG_PIN   4   // GPIO for RCWL-1601 trigger
#define ECHO_PIN   5   // GPIO for RCWL-1601 echo

// I2C for SHTC3
#define I2C_MASTER_SCL_IO 8
#define I2C_MASTER_SDA_IO 10
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 100000
#define I2C_MASTER_TIMEOUT_MS 1000
#define SHTC3_ADDR 0x70
#define SHTC3_CMD_WAKE  0x3517
#define SHTC3_CMD_SLEEP 0xB098
#define SHTC3_CMD_MEAS  0x7CA2

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;

// Speed of sound
#define SPEED_OF_SOUND_BASE 331.3
#define SPEED_OF_SOUND_SLOPE 0.606

// Number of measurements to average
#define PULSE_AVERAGE_COUNT 5

// CRC-8 for SHTC3
static bool check_crc(uint8_t *data, uint8_t len, uint8_t crc)
{
    uint8_t crc_calc = 0xFF;
    for (int i = 0; i < len; i++) {
        crc_calc ^= data[i];
        for (int j = 0; j < 8; j++) {
            crc_calc = (crc_calc & 0x80) ? ((crc_calc << 1) ^ 0x31) : (crc_calc << 1);
        }
    }
    return crc_calc == crc;
}

// I2C init
static esp_err_t i2c_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SHTC3_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));
    return ESP_OK;
}

static void shtc3_wake(void)
{
    uint8_t cmd[2] = {SHTC3_CMD_WAKE >> 8, SHTC3_CMD_WAKE & 0xFF};
    i2c_master_transmit(dev_handle, cmd, 2, I2C_MASTER_TIMEOUT_MS);
    vTaskDelay(pdMS_TO_TICKS(15));
}

static void shtc3_sleep(void)
{
    uint8_t cmd[2] = {SHTC3_CMD_SLEEP >> 8, SHTC3_CMD_SLEEP & 0xFF};
    i2c_master_transmit(dev_handle, cmd, 2, I2C_MASTER_TIMEOUT_MS);
}

static esp_err_t shtc3_read_measurement(uint16_t *temp_raw)
{
    uint8_t cmd[2] = {SHTC3_CMD_MEAS >> 8, SHTC3_CMD_MEAS & 0xFF};
    ESP_ERROR_CHECK(i2c_master_transmit(dev_handle, cmd, 2, I2C_MASTER_TIMEOUT_MS));
    vTaskDelay(pdMS_TO_TICKS(15));

    uint8_t data[6];
    ESP_ERROR_CHECK(i2c_master_receive(dev_handle, data, 6, I2C_MASTER_TIMEOUT_MS));

    if (!check_crc(data, 2, data[2])) return ESP_FAIL;

    *temp_raw = (data[0] << 8) | data[1];
    return ESP_OK;
}

static float convert_temp(uint16_t raw)
{
    return ((175.0f * raw) / 65535.0f) - 45.0f;
}

// Measure a single echo pulse in CPU cycles
static uint64_t measure_pulse_cycles(int gpio_num, int level, uint64_t timeout_us)
{
    uint64_t timeout_cycles = timeout_us * 160; // CPU 160 MHz
    uint64_t start = cpu_hal_get_cycle_count();

    while (gpio_get_level(gpio_num) != level) {
        if ((cpu_hal_get_cycle_count() - start) > timeout_cycles) return 0;
    }

    uint64_t pulse_start = cpu_hal_get_cycle_count();
    while (gpio_get_level(gpio_num) == level) {
        if ((cpu_hal_get_cycle_count() - pulse_start) > timeout_cycles) return 0;
    }

    return cpu_hal_get_cycle_count() - pulse_start;
}

// Trigger RCWL pulse
static void trigger_sensor(void)
{
    gpio_set_level(TRIG_PIN, 0);
    esp_rom_delay_us(2);
    gpio_set_level(TRIG_PIN, 1);
    esp_rom_delay_us(10);
    gpio_set_level(TRIG_PIN, 0);
}

void app_main(void)
{
    ESP_ERROR_CHECK(i2c_init());
    ESP_LOGI(TAG, "I2C initialized");

    // Configure RCWL GPIOs
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << TRIG_PIN),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << ECHO_PIN);
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    while (1) {
        // Average multiple pulse measurements
        float distance_sum = 0;
        int valid_counts = 0;

        for (int i = 0; i < PULSE_AVERAGE_COUNT; i++) {
            trigger_sensor();
            uint64_t pulse_cycles = measure_pulse_cycles(ECHO_PIN, 1, 25000);
            if (pulse_cycles > 0) {
                float duration_us = (float)pulse_cycles / 160.0f; // cycles → µs
                float distance_cm = (duration_us * SPEED_OF_SOUND_BASE) / (2 * 10000.0f); // initial estimate
                distance_sum += distance_cm;
                valid_counts++;
            }
            vTaskDelay(pdMS_TO_TICKS(50)); // small delay between pulses
        }

        float distance_avg = (valid_counts > 0) ? distance_sum / valid_counts : 0;

        // Read temperature
        shtc3_wake();
        uint16_t temp_raw = 0;
        float temp_c = 25.0;
        if (shtc3_read_measurement(&temp_raw) == ESP_OK) {
            temp_c = convert_temp(temp_raw);
        }
        shtc3_sleep();

        // Adjust distance with temperature-corrected speed of sound
        float speed_of_sound = SPEED_OF_SOUND_BASE + (SPEED_OF_SOUND_SLOPE * temp_c);
        distance_avg = distance_avg * (speed_of_sound / SPEED_OF_SOUND_BASE); // adjust cm

        if (valid_counts > 0) {
            printf("Distance: %.2f cm at %.1f°C\n", distance_avg, temp_c);
        } else {
            printf("No echo detected\n");
        }

        vTaskDelay(pdMS_TO_TICKS(1000)); // 1 second between full readings
    }
}

