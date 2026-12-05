#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "board.h"
#include "rs485.h"

#define RS485_UART              UART_NUM_1
#define RS485_BAUD_RATE         500000
#define RS485_RX_BUFFER_SIZE    256
#define RS485_RESPONSE_TIMEOUT  pdMS_TO_TICKS(5)
#define RS485_BUS_GUARD_US      30U
#define RS485_MAX_DATA_BYTES    8U
#define RS485_MAX_RESPONSE_SIZE (2U * RS485_MAX_DATA_BYTES + 2U)

static const char *TAG = "rs485";
static SemaphoreHandle_t s_mutex;
static bool s_initialized;

static const char s_hex_digits[] = "0123456789ABCDEF";

static uint8_t crc8_update(uint8_t crc, uint8_t value)
{
    crc ^= value;
    for (uint8_t bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80U) != 0U
                ? (uint8_t)((crc << 1) ^ 0x07U)
                : (uint8_t)(crc << 1);
    }
    return crc;
}

static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc = crc8_update(crc, data[i]);
    }
    return crc;
}

static bool transfer_parameters(rs485_width_t width, bool write,
                                uint8_t *byte_count, char *type)
{
    switch (width) {
    case RS485_WIDTH_8:
        *byte_count = 1;
        *type = write ? 'R' : 'r';
        break;
    case RS485_WIDTH_16:
        *byte_count = 2;
        *type = write ? 'S' : 's';
        break;
    case RS485_WIDTH_32:
        *byte_count = 4;
        *type = write ? 'T' : 't';
        break;
    case RS485_WIDTH_64:
        *byte_count = 8;
        *type = write ? 'U' : 'u';
        break;
    default:
        return false;
    }
    return true;
}

static int hex_value(uint8_t character)
{
    if (character >= '0' && character <= '9') {
        return character - '0';
    }
    if (character >= 'A' && character <= 'F') {
        return character - 'A' + 10;
    }
    if (character >= 'a' && character <= 'f') {
        return character - 'a' + 10;
    }
    return -1;
}

static void append_hex_byte(uint8_t byte, uint8_t *buffer, size_t *length)
{
    buffer[(*length)++] = (uint8_t)s_hex_digits[byte >> 4];
    buffer[(*length)++] = (uint8_t)s_hex_digits[byte & 0x0FU];
}

static bool send_request(const uint8_t *request, size_t length,
                         bool wait_for_tx_done)
{
    if (uart_flush_input(RS485_UART) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear stale UART input");
        return false;
    }

    int written = uart_write_bytes(RS485_UART, request, length);
    if (written != (int)length) {
        ESP_LOGE(TAG, "RS485 transmission failed (written %d of %u bytes)",
                 written, (unsigned)length);
        return false;
    }
    if (wait_for_tx_done) {
        const esp_err_t err =
            uart_wait_tx_done(RS485_UART, RS485_RESPONSE_TIMEOUT);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "RS485 transmission completion failed: %s",
                     esp_err_to_name(err));
            return false;
        }
    }
    return true;
}

bool rs485_init(void)
{
    if (s_initialized) {
        return true;
    }

    const uart_config_t uart_config = {
        .baud_rate = RS485_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_param_config(RS485_UART, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure UART: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_driver_install(RS485_UART, RS485_RX_BUFFER_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install UART driver: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_set_pin(RS485_UART, PIN_RS485_TX, PIN_RS485_RX,
                       PIN_RX485_DIR, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure UART pins: %s", esp_err_to_name(err));
        uart_driver_delete(RS485_UART);
        return false;
    }

    err = uart_set_mode(RS485_UART, UART_MODE_RS485_HALF_DUPLEX);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure RS485 mode: %s", esp_err_to_name(err));
        uart_driver_delete(RS485_UART);
        return false;
    }

    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create driver mutex");
        uart_driver_delete(RS485_UART);
        return false;
    }

    s_initialized = true;
    return true;
}

bool rs485_write(uint8_t dev_addr, uint8_t reg_addr, rs485_width_t width,
                 uint64_t value)
{
    uint8_t byte_count;
    char type;
    if (!s_initialized) {
        ESP_LOGE(TAG, "Driver is not initialized");
        return false;
    }
    if (dev_addr > DEV_ADDR_MAX ||
        !transfer_parameters(width, true, &byte_count, &type) ||
        (uint16_t)reg_addr + byte_count > 256U) {
        ESP_LOGE(TAG, "Invalid write arguments");
        return false;
    }

    uint8_t request[1U + 1U + 2U + 2U * RS485_MAX_DATA_BYTES + 2U];
    uint8_t crc_data[3U + RS485_MAX_DATA_BYTES];
    size_t request_length = 0;
    size_t crc_length = 0;

    request[request_length++] = (uint8_t)type;
    request[request_length++] = (uint8_t)s_hex_digits[dev_addr];
    append_hex_byte(reg_addr, request, &request_length);
    crc_data[crc_length++] = (uint8_t)type;
    crc_data[crc_length++] = dev_addr;
    crc_data[crc_length++] = reg_addr;

    for (uint8_t i = 0; i < byte_count; ++i) {
        uint8_t shift = (uint8_t)((byte_count - 1U - i) * 8U);
        uint8_t byte = (uint8_t)(value >> shift);
        append_hex_byte(byte, request, &request_length);
        crc_data[crc_length++] = byte;
    }
    append_hex_byte(crc8(crc_data, crc_length), request, &request_length);

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool success = send_request(request, request_length, true);
    esp_rom_delay_us(RS485_BUS_GUARD_US);
    xSemaphoreGive(s_mutex);
    return success;
}

bool rs485_read(uint8_t dev_addr, uint8_t reg_addr, rs485_width_t width,
                uint64_t *value)
{
    uint8_t byte_count;
    char type;
    if (!s_initialized) {
        ESP_LOGE(TAG, "Driver is not initialized");
        return false;
    }
    if (dev_addr < DEV_ADDR_MIN || dev_addr > DEV_ADDR_MAX ||
        value == NULL ||
        !transfer_parameters(width, false, &byte_count, &type) ||
        (uint16_t)reg_addr + byte_count > 256U) {
        ESP_LOGE(TAG, "Invalid read arguments");
        return false;
    }

    uint8_t request[] = {
        (uint8_t)type,
        (uint8_t)s_hex_digits[dev_addr],
        (uint8_t)s_hex_digits[reg_addr >> 4],
        (uint8_t)s_hex_digits[reg_addr & 0x0FU],
    };
    uint8_t response[RS485_MAX_RESPONSE_SIZE];
    size_t response_length = (size_t)byte_count * 2U + 2U;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    bool success = send_request(request, sizeof(request), false);
    int received = success
            ? uart_read_bytes(RS485_UART, response, response_length,
                              RS485_RESPONSE_TIMEOUT)
            : 0;
    if (success && received != (int)response_length) {
        success = false;
    }

    uint64_t received_value = 0;
    uint8_t crc_data[3U + RS485_MAX_DATA_BYTES] = {
        (uint8_t)type, dev_addr, reg_addr
    };
    size_t crc_length = 3;
    for (uint8_t i = 0; success && i < byte_count; ++i) {
        int high = hex_value(response[2U * i]);
        int low = hex_value(response[2U * i + 1U]);
        if (high < 0 || low < 0) {
            ESP_LOGE(TAG, "Read response contains invalid hexadecimal data");
            success = false;
            break;
        }
        uint8_t byte = (uint8_t)((high << 4) | low);
        crc_data[crc_length++] = byte;
        received_value = (received_value << 8) | byte;
    }

    if (success) {
        int crc_high = hex_value(response[2U * byte_count]);
        int crc_low = hex_value(response[2U * byte_count + 1U]);
        if (crc_high < 0 || crc_low < 0 ||
            (uint8_t)((crc_high << 4) | crc_low) != crc8(crc_data, crc_length)) {
            ESP_LOGE(TAG, "Read response checksum mismatch");
            success = false;
        } else {
            *value = received_value;
        }
    }
    esp_rom_delay_us(RS485_BUS_GUARD_US);
    xSemaphoreGive(s_mutex);
    return success;
}
