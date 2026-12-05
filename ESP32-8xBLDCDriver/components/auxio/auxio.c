#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"
#include "auxio.h"
#include "board.h"

static bool s_initialized;

esp_err_t auxio_init(void)
{
    const gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << PIN_LED1) |
                        (1ULL << PIN_LED2) |
                        (1ULL << PIN_PWR_EN) |
                        (1ULL << PIN_PRECHG_EN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    s_initialized = false;

    esp_err_t err = gpio_config(&output_config);
    if (err != ESP_OK) {
        return err;
    }

    const gpio_num_t outputs[] = {
        PIN_LED1, PIN_LED2, PIN_PWR_EN, PIN_PRECHG_EN
    };
    for (size_t i = 0; i < sizeof(outputs) / sizeof(outputs[0]); ++i) {
        err = gpio_set_level(outputs[i], 0);
        if (err != ESP_OK) {
            return err;
        }
    }

    s_initialized = true;
    return ESP_OK;
}

esp_err_t auxio_set_led(auxio_led_t led, bool enabled)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    gpio_num_t pin;
    switch (led) {
    case AUXIO_LED_1:
        pin = PIN_LED1;
        break;
    case AUXIO_LED_2:
        pin = PIN_LED2;
        break;
    default:
        return ESP_ERR_INVALID_ARG;
    }

    return gpio_set_level(pin, enabled ? 1 : 0);
}

esp_err_t auxio_set_power_enabled(bool enabled)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return gpio_set_level(PIN_PWR_EN, enabled ? 1 : 0);
}

esp_err_t auxio_set_precharge_enabled(bool enabled)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    return gpio_set_level(PIN_PRECHG_EN, enabled ? 1 : 0);
}
