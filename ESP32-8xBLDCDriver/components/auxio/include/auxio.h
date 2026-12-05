#ifndef AUXIO_H
#define AUXIO_H

#include <stdbool.h>

#include "esp_err.h"

typedef enum {
    AUXIO_LED_1,
    AUXIO_LED_2,
} auxio_led_t;

esp_err_t auxio_init(void);
esp_err_t auxio_set_led(auxio_led_t led, bool enabled);
esp_err_t auxio_set_power_enabled(bool enabled);
esp_err_t auxio_set_precharge_enabled(bool enabled);

#endif // AUXIO_H
