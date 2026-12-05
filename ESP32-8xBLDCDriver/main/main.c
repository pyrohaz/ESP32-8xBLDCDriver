#include <stdbool.h>
#include <stdint.h>

#include "auxio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_protocol.h"
#include "rs485.h"
#include "webserver.h"

#define PROGRAM_PERIOD_MS       25
#define PROGRAM_POSITION_MIN    1000
#define PROGRAM_POSITION_MAX    3000
#define PROGRAM_INITIAL_POSITION 2000
#define PROGRAM_INITIAL_STEP    200

typedef struct {
    int16_t position;
    int16_t step;
    int16_t applied_step;
    bool capture_active;
    size_t sample_count;
    int64_t previous_cycle_at;
} program_state_t;

static program_state_t s_program = {
    .position = PROGRAM_INITIAL_POSITION,
    .step = PROGRAM_INITIAL_STEP,
};

static bool program_write(uint8_t device, uint8_t reg, uint16_t value)
{
    return (device == 7 || device == 8) &&
           rs485_write(device, reg, RS485_WIDTH_16, value);
}

static bool program_read(uint8_t device, uint8_t reg, uint16_t *value)
{
    uint64_t raw_value = 0;
    if ((device != 7 && device != 8) || value == NULL ||
        !rs485_read(device, reg, RS485_WIDTH_16, &raw_value)) {
        return false;
    }
    *value = (uint16_t)raw_value;
    return true;
}

static void start_capture(void)
{
    s_program.sample_count = 0;
    s_program.capture_active = true;
    webserver_start_position_capture();
}

static void reverse_at_limit(void)
{
    if (s_program.position >= PROGRAM_POSITION_MAX && s_program.step > 0) {
        s_program.position = PROGRAM_POSITION_MAX;
        s_program.step = -s_program.step;
    } else if (s_program.position <= PROGRAM_POSITION_MIN &&
               s_program.step < 0) {
        s_program.position = PROGRAM_POSITION_MIN;
        s_program.step = -s_program.step;
    }
}

static void check_position_limit(uint8_t device, uint16_t position)
{
    if (position > 3700 || position < 300) {
        (void)program_write(device, MOTOR_REG_ENABLE, 0);
    }
}

static void program_control_step(bool mode_entered)
{
    const int16_t requested_step = webserver_get_program_dir();
    const int16_t previous_step = s_program.step;

    if (mode_entered || requested_step != s_program.applied_step) {
        s_program.step = requested_step;
        s_program.applied_step = requested_step;
    }

    if (mode_entered) {
        (void)rs485_write(DEV_ADDR_BROADCAST, MOTOR_REG_ENABLE,
                          RS485_WIDTH_16, 1);
        (void)program_write(8, MOTOR_REG_POSITION_SETPOINT, 1500);
        (void)program_write(7, MOTOR_REG_POSITION_SETPOINT, 1500);
        start_capture();
    }

    s_program.position += s_program.step;
    reverse_at_limit();

    if (!mode_entered &&
        previous_step <= 0 && s_program.step > 0) {
        start_capture();
    }

    (void)program_write(8, MOTOR_REG_POSITION_SETPOINT,
                        (uint16_t)s_program.position);
    (void)program_write(7, MOTOR_REG_POSITION_SETPOINT,
                        (uint16_t)s_program.position);

    uint16_t motor7_position = 0;
    uint16_t motor8_position = 0;
    if (program_read(8, MOTOR_REG_CURRENT_POSITION, &motor8_position)) {
        check_position_limit(8, motor8_position);
    }
    if (program_read(7, MOTOR_REG_CURRENT_POSITION, &motor7_position)) {
        check_position_limit(7, motor7_position);
    }

    if (s_program.capture_active) {
        webserver_add_position_capture((uint16_t)s_program.position,
                                       motor7_position, motor8_position);
        s_program.capture_active =
            ++s_program.sample_count < POSITION_CAPTURE_CAPACITY;
    }

    const int64_t now = esp_timer_get_time();
    ESP_LOGI("program", "Position: %d 8: %u 7: %u; step time: %lld us",
             (int)s_program.position, (unsigned)motor8_position,
             (unsigned)motor7_position, now - s_program.previous_cycle_at);
    s_program.previous_cycle_at = now;
}

static esp_err_t sequence_power(void)
{
    esp_err_t err = auxio_set_precharge_enabled(false);
    if (err == ESP_OK) {
        err = auxio_set_power_enabled(false);
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    if (err == ESP_OK) {
        err = auxio_set_precharge_enabled(true);
    }
    vTaskDelay(pdMS_TO_TICKS(300));

    if (err == ESP_OK) {
        err = auxio_set_power_enabled(true);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
    return err;
}

void app_main(void)
{
    esp_err_t err = auxio_init();
    if (err != ESP_OK) {
        ESP_LOGE("main", "Auxiliary I/O initialization failed: %s",
                 esp_err_to_name(err));
        return;
    }

    const bool rs485_ready = rs485_init();
    if (!rs485_ready) {
        ESP_LOGE("main", "Failed to initialize RS485");
    }

    err = sequence_power();
    if (err != ESP_OK) {
        ESP_LOGE("main", "Power sequencing failed: %s", esp_err_to_name(err));
        return;
    }

    err = webserver_init();
    if (err != ESP_OK) {
        ESP_LOGE("main", "Webserver initialization failed: %s",
                 esp_err_to_name(err));
    } else if (rs485_ready) {
        err = webserver_start_motor_bus();
        if (err != ESP_OK) {
            ESP_LOGE("main", "Motor bus task startup failed: %s",
                     esp_err_to_name(err));
        }
    }

    uint8_t led_toggle_count = 0;
    bool led_enabled = false;
    TickType_t wake = xTaskGetTickCount();
    bool previous_web_control = webserver_get_web_control();
    for (;;) {
        const bool web_control = webserver_get_web_control();
        if (!web_control) {
            program_control_step(web_control != previous_web_control);
        }
        previous_web_control = web_control;

        if (++led_toggle_count >= 20U) {
            led_toggle_count = 0;
            led_enabled = !led_enabled;
            (void)auxio_set_led(AUXIO_LED_1, led_enabled);
            (void)auxio_set_led(AUXIO_LED_2, !led_enabled);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PROGRAM_PERIOD_MS));
    }
}
