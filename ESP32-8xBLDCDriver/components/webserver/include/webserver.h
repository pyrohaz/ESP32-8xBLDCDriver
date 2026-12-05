#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t webserver_init(void);
esp_err_t webserver_start_motor_bus(void);
bool webserver_get_web_control(void);
int16_t webserver_get_program_dir(void);
#define POSITION_CAPTURE_CAPACITY 256

void webserver_start_position_capture(void);
void webserver_add_position_capture(uint16_t reference, uint16_t motor7,
                                    uint16_t motor8);
