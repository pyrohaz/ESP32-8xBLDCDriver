#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_protocol.h"
#include "nvs_flash.h"
#include "rs485.h"
#include "sdkconfig.h"
#include "webserver.h"

#define MOTOR_BUS_TASK_STACK        4096
#define SETPOINT_INTERVAL_MS        50
#define POLL_INTERVAL_MS            10
#define OFFLINE_PROBE_INTERVAL_MS   500
#define DEVICE_ONLINE_TIMEOUT_MS    2000
#define DEFAULT_CURRENT_LIMIT_MA    2000
#define DEFAULT_CURRENT_LIMIT_PID_P 1024
#define DEFAULT_CURRENT_LIMIT_PID_I 16
#define ZEROING_CURRENT_LIMIT_MA    400
#define ZEROING_STEP_COUNTS         32
#define ZEROING_PID_P               1200
#define ZEROING_STABLE_TOLERANCE    20
#define ZEROING_MINIMUM_MOVEMENT    24
#define ZEROING_TIMEOUT_MS          30000
#define ENCODER_COUNTS_PER_REV      4096
#define BUMP_STOP_ZERO_OFFSET       1727
#define RELATIVE_POSITION_MIN       (-2368)
#define RELATIVE_POSITION_MAX       1727
#define GAIT_LEFT_MOTOR_INDEX       6
#define GAIT_RIGHT_MOTOR_INDEX      7
#define GAIT_PROXIMAL_LENGTH_MM     60.0f
#define GAIT_DISTAL_LENGTH_MM       175.0f
#define GAIT_BASE_SEPARATION_MM     138.0f
#define GAIT_DEFAULT_LIFT_MM        37.0f
#define GAIT_DEFAULT_SWING_MM       100.0f
#define GAIT_DEFAULT_STANCE_FRACTION 0.40f
#define GAIT_DEFAULT_FREQUENCY_HZ   1.85f
#define GAIT_DEFAULT_REACH_MM       195.0f
#define GAIT_START_RAMP_TICKS       20
#define READ_VALUE_MASK_POSITION    0x01
#define READ_VALUE_MASK_TEMPERATURE 0x02
#define READ_VALUE_MASK_THERMISTOR  0x04
#define READ_VALUE_MASK_CURRENT     0x08
#define PENDING_ENABLE              0x01
#define PENDING_PID_P               0x02
#define PENDING_PID_I               0x04
#define PENDING_PID_D               0x08
#define PENDING_CURRENT_LIMIT       0x10
#define PENDING_CURRENT_LIMIT_PID_P 0x20
#define PENDING_CURRENT_LIMIT_PID_I 0x40
typedef struct {
    uint16_t control;
    uint16_t position_setpoint;
    int16_t pid_p;
    int16_t pid_i;
    int16_t pid_d;
    uint16_t current_limit_ma;
    int16_t current_limit_pid_p;
    int16_t current_limit_pid_i;
    uint16_t current_position;
    int16_t temperature_centi;
    uint16_t thermistor;
    int16_t motor_current_ma;
    uint16_t zero_position;
    bool zero_valid;
    uint8_t valid_reads;
    uint8_t pending_writes;
    TickType_t last_success_tick;
} motor_device_state_t;

typedef struct {
    uint16_t reference[POSITION_CAPTURE_CAPACITY];
    uint16_t motor7[POSITION_CAPTURE_CAPACITY];
    uint16_t motor8[POSITION_CAPTURE_CAPACITY];
    size_t sample_count;
    bool started;
    bool capturing;
} position_capture_t;

typedef struct {
    bool cancel_requested;
    uint8_t status;
    uint32_t settle_ms;
    char error[80];
} zeroing_state_t;

typedef struct {
    uint16_t control;
    uint16_t current_limit_ma;
    uint16_t target;
    int16_t pid_p;
    int16_t pid_i;
    int16_t pid_d;
    uint16_t last_position;
    uint16_t stop_position;
    uint16_t stable_position;
    int32_t motion;
    TickType_t stable_since;
    bool participating;
    bool settled;
} zeroing_motor_t;

typedef struct {
    bool running;
    bool workspace_limited;
    bool previous_angles_valid;
    bool direction_saved;
    bool ramping;
    uint8_t ramp_ticks;
    uint16_t saved_left_direction;
    uint16_t saved_right_direction;
    uint16_t ramp_left_start;
    uint16_t ramp_right_start;
    uint16_t ramp_left_target;
    uint16_t ramp_right_target;
    float lift_mm;
    float swing_length_mm;
    float stance_fraction;
    float frequency_hz;
    float stance_reach_mm;
    float phase;
    float target_x_mm;
    float target_y_mm;
    float reached_x_mm;
    float reached_y_mm;
    float left_angle_radians;
    float right_angle_radians;
    int16_t left_relative;
    int16_t right_relative;
    char error[96];
} gait_state_t;

enum {
    ZEROING_IDLE,
    ZEROING_STARTING,
    ZEROING_RUNNING,
    ZEROING_COMPLETE,
    ZEROING_FAILED,
    ZEROING_CANCELLED,
};

static bool zeroing_is_active(uint8_t status)
{
    return status == ZEROING_STARTING || status == ZEROING_RUNNING;
}

static const char *TAG = "webserver";
static httpd_handle_t s_server;
static motor_device_state_t s_devices[MOTOR_DEVICE_COUNT];
static position_capture_t s_position_capture;
static portMUX_TYPE s_device_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_motor_bus_started;
static bool s_web_control = true;
static int16_t s_program_dir = 200;
static zeroing_state_t s_zeroing;
static gait_state_t s_gait = {
    .lift_mm = GAIT_DEFAULT_LIFT_MM,
    .swing_length_mm = GAIT_DEFAULT_SWING_MM,
    .stance_fraction = GAIT_DEFAULT_STANCE_FRACTION,
    .frequency_hz = GAIT_DEFAULT_FREQUENCY_HZ,
    .stance_reach_mm = GAIT_DEFAULT_REACH_MM,
};

extern const uint8_t _binary_index_html_start[];
extern const uint8_t _binary_index_html_end[];

static bool device_online(const motor_device_state_t *device, TickType_t now);

static int32_t encoder_delta(uint16_t from, uint16_t to)
{
    int32_t delta =
        (int32_t)((to + ENCODER_COUNTS_PER_REV - from) %
                  ENCODER_COUNTS_PER_REV);
    if (delta > (ENCODER_COUNTS_PER_REV / 2)) {
        delta -= ENCODER_COUNTS_PER_REV;
    }
    return delta;
}

static uint16_t encoder_wrap(int32_t position)
{
    position %= ENCODER_COUNTS_PER_REV;
    if (position < 0) {
        position += ENCODER_COUNTS_PER_REV;
    }
    return (uint16_t)position;
}

static int16_t relative_position_from_raw(size_t device_index, uint16_t zero,
                                          uint16_t raw_position)
{
    const bool odd_device = ((device_index + 1U) % 2U) != 0U;
    int32_t relative = odd_device
        ? (int32_t)zero - (int32_t)raw_position
        : (int32_t)raw_position - (int32_t)zero;
    relative %= ENCODER_COUNTS_PER_REV;
    if (relative > RELATIVE_POSITION_MAX) {
        relative -= ENCODER_COUNTS_PER_REV;
    }
    return (int16_t)relative;
}

static uint16_t raw_position_from_relative(size_t device_index, uint16_t zero,
                                            int32_t relative_position)
{
    const bool odd_device = ((device_index + 1U) % 2U) != 0U;
    return encoder_wrap((int32_t)zero +
        (odd_device ? -relative_position : relative_position));
}

static void gait_stop_locked(const char *error)
{
    s_gait.running = false;
    s_gait.ramping = false;
    snprintf(s_gait.error, sizeof(s_gait.error), "%s",
             error == NULL ? "" : error);
    for (size_t index = GAIT_LEFT_MOTOR_INDEX;
         index <= GAIT_RIGHT_MOTOR_INDEX; ++index) {
        const uint16_t saved_direction =
            index == GAIT_LEFT_MOTOR_INDEX
                ? s_gait.saved_left_direction
                : s_gait.saved_right_direction;
        s_devices[index].control =
            (s_devices[index].control & (uint16_t)~0x0003U) |
            (s_gait.direction_saved
                ? saved_direction
                : (s_devices[index].control & 0x0002U));
        s_devices[index].pending_writes |= PENDING_ENABLE;
    }
    s_gait.direction_saved = false;
}

static bool gait_ready_locked(TickType_t now)
{
    for (size_t index = GAIT_LEFT_MOTOR_INDEX;
         index <= GAIT_RIGHT_MOTOR_INDEX; ++index) {
        if (!s_devices[index].zero_valid ||
            !device_online(&s_devices[index], now)) {
            return false;
        }
    }
    return s_web_control && !zeroing_is_active(s_zeroing.status);
}

static void gait_project_point(float requested_x, float requested_y,
                               float *reached_x, float *reached_y)
{
    const float half_base = GAIT_BASE_SEPARATION_MM / 2.0f;
    const float minimum_radius =
        GAIT_DISTAL_LENGTH_MM - GAIT_PROXIMAL_LENGTH_MM;
    const float maximum_radius =
        GAIT_DISTAL_LENGTH_MM + GAIT_PROXIMAL_LENGTH_MM;
    float x = requested_x;
    float y = requested_y;

    for (size_t iteration = 0; iteration < 32U; ++iteration) {
        const float pivots[] = {-half_base, half_base};
        for (size_t pivot_index = 0;
             pivot_index < sizeof(pivots) / sizeof(pivots[0]);
             ++pivot_index) {
            const float dx = x - pivots[pivot_index];
            float radius = hypotf(dx, y);
            if (radius < 0.00001f) {
                x = pivots[pivot_index] + 0.00001f;
                radius = 0.00001f;
            }
            const float clamped_radius =
                fmaxf(minimum_radius, fminf(maximum_radius, radius));
            if (clamped_radius != radius) {
                const float dx_current = x - pivots[pivot_index];
                x = pivots[pivot_index] +
                    dx_current * clamped_radius / radius;
                y = y * clamped_radius / radius;
            }
        }
    }
    *reached_x = x;
    *reached_y = y;
}

static float gait_actuator_angle(float pivot_x, float foot_x, float foot_y,
                                 float previous_angle, bool use_previous,
                                 bool left_side)
{
    const float pi = 3.14159265358979323846f;
    const float dx = foot_x - pivot_x;
    const float center_distance = hypotf(dx, foot_y);
    const float along =
        (GAIT_PROXIMAL_LENGTH_MM * GAIT_PROXIMAL_LENGTH_MM -
         GAIT_DISTAL_LENGTH_MM * GAIT_DISTAL_LENGTH_MM +
         center_distance * center_distance) /
        (2.0f * center_distance);
    const float height_squared =
        GAIT_PROXIMAL_LENGTH_MM * GAIT_PROXIMAL_LENGTH_MM -
        along * along;
    if (!isfinite(center_distance) || center_distance < 0.00001f ||
        height_squared < -0.001f) {
        return NAN;
    }

    const float height = sqrtf(fmaxf(0.0f, height_squared));
    const float unit_x = dx / center_distance;
    const float unit_y = foot_y / center_distance;
    float selected_angle = NAN;
    float selected_distance = INFINITY;
    for (int candidate_index = -1; candidate_index <= 1;
         candidate_index += 2) {
        const float elbow_x =
            pivot_x + along * unit_x -
            candidate_index * height * unit_y;
        const float elbow_y =
            along * unit_y + candidate_index * height * unit_x;
        const float outward_x =
            (left_side ? -1.0f : 1.0f) * (elbow_x - pivot_x);
        float angle = atan2f(elbow_y, outward_x);
        if (angle < 0.0f) {
            angle += 2.0f * pi;
        }
        if (angle > pi + 0.0001f) {
            continue;
        }
        const float distance = use_previous
            ? fabsf(angle - previous_angle)
            : angle;
        if (distance < selected_distance) {
            selected_angle = angle;
            selected_distance = distance;
        }
    }
    return selected_angle;
}

static bool device_online(const motor_device_state_t *device, TickType_t now)
{
    return device->last_success_tick != 0 &&
           now - device->last_success_tick <=
               pdMS_TO_TICKS(DEVICE_ONLINE_TIMEOUT_MS);
}

static void set_zeroing_result(uint8_t status, const char *error)
{
    portENTER_CRITICAL(&s_device_lock);
    s_zeroing.cancel_requested = false;
    s_zeroing.status = status;
    snprintf(s_zeroing.error, sizeof(s_zeroing.error), "%s",
             error == NULL ? "" : error);
    portEXIT_CRITICAL(&s_device_lock);
}

static void load_stored_zeros(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("motor_cal", NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Unable to load encoder zeros: %s",
                 esp_err_to_name(err));
        return;
    }

    portENTER_CRITICAL(&s_device_lock);
    for (size_t device = 0; device < MOTOR_DEVICE_COUNT; ++device) {
        uint16_t value = 0;
        char key[4];
        snprintf(key, sizeof(key), "z%u", (unsigned)(device + 1U));
        if (nvs_get_u16(handle, key, &value) == ESP_OK) {
            s_devices[device].zero_position =
                value % ENCODER_COUNTS_PER_REV;
            s_devices[device].zero_valid = true;
        }
    }
    portEXIT_CRITICAL(&s_device_lock);
    nvs_close(handle);
}

static esp_err_t store_zeros(const zeroing_motor_t motors[MOTOR_DEVICE_COUNT])
{
    nvs_handle_t handle;
    uint16_t zeros[MOTOR_DEVICE_COUNT];
    esp_err_t err = nvs_open("motor_cal", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    for (size_t device = 0; device < MOTOR_DEVICE_COUNT; ++device) {
        if (!motors[device].participating) {
            continue;
        }
        const bool even = ((device + 1U) % 2U) == 0U;
        zeros[device] = encoder_wrap(
            (int32_t)motors[device].stop_position +
            (even ? -BUMP_STOP_ZERO_OFFSET : BUMP_STOP_ZERO_OFFSET));
        char key[4];
        snprintf(key, sizeof(key), "z%u", (unsigned)(device + 1U));
        err = nvs_set_u16(handle, key, zeros[device]);
        if (err != ESP_OK) {
            break;
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }

    portENTER_CRITICAL(&s_device_lock);
    for (size_t device = 0; device < MOTOR_DEVICE_COUNT; ++device) {
        if (!motors[device].participating) {
            continue;
        }
        s_devices[device].zero_position = zeros[device];
        s_devices[device].zero_valid = true;
    }
    portEXIT_CRITICAL(&s_device_lock);
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *request)
{
    const size_t page_length =
        (size_t)(_binary_index_html_end - _binary_index_html_start);
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, (const char *)_binary_index_html_start,
                           page_length);
}

static esp_err_t position_capture_handler(httpd_req_t *request)
{
    const size_t capacity = 24000;
    char *response = calloc(1, capacity);
    if (response == NULL) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Out of memory");
    }

    position_capture_t capture;
    portENTER_CRITICAL(&s_device_lock);
    memcpy(&capture, &s_position_capture, sizeof(capture));
    portEXIT_CRITICAL(&s_device_lock);

    int written = snprintf(response, capacity,
                           "{\"started\":%u,\"sample_count\":%u,"
                           "\"sample_index\":%u,\"capturing\":%u,"
                           "\"samples\":[",
                           (unsigned)capture.started,
                           (unsigned)capture.sample_count,
                           (unsigned)capture.sample_count,
                           (unsigned)capture.capturing);
    if (written < 0) {
        free(response);
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Formatting error");
    }
    size_t length = (size_t)written;
    for (size_t i = 0; i < POSITION_CAPTURE_CAPACITY; ++i) {
        written = snprintf(
            response + length, capacity - length,
            "%s{\"command\":%u,\"position7\":%u,\"position8\":%u}",
            i == 0 ? "" : ",", (unsigned)capture.reference[i],
            (unsigned)capture.motor7[i], (unsigned)capture.motor8[i]);
        if (written < 0 || (size_t)written >= capacity - length) {
            free(response);
            return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                       "Response too large");
        }
        length += (size_t)written;
    }
    if (length + 3U >= capacity) {
        free(response);
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Response too large");
    }
    memcpy(response + length, "]}", 3);
    length += 2;

    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(request, response, length);
    free(response);
    return result;
}

static esp_err_t devices_handler(httpd_req_t *request)
{
    char *response = calloc(1, 4096);
    if (response == NULL) {
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Out of memory");
    }

    motor_device_state_t devices[MOTOR_DEVICE_COUNT];
    portENTER_CRITICAL(&s_device_lock);
    memcpy(devices, s_devices, sizeof(devices));
    portEXIT_CRITICAL(&s_device_lock);
    const TickType_t now = xTaskGetTickCount();

    size_t length = 0;
    portENTER_CRITICAL(&s_device_lock);
    bool web_control = s_web_control;
    portEXIT_CRITICAL(&s_device_lock);
    int16_t program_dir = webserver_get_program_dir();
    portENTER_CRITICAL(&s_device_lock);
    uint8_t zero_status = s_zeroing.status;
    bool zero_active = zeroing_is_active(zero_status);
    char zero_error[sizeof(s_zeroing.error)];
    memcpy(zero_error, s_zeroing.error, sizeof(zero_error));
    portEXIT_CRITICAL(&s_device_lock);
    const char *zero_status_text[] = {
        "idle", "starting", "running", "complete", "failed", "cancelled"
    };
    if (zero_status >= sizeof(zero_status_text) / sizeof(zero_status_text[0])) {
        zero_status = ZEROING_FAILED;
    }

    int written = snprintf(response, 4096,
                           "{\"web_control\":%u,\"program_dir\":%d,"
                           "\"zeroing\":{\"active\":%u,\"status\":\"%s\","
                           "\"error\":\"%s\"},"
                           "\"devices\":[",
                           (unsigned)web_control, (int)program_dir,
                           (unsigned)zero_active,
                           zero_status_text[zero_status], zero_error);
    if (written < 0) {
        free(response);
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Formatting error");
    }
    length = (size_t)written;
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        const motor_device_state_t *device = &devices[i];
        const int16_t relative_position =
            device->zero_valid &&
            (device->valid_reads & READ_VALUE_MASK_POSITION) != 0U
                ? relative_position_from_raw(
                    i, device->zero_position, device->current_position)
                : 0;
        written = snprintf(
            response + length, 4096 - length,
            "%s{\"id\":%u,\"control\":%u,\"setpoint\":%u,"
            "\"p_gain\":%d,\"i_gain\":%d,\"d_gain\":%d,"
            "\"current_limit\":%u,"
            "\"current_limit_p_gain\":%d,\"current_limit_i_gain\":%d,"
            "\"position\":%u,\"temperature\":%d,\"thermistor\":%u,"
            "\"current\":%d,\"zero_position\":%u,\"zero_valid\":%u,"
            "\"relative_position\":%d,\"valid\":%u,\"last_ok\":%u}",
            i == 0 ? "" : ",",
            (unsigned)(i + 1U),
            (unsigned)device->control, (unsigned)device->position_setpoint,
            (int)device->pid_p, (int)device->pid_i, (int)device->pid_d,
            (unsigned)device->current_limit_ma,
            (int)device->current_limit_pid_p,
            (int)device->current_limit_pid_i,
            (unsigned)device->current_position, (int)device->temperature_centi,
            (unsigned)device->thermistor, (int)device->motor_current_ma,
            (unsigned)device->zero_position, (unsigned)device->zero_valid,
            (int)relative_position,
            (unsigned)device->valid_reads,
            (unsigned)device_online(device, now));
        if (written < 0 || (size_t)written >= 4096 - length) {
            free(response);
            return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                       "Response too large");
        }
        length += (size_t)written;
    }
    if (length + 3U >= 4096) {
        free(response);
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "Response too large");
    }
    memcpy(response + length, "]}", 3);
    length += 2;

    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    esp_err_t result = httpd_resp_send(request, response, length);
    free(response);
    return result;
}

static bool parse_decimal(const char *text, long minimum, long maximum,
                          long *value)
{
    char *end;
    errno = 0;
    const long parsed = strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' ||
        parsed < minimum || parsed > maximum) {
        return false;
    }
    *value = parsed;
    return true;
}

static bool parse_float(const char *text, float minimum, float maximum,
                        float *value)
{
    char *end;
    errno = 0;
    const float parsed = strtof(text, &end);
    if (errno != 0 || end == text || *end != '\0' ||
        !isfinite(parsed) || parsed < minimum || parsed > maximum) {
        return false;
    }
    *value = parsed;
    return true;
}

static bool parse_gait_parameter(char *body, const char *name,
                                 float minimum, float maximum,
                                 float *value)
{
    char text[16] = {0};
    const esp_err_t result =
        httpd_query_key_value(body, name, text, sizeof(text));
    return result == ESP_ERR_NOT_FOUND ||
           (result == ESP_OK && parse_float(text, minimum, maximum, value));
}

static esp_err_t send_json_error(httpd_req_t *request,
                                 esp_err_t status, const char *message)
{
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_send_err(request, status, message);
}

static esp_err_t receive_form(httpd_req_t *request, char *body, size_t capacity)
{
    if (request->content_len <= 0 ||
        (size_t)request->content_len >= capacity) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST, "Invalid body");
    }

    const int received = httpd_req_recv(
        request, body, request->content_len);
    if (received != request->content_len) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Incomplete body");
    }
    body[received] = '\0';
    return ESP_OK;
}

static esp_err_t write_handler(httpd_req_t *request)
{
    char body[160];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char device_text[8] = {0};
    char register_text[8] = {0};
    char value_text[24] = {0};
    if (httpd_query_key_value(body, "device", device_text,
                              sizeof(device_text)) != ESP_OK ||
        httpd_query_key_value(body, "register", register_text,
                              sizeof(register_text)) != ESP_OK ||
        httpd_query_key_value(body, "value", value_text,
                              sizeof(value_text)) != ESP_OK) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Missing write fields");
    }

    long device;
    long reg;
    long value;
    if (!parse_decimal(device_text, DEV_ADDR_MIN, DEV_ADDR_MAX, &device) ||
        !parse_decimal(register_text, REG_ADDR_MIN, REG_ADDR_MAX, &reg) ||
        !parse_decimal(value_text, INT16_MIN, UINT16_MAX, &value)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid write fields");
    }

    const bool valid_register =
        (reg == MOTOR_REG_ENABLE && value >= 0 && value <= 3) ||
        (reg == MOTOR_REG_POSITION_SETPOINT && value >= 0) ||
        ((reg == MOTOR_REG_PID_P || reg == MOTOR_REG_PID_I ||
          reg == MOTOR_REG_PID_D) &&
         value >= INT16_MIN && value <= INT16_MAX) ||
        ((reg == MOTOR_REG_CURRENT_LIMIT_PID_P ||
          reg == MOTOR_REG_CURRENT_LIMIT_PID_I) &&
         value >= 0 && value <= INT16_MAX) ||
        (reg == MOTOR_REG_CURRENT_LIMIT && value >= 0);
    if (!valid_register) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Register is read-only or value is invalid");
    }

    portENTER_CRITICAL(&s_device_lock);
    if (!s_web_control || zeroing_is_active(s_zeroing.status) ||
        (s_gait.running &&
         (device - 1 == GAIT_LEFT_MOTOR_INDEX ||
          device - 1 == GAIT_RIGHT_MOTOR_INDEX))) {
        portEXIT_CRITICAL(&s_device_lock);
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Motor control is not available");
    }
    motor_device_state_t *state = &s_devices[device - 1];
    switch (reg) {
    case MOTOR_REG_ENABLE:
        state->control = (uint16_t)value;
        state->pending_writes |= PENDING_ENABLE;
        break;
    case MOTOR_REG_POSITION_SETPOINT:
        state->position_setpoint = (uint16_t)value;
        break;
    case MOTOR_REG_PID_P:
        state->pid_p = (int16_t)value;
        state->pending_writes |= PENDING_PID_P;
        break;
    case MOTOR_REG_PID_I:
        state->pid_i = (int16_t)value;
        state->pending_writes |= PENDING_PID_I;
        break;
    case MOTOR_REG_PID_D:
        state->pid_d = (int16_t)value;
        state->pending_writes |= PENDING_PID_D;
        break;
    case MOTOR_REG_CURRENT_LIMIT:
        state->current_limit_ma = (uint16_t)value;
        state->pending_writes |= PENDING_CURRENT_LIMIT;
        break;
    case MOTOR_REG_CURRENT_LIMIT_PID_P:
        state->current_limit_pid_p = (int16_t)value;
        state->pending_writes |= PENDING_CURRENT_LIMIT_PID_P;
        break;
    case MOTOR_REG_CURRENT_LIMIT_PID_I:
        state->current_limit_pid_i = (int16_t)value;
        state->pending_writes |= PENDING_CURRENT_LIMIT_PID_I;
        break;
    default:
        break;
    }
    portEXIT_CRITICAL(&s_device_lock);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"ok\":true}");
}

static esp_err_t relative_position_handler(httpd_req_t *request)
{
    char body[80];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char device_text[8] = {0};
    char position_text[16] = {0};
    if (httpd_query_key_value(body, "device", device_text,
                              sizeof(device_text)) != ESP_OK ||
        httpd_query_key_value(body, "position", position_text,
                              sizeof(position_text)) != ESP_OK) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Missing relative-position fields");
    }

    long device;
    long position;
    if (!parse_decimal(device_text, DEV_ADDR_MIN, DEV_ADDR_MAX, &device) ||
        !parse_decimal(position_text, RELATIVE_POSITION_MIN,
                       RELATIVE_POSITION_MAX, &position)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid relative position");
    }

    portENTER_CRITICAL(&s_device_lock);
    if (!s_web_control || zeroing_is_active(s_zeroing.status) ||
        (s_gait.running &&
         (device - 1 == GAIT_LEFT_MOTOR_INDEX ||
          device - 1 == GAIT_RIGHT_MOTOR_INDEX))) {
        portEXIT_CRITICAL(&s_device_lock);
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Motor control is not available");
    }
    motor_device_state_t *state = &s_devices[device - 1];
    if (!state->zero_valid) {
        portEXIT_CRITICAL(&s_device_lock);
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Motor has no stored zero");
    }
    const uint16_t raw_position = raw_position_from_relative(
        (size_t)(device - 1), state->zero_position, (int32_t)position);
    state->position_setpoint = raw_position;
    portEXIT_CRITICAL(&s_device_lock);

    httpd_resp_set_type(request, "application/json");
    char response[64];
    const int length = snprintf(response, sizeof(response),
                                "{\"ok\":true,\"raw_position\":%u}",
                                (unsigned)raw_position);
    return httpd_resp_send(request, response, (size_t)length);
}

static esp_err_t gait_state_handler(httpd_req_t *request)
{
    gait_state_t gait;
    bool ready;
    portENTER_CRITICAL(&s_device_lock);
    memcpy(&gait, &s_gait, sizeof(gait));
    ready = gait_ready_locked(xTaskGetTickCount());
    portEXIT_CRITICAL(&s_device_lock);

    char response[640];
    const int length = snprintf(
        response, sizeof(response),
        "{\"running\":%u,\"ready\":%u,\"workspace_limited\":%u,"
        "\"ramping\":%u,"
        "\"phase\":%.4f,\"lift_mm\":%.2f,\"swing_length_mm\":%.2f,"
        "\"stance_fraction\":%.4f,\"frequency_hz\":%.2f,"
        "\"stance_reach_mm\":%.2f,\"target_x_mm\":%.2f,"
        "\"target_y_mm\":%.2f,\"reached_x_mm\":%.2f,"
        "\"reached_y_mm\":%.2f,\"left_angle_deg\":%.2f,"
        "\"right_angle_deg\":%.2f,\"left_relative\":%d,"
        "\"right_relative\":%d,\"error\":\"%s\"}",
        (unsigned)gait.running, (unsigned)ready,
        (unsigned)gait.workspace_limited, (unsigned)gait.ramping, gait.phase,
        gait.lift_mm, gait.swing_length_mm, gait.stance_fraction,
        gait.frequency_hz, gait.stance_reach_mm,
        gait.target_x_mm, gait.target_y_mm,
        gait.reached_x_mm, gait.reached_y_mm,
        -gait.left_angle_radians * 180.0f / 3.14159265358979323846f,
        -gait.right_angle_radians * 180.0f / 3.14159265358979323846f,
        (int)gait.left_relative, (int)gait.right_relative, gait.error);
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_send(request, response, (size_t)length);
}

static esp_err_t gait_control_handler(httpd_req_t *request)
{
    char body[160];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char action[8] = {0};
    if (httpd_query_key_value(body, "action", action, sizeof(action)) !=
            ESP_OK ||
        (strcmp(action, "start") != 0 && strcmp(action, "stop") != 0 &&
         strcmp(action, "update") != 0)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid gait action");
    }

    gait_state_t gait;
    portENTER_CRITICAL(&s_device_lock);
    memcpy(&gait, &s_gait, sizeof(gait));
    portEXIT_CRITICAL(&s_device_lock);
    if (!parse_gait_parameter(body, "lift_mm", 0.0f, 60.0f,
                              &gait.lift_mm) ||
        !parse_gait_parameter(body, "swing_length_mm", 0.0f, 150.0f,
                              &gait.swing_length_mm) ||
        !parse_gait_parameter(body, "stance_fraction", 0.10f, 0.85f,
                              &gait.stance_fraction) ||
        !parse_gait_parameter(body, "frequency_hz", 0.10f, 3.0f,
                              &gait.frequency_hz) ||
        !parse_gait_parameter(body, "stance_reach_mm", 150.0f, 210.0f,
                              &gait.stance_reach_mm)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid gait parameters");
    }

    portENTER_CRITICAL(&s_device_lock);
    const bool running = gait.running;
    s_gait.lift_mm = gait.lift_mm;
    s_gait.swing_length_mm = gait.swing_length_mm;
    s_gait.stance_fraction = gait.stance_fraction;
    s_gait.frequency_hz = gait.frequency_hz;
    s_gait.stance_reach_mm = gait.stance_reach_mm;
    if (strcmp(action, "update") == 0) {
        portEXIT_CRITICAL(&s_device_lock);
    } else if (strcmp(action, "stop") == 0) {
        gait_stop_locked(NULL);
        portEXIT_CRITICAL(&s_device_lock);
    } else if (running || gait_ready_locked(xTaskGetTickCount())) {
        if (!running) {
            s_gait.saved_left_direction =
                s_devices[GAIT_LEFT_MOTOR_INDEX].control & 0x0002U;
            s_gait.saved_right_direction =
                s_devices[GAIT_RIGHT_MOTOR_INDEX].control & 0x0002U;
            s_gait.direction_saved = true;
        }
        s_gait.running = true;
        s_gait.phase = 0.0f;
        s_gait.workspace_limited = false;
        s_gait.previous_angles_valid = false;
        s_gait.ramping = true;
        s_gait.ramp_ticks = 0;
        s_gait.ramp_left_start =
            s_devices[GAIT_LEFT_MOTOR_INDEX].current_position;
        s_gait.ramp_right_start =
            s_devices[GAIT_RIGHT_MOTOR_INDEX].current_position;
        s_gait.error[0] = '\0';
        for (size_t index = GAIT_LEFT_MOTOR_INDEX;
             index <= GAIT_RIGHT_MOTOR_INDEX; ++index) {
            const uint16_t saved_direction =
                index == GAIT_LEFT_MOTOR_INDEX
                    ? s_gait.saved_left_direction
                    : s_gait.saved_right_direction;
            s_devices[index].control =
                (s_devices[index].control & (uint16_t)~0x0003U) |
                (saved_direction ^ 0x0002U) | 0x0001U;
            s_devices[index].pending_writes |= PENDING_ENABLE;
        }
        portEXIT_CRITICAL(&s_device_lock);
    } else {
        snprintf(s_gait.error, sizeof(s_gait.error),
                 "Gait requires web control, valid zeros, and motors 7 and 8 online");
        portEXIT_CRITICAL(&s_device_lock);
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Gait motors are not ready");
    }

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"ok\":true}");
}

static esp_err_t mode_handler(httpd_req_t *request)
{
    char body[32];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char mode_text[4] = {0};
    if (httpd_query_key_value(body, "web_control", mode_text,
                              sizeof(mode_text)) != ESP_OK) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Missing web_control");
    }

    long web_control;
    if (!parse_decimal(mode_text, 0, 1, &web_control)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid web_control");
    }

    const bool next_web_control = web_control != 0;

    portENTER_CRITICAL(&s_device_lock);
    const bool mode_changed = s_web_control != next_web_control;
    if (mode_changed) {
        gait_stop_locked(NULL);
    }
    portEXIT_CRITICAL(&s_device_lock);

    if (mode_changed) {
        portENTER_CRITICAL(&s_device_lock);
        if (zeroing_is_active(s_zeroing.status)) {
            portEXIT_CRITICAL(&s_device_lock);
            return send_json_error(request, HTTPD_400_BAD_REQUEST,
                                   "Encoder zeroing is active");
        }
        portEXIT_CRITICAL(&s_device_lock);

        if (!rs485_write(DEV_ADDR_BROADCAST, MOTOR_REG_ENABLE,
                         RS485_WIDTH_16, 0)) {
            return send_json_error(
                request, HTTPD_500_INTERNAL_SERVER_ERROR,
                "Failed to disable both motors for mode change");
        }

        portENTER_CRITICAL(&s_device_lock);
        for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
            s_devices[i].control = 0;
            s_devices[i].pending_writes = 0;
        }
        s_web_control = next_web_control;
        portEXIT_CRITICAL(&s_device_lock);
    }

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, web_control
                                      ? "{\"web_control\":true}"
                                      : "{\"web_control\":false}");
}

static esp_err_t program_dir_handler(httpd_req_t *request)
{
    char body[24];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char dir_text[12] = {0};
    if (httpd_query_key_value(body, "dir", dir_text, sizeof(dir_text)) !=
        ESP_OK) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Missing dir");
    }

    long dir;
    if (!parse_decimal(dir_text, -INT16_MAX, INT16_MAX, &dir)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Invalid dir");
    }

    portENTER_CRITICAL(&s_device_lock);
    s_program_dir = (int16_t)dir;
    portEXIT_CRITICAL(&s_device_lock);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"ok\":true}");
}

static esp_err_t zero_handler(httpd_req_t *request)
{
    char body[48];
    esp_err_t err = receive_form(request, body, sizeof(body));
    if (err != ESP_OK) {
        return err;
    }

    char settle_text[12] = {0};
    if (httpd_query_key_value(body, "settle_ms", settle_text,
                              sizeof(settle_text)) != ESP_OK) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Missing settle_ms");
    }

    long settle_ms;
    if (!parse_decimal(settle_text, 500, 10000, &settle_ms)) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "settle_ms must be 500 to 10000");
    }

    portENTER_CRITICAL(&s_device_lock);
    if (!s_web_control || zeroing_is_active(s_zeroing.status) ||
        s_gait.running) {
        portEXIT_CRITICAL(&s_device_lock);
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Zeroing requires idle web control with gait stopped");
    }
    s_zeroing.cancel_requested = false;
    s_zeroing.status = ZEROING_STARTING;
    s_zeroing.settle_ms = (uint32_t)settle_ms;
    s_zeroing.error[0] = '\0';
    portEXIT_CRITICAL(&s_device_lock);

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"ok\":true}");
}

static esp_err_t zero_stop_handler(httpd_req_t *request)
{
    portENTER_CRITICAL(&s_device_lock);
    const bool zero_active = zeroing_is_active(s_zeroing.status);
    if (zero_active) {
        s_zeroing.cancel_requested = true;
    }
    portEXIT_CRITICAL(&s_device_lock);

    if (!zero_active) {
        return send_json_error(request, HTTPD_400_BAD_REQUEST,
                               "Encoder zeroing is not active");
    }

    httpd_resp_set_type(request, "application/json");
    return httpd_resp_sendstr(request, "{\"ok\":true}");
}

static esp_err_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    const httpd_uri_t handlers[] = {
        { .uri = "/", .method = HTTP_GET, .handler = index_handler },
        { .uri = "/api/devices", .method = HTTP_GET,
          .handler = devices_handler },
        { .uri = "/api/position-capture", .method = HTTP_GET,
          .handler = position_capture_handler },
        { .uri = "/api/write", .method = HTTP_POST,
          .handler = write_handler },
        { .uri = "/api/relative-position", .method = HTTP_POST,
          .handler = relative_position_handler },
        { .uri = "/api/gait", .method = HTTP_GET,
          .handler = gait_state_handler },
        { .uri = "/api/gait-control", .method = HTTP_POST,
          .handler = gait_control_handler },
        { .uri = "/api/mode", .method = HTTP_POST,
          .handler = mode_handler },
        { .uri = "/api/program-dir", .method = HTTP_POST,
          .handler = program_dir_handler },
        { .uri = "/api/zero", .method = HTTP_POST,
          .handler = zero_handler },
        { .uri = "/api/zero-stop", .method = HTTP_POST,
          .handler = zero_stop_handler },
    };
    config.max_uri_handlers = sizeof(handlers) / sizeof(handlers[0]);

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        return err;
    }
    for (size_t i = 0; i < config.max_uri_handlers; ++i) {
        err = httpd_register_uri_handler(s_server, &handlers[i]);
        if (err != ESP_OK) {
            break;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "URI handler registration failed: %s",
                 esp_err_to_name(err));
        httpd_stop(s_server);
        s_server = NULL;
    }
    return err;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT &&
        (event_id == WIFI_EVENT_STA_START || event_id == WIFI_EVENT_STA_DISCONNECTED)) {
        if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            const wifi_event_sta_disconnected_t *event = event_data;
            ESP_LOGW(TAG, "Wi-Fi disconnected (reason %u); reconnecting",
                     event->reason);
        }
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Wi-Fi connection attempt failed: %s",
                     esp_err_to_name(err));
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = event_data;
        if (s_server == NULL) {
            esp_err_t err = start_webserver();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to start HTTP server: %s",
                         esp_err_to_name(err));
                return;
            }
        }
        ESP_LOGI(TAG, "Open http://" IPSTR "/", IP2STR(&event->ip_info.ip));
    }
}

static bool zeroing_disable_and_restore(
    const zeroing_motor_t motors[MOTOR_DEVICE_COUNT])
{
    bool success = rs485_write(DEV_ADDR_BROADCAST, MOTOR_REG_ENABLE,
                               RS485_WIDTH_16, 0);
    if (!success) {
        for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
            (void)rs485_write((uint8_t)(i + 1U), MOTOR_REG_ENABLE,
                              RS485_WIDTH_16, 0);
        }
    }

    portENTER_CRITICAL(&s_device_lock);
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        if (!motors[i].participating) {
            continue;
        }
        s_devices[i].control = motors[i].control & 0x0002U;
        s_devices[i].pending_writes = 0;
        s_devices[i].current_limit_ma = motors[i].current_limit_ma;
        s_devices[i].pid_p = motors[i].pid_p;
        s_devices[i].pid_i = motors[i].pid_i;
        s_devices[i].pid_d = motors[i].pid_d;
    }
    portEXIT_CRITICAL(&s_device_lock);

    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        if (!motors[i].participating) {
            continue;
        }
        if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_CURRENT_LIMIT,
                         RS485_WIDTH_16,
                         motors[i].current_limit_ma)) {
            success = false;
        }
        if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_PID_I,
                         RS485_WIDTH_16, (uint16_t)motors[i].pid_i)) {
            success = false;
        }
        if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_PID_P,
                         RS485_WIDTH_16, (uint16_t)motors[i].pid_p)) {
            success = false;
        }
        if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_PID_D,
                         RS485_WIDTH_16, (uint16_t)motors[i].pid_d)) {
            success = false;
        }
        if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_ENABLE,
                         RS485_WIDTH_16,
                         motors[i].control & 0x0002U)) {
            success = false;
        }
    }
    return success;
}

static bool zeroing_start(zeroing_motor_t motors[MOTOR_DEVICE_COUNT])
{
    motor_device_state_t devices[MOTOR_DEVICE_COUNT];
    portENTER_CRITICAL(&s_device_lock);
    memcpy(devices, s_devices, sizeof(devices));
    portEXIT_CRITICAL(&s_device_lock);

    bool any_participating = false;
    const TickType_t now = xTaskGetTickCount();
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        motors[i].control = devices[i].control;
        motors[i].current_limit_ma = devices[i].current_limit_ma;
        motors[i].pid_p = devices[i].pid_p;
        motors[i].pid_i = devices[i].pid_i;
        motors[i].pid_d = devices[i].pid_d;
        motors[i].participating =
            (devices[i].valid_reads & READ_VALUE_MASK_POSITION) != 0U &&
            device_online(&devices[i], now);
        any_participating |= motors[i].participating;
        motors[i].target = devices[i].current_position;
        motors[i].last_position = devices[i].current_position;
        motors[i].stable_position = devices[i].current_position;
        motors[i].motion = 0;
        motors[i].stop_position = devices[i].current_position;
        motors[i].stable_since = now;
        motors[i].settled = false;
    }
    if (!any_participating) {
        return false;
    }

    if (!rs485_write(DEV_ADDR_BROADCAST, MOTOR_REG_ENABLE,
                     RS485_WIDTH_16, 0)) {
        return false;
    }
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        if (!motors[i].participating) {
            continue;
        }
        const uint8_t address = (uint8_t)(i + 1U);
        if (!rs485_write(address, MOTOR_REG_CURRENT_LIMIT, RS485_WIDTH_16,
                         ZEROING_CURRENT_LIMIT_MA) ||
            !rs485_write(address, MOTOR_REG_POSITION_SETPOINT,
                         RS485_WIDTH_16,
                         motors[i].target) ||
            !rs485_write(address, MOTOR_REG_PID_P, RS485_WIDTH_16,
                         ZEROING_PID_P) ||
            !rs485_write(address, MOTOR_REG_PID_I, RS485_WIDTH_16, 0) ||
            !rs485_write(address, MOTOR_REG_PID_D, RS485_WIDTH_16, 0) ||
            !rs485_write(address, MOTOR_REG_ENABLE,
                         RS485_WIDTH_16, 0x0003U)) {
            return false;
        }
    }

    portENTER_CRITICAL(&s_device_lock);
    s_zeroing.status = ZEROING_RUNNING;
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        if (!motors[i].participating) {
            continue;
        }
        s_devices[i].control = 0x0003U;
        s_devices[i].current_limit_ma = ZEROING_CURRENT_LIMIT_MA;
        s_devices[i].pid_p = ZEROING_PID_P;
        s_devices[i].pid_i = 0;
        s_devices[i].pid_d = 0;
        s_devices[i].position_setpoint = motors[i].target;
        s_devices[i].pending_writes = 0;
    }
    portEXIT_CRITICAL(&s_device_lock);
    return true;
}

static bool zeroing_step(zeroing_motor_t motors[MOTOR_DEVICE_COUNT],
                         uint32_t settle_ms)
{
    motor_device_state_t devices[MOTOR_DEVICE_COUNT];
    bool all_settled = true;
    portENTER_CRITICAL(&s_device_lock);
    memcpy(devices, s_devices, sizeof(devices));
    portEXIT_CRITICAL(&s_device_lock);
    TickType_t now = xTaskGetTickCount();

    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        if (!motors[i].participating || motors[i].settled) {
            continue;
        }

        int32_t delta = encoder_delta(motors[i].last_position,
                                      devices[i].current_position);
        motors[i].motion += delta;
        motors[i].last_position = devices[i].current_position;
        const bool odd_device = ((i + 1U) % 2U) != 0U;
        if ((odd_device &&
             motors[i].last_position < motors[i].stop_position) ||
            (!odd_device &&
             motors[i].last_position > motors[i].stop_position)) {
            motors[i].stop_position = motors[i].last_position;
        }
        if (encoder_delta(motors[i].stable_position,
                          motors[i].last_position) >
                ZEROING_STABLE_TOLERANCE ||
            encoder_delta(motors[i].stable_position,
                          motors[i].last_position) <
                -ZEROING_STABLE_TOLERANCE) {
            motors[i].stable_position = motors[i].last_position;
            motors[i].stable_since = now;
        }

        const int32_t desired_sign =
            ((i + 1U) % 2U) == 0U ? -1 : 1;
        const int32_t current_ma = devices[i].motor_current_ma < 0
            ? -(int32_t)devices[i].motor_current_ma
            : (int32_t)devices[i].motor_current_ma;
        const int32_t absolute_motion =
            motors[i].motion < 0 ? -motors[i].motion : motors[i].motion;
        const bool reached_by_motion =
            absolute_motion >= ZEROING_MINIMUM_MOVEMENT;
        const bool reached_by_current =
            current_ma >= 100;
        if ((reached_by_motion || reached_by_current) &&
            now - motors[i].stable_since >= pdMS_TO_TICKS(settle_ms)) {
            motors[i].settled = true;
            if (!rs485_write((uint8_t)(i + 1U), MOTOR_REG_ENABLE,
                             RS485_WIDTH_16,
                             motors[i].control & 0x0002U)) {
                return false;
            }
            portENTER_CRITICAL(&s_device_lock);
            s_devices[i].control = motors[i].control & 0x0002U;
            portEXIT_CRITICAL(&s_device_lock);
            continue;
        }

        all_settled = false;
        motors[i].target = encoder_wrap(
            (int32_t)motors[i].last_position +
            desired_sign * ZEROING_STEP_COUNTS);
        if (!rs485_write((uint8_t)(i + 1U),
                         MOTOR_REG_POSITION_SETPOINT,
                         RS485_WIDTH_16, motors[i].target)) {
            return false;
        }
    }

    if (all_settled) {
        return true;
    }
    return false;
}

static void gait_step(void)
{
    gait_state_t gait;
    portENTER_CRITICAL(&s_device_lock);
    if (!s_gait.running) {
        portEXIT_CRITICAL(&s_device_lock);
        return;
    }
    if (!gait_ready_locked(xTaskGetTickCount())) {
        gait_stop_locked("Gait stopped because its motors are no longer ready");
        portEXIT_CRITICAL(&s_device_lock);
        return;
    }
    memcpy(&gait, &s_gait, sizeof(gait));
    portEXIT_CRITICAL(&s_device_lock);

    const float pi = 3.14159265358979323846f;
    if (!gait.ramping) {
        gait.phase = fmodf(
            gait.phase + gait.frequency_hz * SETPOINT_INTERVAL_MS / 1000.0f,
            1.0f);
    }
    float segment_phase;
    if (gait.phase < gait.stance_fraction) {
        segment_phase = gait.phase / gait.stance_fraction;
        gait.target_x_mm =
            gait.swing_length_mm / 2.0f * cosf(pi * segment_phase);
        gait.target_y_mm = gait.stance_reach_mm;
    } else {
        segment_phase =
            (gait.phase - gait.stance_fraction) /
            (1.0f - gait.stance_fraction);
        gait.target_x_mm =
            -gait.swing_length_mm / 2.0f * cosf(pi * segment_phase);
        gait.target_y_mm =
            gait.stance_reach_mm -
            gait.lift_mm * sinf(pi * segment_phase);
    }

    gait_project_point(gait.target_x_mm, gait.target_y_mm,
                       &gait.reached_x_mm, &gait.reached_y_mm);
    gait.workspace_limited =
        hypotf(gait.reached_x_mm - gait.target_x_mm,
               gait.reached_y_mm - gait.target_y_mm) > 0.01f;
    const float left_angle = gait_actuator_angle(
        -GAIT_BASE_SEPARATION_MM / 2.0f,
        gait.reached_x_mm, gait.reached_y_mm,
        gait.left_angle_radians, gait.previous_angles_valid, true);
    const float right_angle = gait_actuator_angle(
        GAIT_BASE_SEPARATION_MM / 2.0f,
        gait.reached_x_mm, gait.reached_y_mm,
        gait.right_angle_radians, gait.previous_angles_valid, false);
    if (!isfinite(left_angle) || !isfinite(right_angle)) {
        portENTER_CRITICAL(&s_device_lock);
        if (s_gait.running) {
            gait_stop_locked("Gait target has no inverse-kinematics solution");
        }
        portEXIT_CRITICAL(&s_device_lock);
        return;
    }

    const int32_t left_relative = -(int32_t)lroundf(
        left_angle * ENCODER_COUNTS_PER_REV / (2.0f * pi));
    const int32_t right_relative = -(int32_t)lroundf(
        right_angle * ENCODER_COUNTS_PER_REV / (2.0f * pi));
    if (left_relative < RELATIVE_POSITION_MIN ||
        left_relative > RELATIVE_POSITION_MAX ||
        right_relative < RELATIVE_POSITION_MIN ||
        right_relative > RELATIVE_POSITION_MAX) {
        portENTER_CRITICAL(&s_device_lock);
        if (s_gait.running) {
            gait_stop_locked(
                "Gait target exceeds the calibrated motor angle range");
        }
        portEXIT_CRITICAL(&s_device_lock);
        return;
    }

    portENTER_CRITICAL(&s_device_lock);
    if (!s_gait.running) {
        portEXIT_CRITICAL(&s_device_lock);
        return;
    }
    s_gait.phase = gait.phase;
    s_gait.workspace_limited = gait.workspace_limited;
    s_gait.target_x_mm = gait.target_x_mm;
    s_gait.target_y_mm = gait.target_y_mm;
    s_gait.reached_x_mm = gait.reached_x_mm;
    s_gait.reached_y_mm = gait.reached_y_mm;
    s_gait.left_angle_radians = left_angle;
    s_gait.right_angle_radians = right_angle;
    s_gait.left_relative = (int16_t)left_relative;
    s_gait.right_relative = (int16_t)right_relative;
    s_gait.previous_angles_valid = true;
    const uint16_t left_target =
        raw_position_from_relative(
            GAIT_LEFT_MOTOR_INDEX,
            s_devices[GAIT_LEFT_MOTOR_INDEX].zero_position, left_relative);
    const uint16_t right_target =
        raw_position_from_relative(
            GAIT_RIGHT_MOTOR_INDEX,
            s_devices[GAIT_RIGHT_MOTOR_INDEX].zero_position, right_relative);
    if (s_gait.ramping) {
        const uint8_t completed_ticks =
            s_gait.ramp_ticks + 1U;
        s_gait.ramp_left_target = left_target;
        s_gait.ramp_right_target = right_target;
        s_devices[GAIT_LEFT_MOTOR_INDEX].position_setpoint =
            encoder_wrap(
                (int32_t)s_gait.ramp_left_start +
                encoder_delta(s_gait.ramp_left_start,
                              s_gait.ramp_left_target) *
                    completed_ticks / GAIT_START_RAMP_TICKS);
        s_devices[GAIT_RIGHT_MOTOR_INDEX].position_setpoint =
            encoder_wrap(
                (int32_t)s_gait.ramp_right_start +
                encoder_delta(s_gait.ramp_right_start,
                              s_gait.ramp_right_target) *
                    completed_ticks / GAIT_START_RAMP_TICKS);
        s_gait.ramp_ticks = completed_ticks;
        if (completed_ticks >= GAIT_START_RAMP_TICKS) {
            s_gait.ramping = false;
        }
    } else {
        s_devices[GAIT_LEFT_MOTOR_INDEX].position_setpoint = left_target;
        s_devices[GAIT_RIGHT_MOTOR_INDEX].position_setpoint = right_target;
    }
    portEXIT_CRITICAL(&s_device_lock);
}

static void setpoint_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    zeroing_motor_t zeroing_motors[MOTOR_DEVICE_COUNT] = {0};
    TickType_t zeroing_started_at = 0;
    bool zeroing_initialized = false;
    for (;;) {
        bool zero_requested = false;
        bool zero_active = false;
        bool zero_cancel_requested = false;
        uint32_t settle_ms = 2000;
        portENTER_CRITICAL(&s_device_lock);
        zero_requested = s_zeroing.status == ZEROING_STARTING;
        zero_active = zeroing_is_active(s_zeroing.status);
        zero_cancel_requested = s_zeroing.cancel_requested;
        settle_ms = s_zeroing.settle_ms;
        portEXIT_CRITICAL(&s_device_lock);

        if (zero_requested) {
            zeroing_started_at = xTaskGetTickCount();
            zeroing_initialized = zeroing_start(zeroing_motors);
            if (!zeroing_initialized) {
                (void)zeroing_disable_and_restore(zeroing_motors);
                set_zeroing_result(ZEROING_FAILED,
                                   "Failed to start motor movement");
            }
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
            continue;
        }
        if (zero_active) {
            if (zero_cancel_requested) {
                const bool restored =
                    zeroing_disable_and_restore(zeroing_motors);
                set_zeroing_result(
                    restored ? ZEROING_CANCELLED : ZEROING_FAILED,
                    restored ? "Stopped by user"
                              : "Stop failed; verify motor state");
                zeroing_initialized = false;
                vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
                continue;
            }
            if (!zeroing_initialized) {
                vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
                continue;
            }
            const bool complete =
                zeroing_step(zeroing_motors, settle_ms);
            if (complete) {
                bool restored =
                    zeroing_disable_and_restore(zeroing_motors);
                esp_err_t nvs_result =
                    restored ? store_zeros(zeroing_motors) : ESP_FAIL;
                set_zeroing_result(
                    nvs_result == ESP_OK ? ZEROING_COMPLETE : ZEROING_FAILED,
                    nvs_result == ESP_OK
                        ? NULL
                        : "Could not safely store encoder zeros");
                zeroing_initialized = false;
            } else if (xTaskGetTickCount() - zeroing_started_at >=
                       pdMS_TO_TICKS(ZEROING_TIMEOUT_MS)) {
                const bool restored =
                    zeroing_disable_and_restore(zeroing_motors);
                set_zeroing_result(
                    ZEROING_FAILED,
                    restored
                        ? "One or more motors did not reach a hard stop"
                        : "Hard stop timed out and motor cleanup failed");
                zeroing_initialized = false;
            }
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
            continue;
        }

        portENTER_CRITICAL(&s_device_lock);
        const bool gait_running = s_gait.running;
        portEXIT_CRITICAL(&s_device_lock);
        if (gait_running) {
            gait_step();
        }

        motor_device_state_t devices[MOTOR_DEVICE_COUNT];

        portENTER_CRITICAL(&s_device_lock);
        bool web_control = s_web_control;
        const TickType_t now = xTaskGetTickCount();
        memcpy(devices, s_devices, sizeof(devices));
        for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
            if (device_online(&devices[i], now)) {
                s_devices[i].pending_writes = 0;
            }
        }
        portEXIT_CRITICAL(&s_device_lock);

        if (!web_control) {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
            continue;
        }

        for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
            const motor_device_state_t *device = &devices[i];
            if (!device_online(device, now)) {
                continue;
            }

            const struct {
                uint8_t mask;
                uint8_t reg;
                uint64_t value;
            } writes[] = {
                {PENDING_ENABLE, MOTOR_REG_ENABLE, device->control},
                {PENDING_PID_P, MOTOR_REG_PID_P,
                 (uint16_t)device->pid_p},
                {PENDING_PID_I, MOTOR_REG_PID_I,
                 (uint16_t)device->pid_i},
                {PENDING_PID_D, MOTOR_REG_PID_D,
                 (uint16_t)device->pid_d},
                {PENDING_CURRENT_LIMIT, MOTOR_REG_CURRENT_LIMIT,
                 device->current_limit_ma},
                {PENDING_CURRENT_LIMIT_PID_P,
                 MOTOR_REG_CURRENT_LIMIT_PID_P,
                 (uint16_t)device->current_limit_pid_p},
                {PENDING_CURRENT_LIMIT_PID_I,
                 MOTOR_REG_CURRENT_LIMIT_PID_I,
                 (uint16_t)device->current_limit_pid_i},
            };
            uint8_t failed_writes = 0;
            for (size_t write_index = 0;
                 write_index < sizeof(writes) / sizeof(writes[0]);
                 ++write_index) {
                if ((device->pending_writes &
                     writes[write_index].mask) != 0 &&
                    !rs485_write((uint8_t)(i + 1U), writes[write_index].reg,
                                 RS485_WIDTH_16, writes[write_index].value)) {
                    failed_writes |= writes[write_index].mask;
                }
            }
            if (failed_writes != 0) {
                portENTER_CRITICAL(&s_device_lock);
                s_devices[i].pending_writes |= failed_writes;
                portEXIT_CRITICAL(&s_device_lock);
            }

            (void)rs485_write((uint8_t)(i + 1U),
                              MOTOR_REG_POSITION_SETPOINT,
                              RS485_WIDTH_16, device->position_setpoint);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SETPOINT_INTERVAL_MS));
    }
}

static bool poll_device(size_t device)
{
    uint64_t values = 0;
    if (!rs485_read((uint8_t)(device + 1U), MOTOR_REG_CURRENT_POSITION,
                    RS485_WIDTH_64, &values)) {
        return false;
    }

    portENTER_CRITICAL(&s_device_lock);
    motor_device_state_t *state = &s_devices[device];
    state->current_position = (uint16_t)(values >> 48);
    state->temperature_centi = (int16_t)(values >> 32);
    state->thermistor = (uint16_t)(values >> 16);
    state->motor_current_ma = (int16_t)values;
    state->valid_reads |= READ_VALUE_MASK_POSITION |
                          READ_VALUE_MASK_TEMPERATURE |
                          READ_VALUE_MASK_THERMISTOR |
                          READ_VALUE_MASK_CURRENT;
    state->last_success_tick = xTaskGetTickCount();
    portEXIT_CRITICAL(&s_device_lock);
    return true;
}

static void poll_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    TickType_t last_offline_probe = 0;
    size_t offline_probe_index = 0;
    bool discovery_complete = false;

    for (;;) {
        bool discovered[MOTOR_DEVICE_COUNT] = {0};
        if (discovery_complete) {
            portENTER_CRITICAL(&s_device_lock);
            const TickType_t now = xTaskGetTickCount();
            for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
                discovered[i] = device_online(&s_devices[i], now);
            }
            portEXIT_CRITICAL(&s_device_lock);
        }

        for (size_t device = 0; device < MOTOR_DEVICE_COUNT; ++device) {
            if (discovery_complete && !discovered[device]) {
                continue;
            }
            (void)poll_device(device);
        }
        discovery_complete = true;

        const TickType_t now = xTaskGetTickCount();
        if (now - last_offline_probe >=
                pdMS_TO_TICKS(OFFLINE_PROBE_INTERVAL_MS)) {
            for (size_t attempts = 0; attempts < MOTOR_DEVICE_COUNT;
                 ++attempts) {
                const size_t device = offline_probe_index;
                offline_probe_index =
                    (offline_probe_index + 1U) % MOTOR_DEVICE_COUNT;
                portENTER_CRITICAL(&s_device_lock);
                const bool online = device_online(&s_devices[device], now);
                portEXIT_CRITICAL(&s_device_lock);
                if (online) {
                    continue;
                }

                (void)poll_device(device);
                break;
            }
            last_offline_probe = now;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_INTERVAL_MS));
    }
}

esp_err_t webserver_start_motor_bus(void)
{
    TaskHandle_t poll_handle = NULL;

    if (s_motor_bus_started) {
        return ESP_OK;
    }

    portENTER_CRITICAL(&s_device_lock);
    for (size_t i = 0; i < MOTOR_DEVICE_COUNT; ++i) {
        s_devices[i].control = 0x0002U;
        s_devices[i].pid_p = 300;
        s_devices[i].pid_i = 20;
        s_devices[i].pid_d = 100;
        s_devices[i].current_limit_ma = DEFAULT_CURRENT_LIMIT_MA;
        s_devices[i].current_limit_pid_p = DEFAULT_CURRENT_LIMIT_PID_P;
        s_devices[i].current_limit_pid_i = DEFAULT_CURRENT_LIMIT_PID_I;
    }
    portEXIT_CRITICAL(&s_device_lock);

    if (xTaskCreate(poll_task, "motor_poll",
                    MOTOR_BUS_TASK_STACK, NULL, 3, &poll_handle) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start motor bus tasks");
        return ESP_FAIL;
    }
    if (xTaskCreate(setpoint_task, "motor_setpoint",
                    MOTOR_BUS_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        vTaskDelete(poll_handle);
        ESP_LOGE(TAG, "Failed to start motor bus tasks");
        return ESP_FAIL;
    }
    s_motor_bus_started = true;
    return ESP_OK;
}

bool webserver_get_web_control(void)
{
    portENTER_CRITICAL(&s_device_lock);
    bool web_control = s_web_control;
    portEXIT_CRITICAL(&s_device_lock);
    return web_control;
}

int16_t webserver_get_program_dir(void)
{
    portENTER_CRITICAL(&s_device_lock);
    int16_t program_dir = s_program_dir;
    portEXIT_CRITICAL(&s_device_lock);
    return program_dir;
}

void webserver_start_position_capture(void)
{
    portENTER_CRITICAL(&s_device_lock);
    s_position_capture.sample_count = 0;
    s_position_capture.started = true;
    s_position_capture.capturing = true;
    portEXIT_CRITICAL(&s_device_lock);
}

void webserver_add_position_capture(uint16_t reference, uint16_t motor7,
                                    uint16_t motor8)
{
    portENTER_CRITICAL(&s_device_lock);
    if (s_position_capture.sample_count < POSITION_CAPTURE_CAPACITY) {
        const size_t index = s_position_capture.sample_count++;
        s_position_capture.reference[index] = reference;
        s_position_capture.motor7[index] = motor7;
        s_position_capture.motor8[index] = motor8;
    }
    s_position_capture.capturing =
        s_position_capture.sample_count < POSITION_CAPTURE_CAPACITY;
    portEXIT_CRITICAL(&s_device_lock);
}

esp_err_t webserver_init(void)
{
    const char *ssid = CONFIG_WEBSERVER_WIFI_SSID;
    const char *password = CONFIG_WEBSERVER_WIFI_PASSWORD;
    wifi_config_t wifi_config = {0};
    size_t ssid_length = strlen(ssid);
    size_t password_length = strlen(password);

    if (ssid_length == 0 || ssid_length > sizeof(wifi_config.sta.ssid) ||
        password_length > sizeof(wifi_config.sta.password)) {
        ESP_LOGE(TAG, "Configure a valid Wi-Fi SSID and password in menuconfig");
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(wifi_config.sta.ssid, ssid, ssid_length);
    memcpy(wifi_config.sta.password, password, password_length);
    wifi_config.sta.threshold.authmode =
        password_length ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    ESP_RETURN_ON_ERROR(nvs_flash_init(), TAG, "NVS initialization failed");
    load_stored_zeros();
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "Network initialization failed");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG,
                         "Event loop creation failed");
    if (esp_netif_create_default_wifi_sta() == NULL) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi station interface");
        return ESP_ERR_NO_MEM;
    }

    wifi_init_config_t wifi_init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wifi_init_config), TAG,
                         "Wi-Fi initialization failed");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT,
                                                   ESP_EVENT_ANY_ID,
                                                   wifi_event_handler, NULL),
                        TAG, "Wi-Fi event registration failed");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT,
                                                   IP_EVENT_STA_GOT_IP,
                                                   wifi_event_handler, NULL),
                        TAG, "IP event registration failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG,
                         "Wi-Fi storage setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG,
                         "Wi-Fi station mode setup failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wifi_config), TAG,
                         "Wi-Fi configuration failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "Wi-Fi start failed");
    return ESP_OK;
}
