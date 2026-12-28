#include "r2_dashboard.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "wifi_manager.h"

#define DASHBOARD_JSON_CAPACITY 6144U
#define DASHBOARD_SENDER_TASK_STACK 6144U
#define DASHBOARD_SENDER_TASK_PRIORITY 1U
#define DASHBOARD_HEARTBEAT_MS 1000U
#define DASHBOARD_MAX_CLIENTS 7U

static const char *TAG = "r2_dashboard";
typedef struct {
    size_t length;
    char content[DASHBOARD_JSON_CAPACITY];
} dashboard_payload_t;

static QueueHandle_t s_publish_queue;
static TaskHandle_t s_sender_task;
static httpd_handle_t s_http_server;
static bool s_started;
static bool s_wifi_connected;
static char s_ip_address[16];
static portMUX_TYPE s_network_mux = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t s_payload_available_storage;
static SemaphoreHandle_t s_payload_available;
static dashboard_payload_t s_payload;

extern const uint8_t dashboard_html_start[] asm("_binary_dashboard_html_start");
extern const uint8_t dashboard_html_end[] asm("_binary_dashboard_html_end");

static httpd_handle_t get_http_server(void)
{
    portENTER_CRITICAL(&s_network_mux);
    httpd_handle_t server = s_http_server;
    portEXIT_CRITICAL(&s_network_mux);
    return server;
}

void r2_dashboard_set_network_state(bool connected, const char *ip_address)
{
    size_t ip_length = connected && ip_address != NULL ?
                       strnlen(ip_address, sizeof(s_ip_address) - 1U) : 0U;
    portENTER_CRITICAL(&s_network_mux);
    s_wifi_connected = connected;
    memset(s_ip_address, 0, sizeof(s_ip_address));
    if (ip_length > 0U) {
        memcpy(s_ip_address, ip_address, ip_length);
    }
    portEXIT_CRITICAL(&s_network_mux);
}

static const char *status_name(r2_dashboard_status_t status)
{
    switch (status) {
    case R2_DASHBOARD_STATUS_SLEEP:
        return "R2 in sleep mode";
    case R2_DASHBOARD_STATUS_AWAKE:
        return "R2 is awake";
    case R2_DASHBOARD_STATUS_HAPPY:
        return "R2 is happy";
    case R2_DASHBOARD_STATUS_SAD:
        return "R2 is sad";
    case R2_DASHBOARD_STATUS_ANGRY:
        return "R2 is angry";
    case R2_DASHBOARD_STATUS_SURPRISED:
        return "R2 is surprised";
    case R2_DASHBOARD_STATUS_DIZZY:
        return "R2 is dizzy";
    case R2_DASHBOARD_STATUS_MOTION:
        return "R2 in motion mode";
    default:
        return "R2 status unavailable";
    }
}

static const char *zone_state_name(uint8_t state)
{
    switch (state) {
    case 0U:
        return "free";
    case 1U:
        return "occupied";
    case 2U:
        return "invalid";
    default:
        return "invalid";
    }
}

static bool append_format(size_t *used, const char *format, ...)
{
    if (*used >= sizeof(s_payload.content)) {
        return false;
    }

    va_list arguments;
    va_start(arguments, format);
    int written = vsnprintf(s_payload.content + *used,
                            sizeof(s_payload.content) - *used,
                            format,
                            arguments);
    va_end(arguments);
    if (written < 0 ||
        (size_t)written >= sizeof(s_payload.content) - *used) {
        return false;
    }
    *used += (size_t)written;
    return true;
}

static bool serialize_snapshot(const r2_dashboard_data_t *data,
                               bool include_sensor_data,
                               size_t *payload_length)
{
    bool connected;
    char ip_address[sizeof(s_ip_address)];
    portENTER_CRITICAL(&s_network_mux);
    connected = s_wifi_connected;
    memcpy(ip_address, s_ip_address, sizeof(ip_address));
    portEXIT_CRITICAL(&s_network_mux);
    ip_address[sizeof(ip_address) - 1U] = '\0';

    size_t used = 0U;
    if (!append_format(&used,
                       "{\"type\":\"telemetry\",\"timestamp_ms\":%llu,"
                       "\"status\":\"%s\",\"mode\":\"%s\","
                       "\"wifi\":{\"connected\":%s,\"ip\":\"%s\"},"
                       "\"sensor_data_available\":%s,\"sensors\":",
                       (unsigned long long)data->timestamp_ms,
                       status_name(data->status),
                       data->motion_mode ? "motion_monitoring" : "normal",
                       connected ? "true" : "false",
                       ip_address,
                       (include_sensor_data && data->motion_mode &&
                        data->has_sensor_data) ? "true" : "false")) {
        return false;
    }

    if (!include_sensor_data || !data->motion_mode ||
        !data->has_sensor_data) {
        if (!append_format(&used, "null}")) {
            return false;
        }
        *payload_length = used;
        return true;
    }

    if (!append_format(&used, "{\"tof\":")) {
        return false;
    }
    if (data->has_tof_data) {
        if (!append_format(&used,
                           "{\"frame\":%u,\"grid\":[",
                           (unsigned)data->tof_frame_number)) {
            return false;
        }
        for (unsigned int i = 0U; i < R2_DASHBOARD_ZONE_COUNT; ++i) {
            const r2_dashboard_zone_t *zone = &data->zones[i];
            if (!append_format(&used,
                               "%s{\"state\":\"%s\",\"distance_mm\":%d,"
                               "\"target_status\":%u,\"valid\":%s}",
                               (i == 0U) ? "" : ",",
                               zone_state_name(zone->state),
                               (int)zone->distance_mm,
                               (unsigned)zone->target_status,
                               zone->valid ? "true" : "false")) {
                return false;
            }
        }
        if (!append_format(&used,
                           "],\"occupied\":%u,\"free\":%u,\"invalid\":%u,"
                           "\"occupancy_percent\":",
                           (unsigned)data->occupied_zone_count,
                           (unsigned)data->free_zone_count,
                           (unsigned)data->invalid_zone_count)) {
            return false;
        }
        if (data->has_valid_zones) {
            if (!append_format(&used, "%.1f", (double)data->occupancy_percentage)) {
                return false;
            }
        } else if (!append_format(&used, "null")) {
            return false;
        }
        if (!append_format(&used, ",\"nearest_mm\":")) {
            return false;
        }
        if (data->has_nearest_distance) {
            if (!append_format(&used, "%d", (int)data->nearest_distance_mm)) {
                return false;
            }
        } else if (!append_format(&used, "null")) {
            return false;
        }
        if (!append_format(&used,
                           ",\"regions\":{\"left\":%u,\"center\":%u,"
                           "\"right\":%u}}",
                           (unsigned)data->occupied_region_zone_count[0],
                           (unsigned)data->occupied_region_zone_count[1],
                           (unsigned)data->occupied_region_zone_count[2])) {
            return false;
        }
    } else if (!append_format(&used, "null")) {
        return false;
    }

    if (!append_format(&used, ",\"imu\":")) {
        return false;
    }
    if (data->has_imu_data) {
        if (!append_format(&used,
                           "{\"sequence\":%u,\"timestamp_ms\":%llu,"
                           "\"accel_g\":[%.5f,%.5f,%.5f],"
                           "\"gyro_dps\":[%.5f,%.5f,%.5f],\"dizzy\":%s}",
                           (unsigned)data->imu_sequence,
                           (unsigned long long)data->imu_timestamp_ms,
                           (double)data->acceleration_g[0],
                           (double)data->acceleration_g[1],
                           (double)data->acceleration_g[2],
                           (double)data->angular_velocity_dps[0],
                           (double)data->angular_velocity_dps[1],
                           (double)data->angular_velocity_dps[2],
                           data->dizzy ? "true" : "false")) {
            return false;
        }
    } else if (!append_format(&used, "null")) {
        return false;
    }

    if (!append_format(&used, "}}")) {
        return false;
    }
    *payload_length = used;
    return true;
}

static void send_payload_work(void *argument)
{
    const dashboard_payload_t *payload = argument;
    httpd_handle_t server = get_http_server();
    if (server != NULL) {
        size_t client_count = DASHBOARD_MAX_CLIENTS;
        int client_fds[DASHBOARD_MAX_CLIENTS];
        esp_err_t err = httpd_get_client_list(server,
                                              &client_count,
                                              client_fds);
        if (err == ESP_OK) {
            httpd_ws_frame_t frame = {
                .type = HTTPD_WS_TYPE_TEXT,
                .payload = (uint8_t *)payload->content,
                .len = payload->length,
            };
            for (size_t i = 0U; i < client_count; ++i) {
                if (httpd_ws_get_fd_info(server, client_fds[i]) ==
                    HTTPD_WS_CLIENT_WEBSOCKET) {
                    esp_err_t send_err =
                        httpd_ws_send_frame_async(server, client_fds[i],
                                                  &frame);
                    if (send_err != ESP_OK) {
                        ESP_LOGD(TAG, "WebSocket send to fd %d failed: %s",
                                 client_fds[i], esp_err_to_name(send_err));
                    }
                }
            }
        }
    }
    xSemaphoreGive(s_payload_available);
}

static void sender_task(void *argument)
{
    (void)argument;
    r2_dashboard_data_t latest_data = {
        .status = R2_DASHBOARD_STATUS_SLEEP,
    };
    bool have_data = false;

    for (;;) {
        r2_dashboard_data_t received_data;
        bool new_data =
            xQueueReceive(s_publish_queue,
                          &received_data,
                          pdMS_TO_TICKS(DASHBOARD_HEARTBEAT_MS)) == pdTRUE;
        if (new_data) {
            latest_data = received_data;
            have_data = true;
        } else if (have_data) {
            latest_data.timestamp_ms =
                (uint64_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        }

        if (!have_data) {
            continue;
        }

        bool include_sensor_data = new_data && latest_data.motion_mode &&
                                   latest_data.has_sensor_data;
        r2_dashboard_data_t broadcast_data = latest_data;
        if (!include_sensor_data) {
            broadcast_data.has_sensor_data = false;
            broadcast_data.has_tof_data = false;
            broadcast_data.has_imu_data = false;
        }

        httpd_handle_t server = get_http_server();
        if (server == NULL ||
            xSemaphoreTake(s_payload_available, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        size_t payload_length = 0U;
        if (!serialize_snapshot(&broadcast_data,
                                include_sensor_data,
                                &payload_length)) {
            xSemaphoreGive(s_payload_available);
            ESP_LOGW(TAG, "Dashboard update exceeded JSON buffer capacity");
            continue;
        }

        s_payload.length = payload_length;
        esp_err_t err = httpd_queue_work(server,
                                         send_payload_work,
                                         &s_payload);
        if (err != ESP_OK) {
            xSemaphoreGive(s_payload_available);
            ESP_LOGD(TAG, "Could not queue dashboard broadcast: %s",
                     esp_err_to_name(err));
            continue;
        }

        (void)xSemaphoreTake(s_payload_available, portMAX_DELAY);
        xSemaphoreGive(s_payload_available);
    }
}

static esp_err_t root_handler(httpd_req_t *request)
{
    size_t html_size = (size_t)(dashboard_html_end - dashboard_html_start);
    return httpd_resp_send(request,
                           (const char *)dashboard_html_start,
                           html_size);
}

static esp_err_t websocket_handler(httpd_req_t *request)
{
    if (request->method == HTTP_GET) {
        ESP_LOGI(TAG, "Dashboard WebSocket client connected");
    }
    return ESP_OK;
}

esp_err_t r2_dashboard_start_http_server(void)
{
    portENTER_CRITICAL(&s_network_mux);
    bool already_started = s_http_server != NULL;
    portEXIT_CRITICAL(&s_network_mux);
    if (already_started) {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_open_sockets = DASHBOARD_MAX_CLIENTS;
    config.max_uri_handlers = 4U;
    config.stack_size = 6144U;
    config.lru_purge_enable = true;
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_handler,
    };
    err = httpd_register_uri_handler(server, &root_uri);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not register dashboard page: %s",
                 esp_err_to_name(err));
        httpd_stop(server);
        return err;
    }

    const httpd_uri_t websocket_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = websocket_handler,
        .is_websocket = true,
    };
    err = httpd_register_uri_handler(server, &websocket_uri);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not register dashboard WebSocket: %s",
                 esp_err_to_name(err));
        httpd_stop(server);
        return err;
    }

    portENTER_CRITICAL(&s_network_mux);
    s_http_server = server;
    portEXIT_CRITICAL(&s_network_mux);
    ESP_LOGI(TAG, "Dashboard HTTP and WebSocket server started on port %u",
             (unsigned)config.server_port);
    return ESP_OK;
}

esp_err_t r2_dashboard_start(void)
{
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = wifi_manager_validate_configuration();
    if (err != ESP_OK) {
        return err;
    }
    err = wifi_manager_start();
    if (err != ESP_OK) {
        return err;
    }

    s_publish_queue = xQueueCreate(1U, sizeof(r2_dashboard_data_t));
    if (s_publish_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_payload_available =
        xSemaphoreCreateBinaryStatic(&s_payload_available_storage);
    if (s_payload_available == NULL) {
        vQueueDelete(s_publish_queue);
        s_publish_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreGive(s_payload_available);
    if (xTaskCreate(sender_task,
                    "r2_dashboard_tx",
                    DASHBOARD_SENDER_TASK_STACK,
                    NULL,
                    DASHBOARD_SENDER_TASK_PRIORITY,
                    &s_sender_task) != pdPASS) {
        vSemaphoreDelete(s_payload_available);
        s_payload_available = NULL;
        vQueueDelete(s_publish_queue);
        s_publish_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_started = true;
    ESP_LOGI(TAG, "Dashboard telemetry sender started");
    return ESP_OK;
}

esp_err_t r2_dashboard_publish(const r2_dashboard_data_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_started || s_publish_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return xQueueOverwrite(s_publish_queue, data) == pdPASS ?
           ESP_OK : ESP_FAIL;
}

bool r2_dashboard_is_started(void)
{
    return s_started;
}
