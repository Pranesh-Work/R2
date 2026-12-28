#include "wifi_manager.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"

#include "r2_dashboard.h"

static const char *TAG = "r2_wifi";
static bool s_wifi_started;

esp_err_t wifi_manager_validate_configuration(void)
{
    size_t ssid_length = strlen(CONFIG_R2_WIFI_HOTSPOT_SSID);
    size_t password_length = strlen(CONFIG_R2_WIFI_HOTSPOT_PASSWORD);
    if (ssid_length == 0U) {
        ESP_LOGW(TAG,
                 "Wi-Fi is not configured; set the hotspot SSID in menuconfig");
        return ESP_ERR_INVALID_STATE;
    }
    if (ssid_length > 32U || password_length > 64U ||
        (password_length > 0U && password_length < 8U)) {
        ESP_LOGE(TAG, "Wi-Fi credentials have invalid lengths");
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static void wifi_event_handler(void *argument,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)argument;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Initial connection request failed: %s",
                     esp_err_to_name(err));
        }
    } else if (event_base == WIFI_EVENT &&
               event_id == WIFI_EVENT_STA_DISCONNECTED) {
        r2_dashboard_set_network_state(false, NULL);
        ESP_LOGW(TAG, "Mobile hotspot disconnected; reconnecting");
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Reconnect request failed: %s",
                     esp_err_to_name(err));
        }
    } else if (event_base == IP_EVENT &&
               event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event =
            (const ip_event_got_ip_t *)event_data;
        char ip_address[16];
        (void)snprintf(ip_address, sizeof(ip_address), IPSTR,
                       IP2STR(&event->ip_info.ip));

        r2_dashboard_set_network_state(true, ip_address);
        ESP_LOGI(TAG, "Connected to mobile hotspot; R2 dashboard: http://%s/",
                 ip_address);
        esp_err_t err = r2_dashboard_start_http_server();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Dashboard server start failed: %s",
                     esp_err_to_name(err));
        }
    }
}

esp_err_t wifi_manager_start(void)
{
    if (s_wifi_started) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_netif_t *sta_netif = NULL;
    bool wifi_initialized = false;
    bool wifi_event_registered = false;
    bool ip_event_registered = false;

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Network interface initialization failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Default event loop initialization failed: %s",
                 esp_err_to_name(err));
        return err;
    }
    sta_netif = esp_netif_create_default_wifi_sta();
    if (sta_netif == NULL) {
        ESP_LOGE(TAG, "Could not create Wi-Fi station interface");
        return ESP_ERR_NO_MEM;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&wifi_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi driver initialization failed: %s",
                 esp_err_to_name(err));
        goto failed;
    }
    wifi_initialized = true;

    err = esp_event_handler_register(WIFI_EVENT,
                                     ESP_EVENT_ANY_ID,
                                     wifi_event_handler,
                                     NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi event registration failed: %s",
                 esp_err_to_name(err));
        goto failed;
    }
    wifi_event_registered = true;

    err = esp_event_handler_register(IP_EVENT,
                                     IP_EVENT_STA_GOT_IP,
                                     wifi_event_handler,
                                     NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi event registration failed: %s",
                 esp_err_to_name(err));
        goto failed;
    }
    ip_event_registered = true;

    wifi_config_t station_config = {0};
    size_t ssid_length = strlen(CONFIG_R2_WIFI_HOTSPOT_SSID);
    size_t password_length = strlen(CONFIG_R2_WIFI_HOTSPOT_PASSWORD);
    memcpy(station_config.sta.ssid,
           CONFIG_R2_WIFI_HOTSPOT_SSID,
           ssid_length);
    memcpy(station_config.sta.password,
           CONFIG_R2_WIFI_HOTSPOT_PASSWORD,
           password_length);
    station_config.sta.threshold.authmode =
        password_length == 0U ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    station_config.sta.pmf_cfg.capable = true;
    station_config.sta.pmf_cfg.required = false;

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    }
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_STA, &station_config);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not start Wi-Fi station: %s",
                 esp_err_to_name(err));
        goto failed;
    }

    s_wifi_started = true;
    ESP_LOGI(TAG, "Wi-Fi station started; waiting for DHCP");
    return ESP_OK;

failed:
    if (ip_event_registered) {
        esp_err_t cleanup_err =
            esp_event_handler_unregister(IP_EVENT,
                                         IP_EVENT_STA_GOT_IP,
                                         wifi_event_handler);
        if (cleanup_err != ESP_OK) {
            ESP_LOGW(TAG, "Could not unregister IP event handler: %s",
                     esp_err_to_name(cleanup_err));
        }
    }
    if (wifi_event_registered) {
        esp_err_t cleanup_err =
            esp_event_handler_unregister(WIFI_EVENT,
                                         ESP_EVENT_ANY_ID,
                                         wifi_event_handler);
        if (cleanup_err != ESP_OK) {
            ESP_LOGW(TAG, "Could not unregister Wi-Fi event handler: %s",
                     esp_err_to_name(cleanup_err));
        }
    }
    if (wifi_initialized) {
        esp_err_t cleanup_err = esp_wifi_deinit();
        if (cleanup_err != ESP_OK) {
            ESP_LOGW(TAG, "Could not deinitialize Wi-Fi driver: %s",
                     esp_err_to_name(cleanup_err));
        }
    }
    esp_netif_destroy_default_wifi(sta_netif);
    return err;
}
