#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t wifi_manager_validate_configuration(void);
esp_err_t wifi_manager_start(void);

void r2_dashboard_set_network_state(bool connected, const char *ip_address);
esp_err_t r2_dashboard_start_http_server(void);
