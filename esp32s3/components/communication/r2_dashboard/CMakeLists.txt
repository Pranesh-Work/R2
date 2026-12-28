idf_component_register(
    SRCS "r2_dashboard.c" "wifi_manager.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_event esp_http_server esp_netif esp_wifi freertos
    EMBED_TXTFILES "web/dashboard.html"
)
