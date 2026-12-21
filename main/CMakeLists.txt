idf_component_register(
    SRCS "main.c" "bt_spp_server.c" "wifi_client.c" "nvs_settings.c"
         "http_server.c" "star_translate.c" "led_status.c"
         "job_log.c" "tcp_server.c" "mirror_printer.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "index.html"
    REQUIRES bt esp_wifi esp_netif nvs_flash efuse esp_http_server esp_driver_rmt
             esp_driver_gpio esp_timer esp_app_format mbedtls app_update esp_partition
)
