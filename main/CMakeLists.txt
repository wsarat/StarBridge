idf_component_register(
    SRCS "main.c" "bt_spp_server.c" "wifi_client.c"
    INCLUDE_DIRS "."
    REQUIRES bt esp_wifi esp_netif nvs_flash efuse
)
