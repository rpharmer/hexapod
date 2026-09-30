set(HEXAPOD_COMMON_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../hexapod-common")

idf_component_register(
    SRCS "main.cpp" "${HEXAPOD_COMMON_ROOT}/bridge_session.cpp" "${HEXAPOD_COMMON_ROOT}/framing.cpp"
    INCLUDE_DIRS "." "${HEXAPOD_COMMON_ROOT}/include"
    REQUIRES esp_driver_uart esp_wifi esp_event esp_netif esp_timer esp-tls nvs_flash bootloader_support)
