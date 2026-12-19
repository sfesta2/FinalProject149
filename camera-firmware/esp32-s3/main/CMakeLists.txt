idf_component_register(SRCS "app_main.cpp" INCLUDE_DIRS "."
    REQUIRES esp-dl esp_psram esp_timer esp_hw_support esp32-camera esp_driver_uart mbedtls esp_wifi esp_event esp_netif esp_http_server nvs_flash)
idf_component_get_property(espdl_dir esp-dl COMPONENT_DIR)
set(cmake_dir ${espdl_dir}/fbs_loader/cmake)
include(${cmake_dir}/utilities.cmake)
target_add_aligned_binary_data(${COMPONENT_LIB} "${CMAKE_CURRENT_LIST_DIR}/model.espdl" BINARY)
