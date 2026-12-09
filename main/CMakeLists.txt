idf_component_register(
  SRCS "main.cpp" "api_server.cpp" "noise.cpp" "ble_proxy.cpp" "camera.cpp" "streams.cpp" "ota.cpp" "web.cpp" "logbuf.cpp" "settings.cpp" "provision.cpp"
  INCLUDE_DIRS "."
  REQUIRES bt esp_wifi esp_hw_support esp_netif nvs_flash esp_http_server app_update mbedtls esp32-camera mdns esp_timer esp_event log
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-missing-field-initializers)
