idf_component_register(
  SRCS "main.cpp" "api_server.cpp" "noise.cpp" "ble_proxy.cpp" "camera.cpp" "streams.cpp" "ota.cpp" "web.cpp" "logbuf.cpp" "settings.cpp" "provision.cpp" "crashlog.cpp" "hangwatch.cpp"
  INCLUDE_DIRS "."
  REQUIRES esp_psram bt esp_wifi esp_hw_support esp_netif nvs_flash esp_http_server app_update mbedtls esp32-camera mdns esp_timer esp_event log lwip
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-missing-field-initializers)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
