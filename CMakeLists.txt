# jcl-ble-observer: NimBLE observer / beacon host and a static device table. ESP-IDF.
cmake_minimum_required(VERSION 3.16)
if(ESP_PLATFORM)
    idf_component_register(SRCS "src/jcl_ble.c" "src/jcl_scanner.c"
                           INCLUDE_DIRS "include"
                           REQUIRES jcl-esp-base bt esp_timer)
    return()
endif()
