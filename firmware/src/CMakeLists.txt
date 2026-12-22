idf_build_get_property(TG_TARGET TG_TARGET)
file(GLOB TG_CORE_SRCS   "core/*.cpp")
file(GLOB TG_COMMON_SRCS "hal/common/*.cpp")
file(GLOB TG_APP_SRCS    "app/*.cpp")
if(TG_TARGET STREQUAL "split_fc")
    file(GLOB TG_TARGET_SRCS "hal/split_fc/*.cpp")
    set(TG_SRCSET_DEF "TG_SRCSET_SPLIT_FC=1")
elseif(TG_TARGET STREQUAL "single_esp32")
    file(GLOB TG_TARGET_SRCS "hal/single_esp32/*.cpp")
    set(TG_SRCSET_DEF "TG_SRCSET_SINGLE_ESP32=1")
else()
    message(FATAL_ERROR "TG_TARGET must be split_fc or single_esp32")
endif()
idf_component_register(
    SRCS "main.cpp" ${TG_CORE_SRCS} ${TG_COMMON_SRCS} ${TG_APP_SRCS} ${TG_TARGET_SRCS}
    INCLUDE_DIRS "." "../include" "core"
    # Listed explicitly so the component links the same way whether PlatformIO or idf.py builds it.
    # The camera driver comes from idf_component.yml; the managed name is espressif__esp32-camera.
    PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash lwip esp_timer esp_system esp_psram
                  esp_driver_gpio esp_driver_uart esp_driver_spi esp_driver_rmt
                  esp_driver_usb_serial_jtag esp_driver_tsens esp_driver_sdspi esp_adc esp_driver_i2c
                  fatfs sdmmc vfs esp_http_server espressif__esp32-camera)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ${TG_SRCSET_DEF})
