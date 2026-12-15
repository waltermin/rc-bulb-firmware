# The firmware, shared by every device. What differs per device comes from
# devices/<device>/device.cmake; what differs per chip lives in port/<chip>/. The two
# SDKs use different component-registration APIs, so only the taken branch is
# evaluated.

set(RC_DEVICE "$ENV{RC_DEVICE}")
include("${CMAKE_CURRENT_LIST_DIR}/../devices/${RC_DEVICE}/device.cmake")

set(RC_SRCS
    "app_main.c"
    "pwm_output.c"
    "pwm_schedule.c"
    "pwm_mix.c"
    "bulb_config.c"
    "sniffer.c"
    "protocol.c"
    "controller.c"
    "dfu2.c"
    "selftest.c"
    "repartition.c"
)
# Everything chip-specific: the PWM timer backend (port/pwm_timer.h is the seam).
file(GLOB RC_PORT_SRCS RELATIVE "${CMAKE_CURRENT_LIST_DIR}" "${CMAKE_CURRENT_LIST_DIR}/port/${DEVICE_TARGET}/*.c")
list(APPEND RC_SRCS ${RC_PORT_SRCS})
set(RC_INCLUDES "." "port" "port/${DEVICE_TARGET}" "variants")
set(RC_LEMTONE "")
if(DEVICE_LEMTONE)
    set(RC_LEMTONE lemtone)
endif()

if(DEVICE_TARGET STREQUAL "esp8266")
    set(COMPONENT_SRCS ${RC_SRCS})
    set(COMPONENT_ADD_INCLUDEDIRS ${RC_INCLUDES})
    set(COMPONENT_REQUIRES
        esp8266
        nvs_flash
        app_update
        spi_flash
        tcpip_adapter
        esp_event
        lwip
        mbedtls
        pthread   # pthread_cond_* pulled in by libstdc++ static-init guards
        ${RC_LEMTONE}
    )
    register_component()
else()
    # ESP-IDF 6.1 moved the systimer LL headers (port/esp32c3) out of `hal` into
    # their own component; v6.0 has no such component and still serves them from hal.
    set(RC_IDF_HAL_EXTRA "")
    if(EXISTS "$ENV{IDF_PATH}/components/esp_hal_systimer")
        list(APPEND RC_IDF_HAL_EXTRA esp_hal_systimer)
    endif()
    idf_component_register(
        SRCS ${RC_SRCS}
        INCLUDE_DIRS ${RC_INCLUDES}
        REQUIRES
            nvs_flash
            bootloader_support   # repartition.c: esp_partition_table_verify, esp_image_get_metadata
            app_update
            spi_flash
            esp_netif
            esp_event
            esp_wifi
            esp_hw_support
            esp_timer
            esp_driver_gpio
            esp_driver_ledc   # port/esp32c3/pwm_hw_ledc.c (variant hw_pwm channels)
            lwip
            mbedtls
            hal
            soc
            ${RC_IDF_HAL_EXTRA}
            ${RC_LEMTONE}
    )
    # repartition.c writes the device's own partition table (the one built from
    # devices/<device>/partitions.csv) over a Tasmota layout.
    if(DEVICE_REPARTITION)
        idf_build_get_property(rc_build_dir BUILD_DIR)
        target_add_binary_data(${COMPONENT_LIB}
            "${rc_build_dir}/partition_table/partition-table.bin" BINARY
            DEPENDS partition_table_bin)
    endif()
endif()

# The device's identity, for the C side (config.h documents each).
if(NOT DEFINED DEVICE_VALIDATE_ON_RX)
    set(DEVICE_VALIDATE_ON_RX 0)
endif()
if(NOT DEFINED DEVICE_REPARTITION)
    set(DEVICE_REPARTITION 0)
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    "RC_DEVICE_NAME=\"${RC_DEVICE}\""
    "PROTO_DEVICE_TYPE=${DEVICE_TYPE}"
    "LIGHT_VARIANT_${DEVICE_VARIANT}=1"
    "LEMTONE_ENABLED=${DEVICE_LEMTONE}"
    "DEVICE_VALIDATE_ON_RX=${DEVICE_VALIDATE_ON_RX}"
    "DEVICE_REPARTITION=${DEVICE_REPARTITION}"
)

# On-device self-test build: BULB_SELFTEST=1 in the environment (build.ps1 reconfigures
# every run). It also needs the Lemtone reference vectors from the host tests.
if("$ENV{BULB_SELFTEST}" STREQUAL "1")
    if(NOT DEVICE_LEMTONE)
        message(FATAL_ERROR "BULB_SELFTEST needs a device with the Lemtone solver")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE LEMTONE_SELFTEST=1)
    if(DEVICE_LEMTONE_MODEL STREQUAL "lemtone_model_panel.c")
        target_compile_definitions(${COMPONENT_LIB} PRIVATE "LEMTONE_VECTORS=\"lemtone_vectors_panel.h\"")
    endif()
    target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../lemtone/test")
    message(STATUS "rc firmware: LEMTONE_SELFTEST build")
endif()
