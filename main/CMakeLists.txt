idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "isrg_root_x1.pem"
    PRIV_REQUIRES
        ds18b20
        onewire_bus
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_ledc
        esp_event
        esp_netif
        esp_wifi
        wpa_supplicant
        mqtt
        nvs_flash
)
string(TIMESTAMP FIRMWARE_BUILD_EPOCH "%s" UTC)
target_compile_definitions(${COMPONENT_LIB} PRIVATE FIRMWARE_BUILD_EPOCH=${FIRMWARE_BUILD_EPOCH})
