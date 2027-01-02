idf_component_register(
    SRCS "bridge.c" "../../leg-esp32/main/ergm.c"
    INCLUDE_DIRS "." "../../leg-esp32/main"
    PRIV_REQUIRES esp_driver_usb_serial_jtag esp_wifi esp_netif esp_event nvs_flash
)
