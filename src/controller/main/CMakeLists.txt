set(CORE_SRCS 
   control/control.c 
   control/joystick.c 

   core/entry.c 
   
   display/menu.c 
   display/gui.c
   display/display.c

   rx/udp.c 
   rx/wifi.c 
)

idf_component_register(
    SRCS ${CORE_SRCS}
    INCLUDE_DIRS 
        "." 
        "../../shared/"
        "control"
        "core"
        "display"
        "rx"
    REQUIRES 
        freertos
        esp_driver_gpio
        esp_driver_i2c
        nvs_flash
        esp_wifi 
        esp_adc
        esp_timer
        esp_lcd 
        esp_lvgl_port 
)
