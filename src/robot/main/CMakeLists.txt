
if(IDF_TARGET STREQUAL "esp32c3")
    set(MOTORS_DRIVER_REQUIRES esp_driver_ledc)
    set(MOTORS_DRIVER_DEFINES USE_ESP32C3=1)
else()
    set(MOTORS_DRIVER_REQUIRES esp_driver_mcpwm)
    set(MOTORS_DRIVER_DEFINES "")
endif()

idf_component_register(
    SRCS
      core/blink.c
      core/console.c
      core/entry.c

      imu/imu.c
      imu/sonar.c 
   
      modes/modes.c 

      motors/balance.c 
      motors/motors.c

      rx/cmd.c 
      rx/rx.c 
      rx/wifi.c 

    INCLUDE_DIRS
        "."
        "core"
        "imu"
        "modes"
        "rx"
        "motors"
        "../../shared"

    PRIV_REQUIRES
       freertos
       esp_driver_gpio
       esp_driver_i2c
       console
       esp_driver_rmt 
       esp_wifi 
       nvs_flash
       esp_timer
       ${MOTORS_DRIVER_REQUIRES}
)

