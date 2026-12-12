#ifndef MAIN_CONFIG_H
#define MAIN_CONFIG_H

#include <sdkconfig.h>

#define INCLUDE_MODE_NONE

#define SIMULATION_MODE 1 // print IMU data
#define USE_ESP32C3
#define CONSOLE_TCP_PORT 2323
#define CONSOLE_LINE_MAX_LEN 256

#define LOOP_MS 10
#define DT (LOOP_MS / 1000.0f)

#define MPU6050_DEFAULT_ADDRESS 0x68
#define MPU6050_DEFAULT_CLOCK 100000 // 1MHz

// MPU sensitivity
#define ACCEL_FULL_SCALE_RANGE 8192
#define GYRO_FULL_SCALE_RANGE 65.5

#define BLINK_LED_PIN 8

// wifi
#define FRIBOT_WIFI_SSID "FRIBOT_NET"
#define FRIBOT_WIFI_PSWD "fribot123" // at least 8 is required
#define FRIBOT_WIFI_CHANNEL 1
#define FRIBOT_MAX_STA_CONN 4

#define FRIBOT_IP "192.168.4.1"
#define FRIBOT_PORT 5000

// controller
// TODO: MS?
#define JOY_ADC_UNIT ADC_UNIT_1
#define JOY_X_CHANNEL ADC_CHANNEL_6 // GPIO34
#define JOY_Y_CHANNEL ADC_CHANNEL_7 // GPIO35
#define JOY_UP_SIGN 1
#define JOY_THRESHOLD 0.5f
#define PARAM_COUNT 6

#define BUTTON_PIN GPIO_NUM_26

#define I2C_MASTER_SCL_IO 6 // was 22
#define I2C_MASTER_SDA_IO 7 // was 21

#define MOTOR_A_IN1 (0) // was 32
#define MOTOR_A_IN2 (1) // was 33
#define MOTOR_B_IN1 (3) // was 25
#define MOTOR_B_IN2 (4) // was 26

#define SONAR_TRIG_PIN GPIO_NUM_5  // unchanged or change to other available pin
#define SONAR_ECHO_PIN GPIO_NUM_10 // was 14

// display
#define LCD_HOST SPI2_HOST

#define LCD_MOSI 4
#define LCD_SCLK 2
#define LCD_DC 12
#define LCD_RST 15
#define LCD_BL 18

#define LCD_WIDTH 240
#define LCD_HEIGHT 240

#endif
