#include "config.h"
#include "display.h"
#include "joystick.h"
#include "menu.h"
#include "udp.h"
#include "wifi.h"

#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>

static void heartbeat(void *arg)
{
	gpio_set_direction(BLINK_LED_PIN, GPIO_MODE_OUTPUT);

	for (int i = 0; i < 10; i++) {
		gpio_set_level(BLINK_LED_PIN, 1);
		vTaskDelay(pdMS_TO_TICKS(400));
		gpio_set_level(BLINK_LED_PIN, 0);
		vTaskDelay(pdMS_TO_TICKS(400));
	}

	vTaskDelete(NULL);
}

static void setup(void)
{

	esp_err_t ret = nvs_flash_init();
	if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		ret = nvs_flash_init();
	}
	ESP_ERROR_CHECK(ret);

	ESP_ERROR_CHECK(init_display());

	if (wifi_station_init() != ESP_OK) {
		ESP_LOGE("entry", "couldn't connect to fribot, retrying in 10 s");
		vTaskDelay(pdMS_TO_TICKS(10 * 1000));
		esp_restart();
	}

	ESP_ERROR_CHECK(joystick_init());
	ESP_LOGI("entry", "joystick init ok");
	ESP_ERROR_CHECK(menu_init());
	ESP_LOGI("entry", "menu init ok");
	ESP_ERROR_CHECK(udp_client_init());
	ESP_LOGI("entry", "udp init ok");
}

void app_main(void)
{
	setup();
	// xTaskCreate(heartbeat, "heartbeat", 2048, NULL, 1, NULL);
	xTaskCreate(gui_task, "gui", 6144, NULL, 4, NULL);
}
