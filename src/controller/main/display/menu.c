#include "menu.h"
#include "config.h"

#include <driver/gpio.h>
#include <esp_timer.h>
#include <stdbool.h>

#define LONG_PRESS_MS 800

static bool last_reading, pressed, long_sent;
static int64_t last_change_ms, press_start_ms;

esp_err_t menu_init(void) {
	gpio_config_t cfg = {
	    .pin_bit_mask = (1ULL << BUTTON_PIN),
	    .mode = GPIO_MODE_INPUT,
	    .pull_up_en = GPIO_PULLUP_ENABLE,
	    .pull_down_en = GPIO_PULLDOWN_DISABLE,
	    .intr_type = GPIO_INTR_DISABLE,
	};

	esp_err_t ret = gpio_config(&cfg);
	if (ret != ESP_OK)
		return ret;

	pressed = last_reading = (gpio_get_level(BUTTON_PIN) == 0);
	long_sent = pressed; 

	return ESP_OK;
}

button_event_t button_poll(void) {
	bool reading = (gpio_get_level(BUTTON_PIN) == 0);
	int64_t now = esp_timer_get_time() / 1000;

	if (reading != last_reading) {
		last_reading = reading;
		last_change_ms = now;
	}

	if (now - last_change_ms >= DEBOUNCH_TIME_MS && reading != pressed) {
		pressed = reading;

		if (pressed) {
			press_start_ms = now;
			long_sent = false;
		} else if (!long_sent) {
			return BTN_CLICK;
		}
	}

	if (pressed && !long_sent && now - press_start_ms >= LONG_PRESS_MS) {
		long_sent = true;
		return BTN_LONG;
	}

	return BTN_NONE;
}
