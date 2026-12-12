#include "modes.h"
#include "context.h"
#include "esp_err.h"
#include "motors.h"
#include "packet.h"
#include "rx.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef INCLUDE_MODE_NONE
#define MODE_DEFAULT MODE_NONE
#else
#define MODE_DEFAULT MODE_AUTO
#endif

static running_mode_t current_mode_g = MODE_DEFAULT;

const static char *TAG = "modes";
static portMUX_TYPE mode_mutex_g = portMUX_INITIALIZER_UNLOCKED;

static void mode_lock()
{
	taskENTER_CRITICAL(&mode_mutex_g);
}

static void mode_unlock()
{
	taskEXIT_CRITICAL(&mode_mutex_g);
}

esp_err_t mode_set(running_mode_t mode)
{
	if (mode >= MODE_COUNT || mode < 0) {
		ESP_LOGE(TAG, "wrong mode!");
		return ESP_FAIL;
	}
	mode_lock();
	current_mode_g = mode;
	mode_unlock();
	return ESP_OK;
}

running_mode_t mode_get_current(void)
{
	running_mode_t temp;
	mode_lock();
	temp = current_mode_g;
	mode_unlock();
	return temp;
}

static void send_calib(void)
{
	balance_t *b = &ctx_g.balance;
	rx_data_t pkt = {.mode = MODE_CALIBRATE};

	pkt.data.calib = (rx_calib_t){
	    .Kp = b->cfg.Kp,
	    .Ki = b->cfg.Ki,
	    .Kd = b->cfg.Kd,
	    .alpha = b->cfg.alpha,
	    .balance_point = b->cfg.balance_point,
	    .deadband = b->cfg.deadband,
	};

	ESP_LOGI(TAG, "sending calibration sync...");
	rx_send_data(&pkt);
}

static void apply_calib(const rx_calib_t *c)
{
	ESP_LOGI(TAG, "applying calibration...");
	balance_t *b = &ctx_g.balance;

	b->cfg.Kp = c->Kp;
	b->cfg.Ki = c->Ki;
	b->cfg.Kd = c->Kd;
	b->cfg.alpha = c->alpha;
	b->cfg.balance_point = c->balance_point;
	b->cfg.deadband = c->deadband;
}

static void mode_task(void *arg)
{
	rx_data_t rx;

	while (1) {

		if (rx_take(&rx)) {
			ESP_LOGI(TAG, "processing mode %s", MODE_NAME[rx.mode]);
			switch (rx.mode) {
			case MODE_CALIBRATE_REQ:
				mode_set(MODE_CALIBRATE);
				send_calib();
				break;
			case MODE_CALIBRATE:
				apply_calib(&rx.data.calib);
				break;
			case MODE_CONTROL:
				if (mode_get_current() != MODE_CONTROL)
					mode_set(MODE_CONTROL);
				// TODO: drive using rx.data.control
				break;
			default:
				break;
			}
		}

		vTaskDelay(pdMS_TO_TICKS(10));
	}
}

esp_err_t mode_setup()
{
	if (current_mode_g > MODE_COUNT) {
		ESP_LOGE(TAG, "corrupt mode, reseting to default");
		current_mode_g = MODE_DEFAULT;
	}

	return xTaskCreate(mode_task, "mode", 8192, NULL, 3, NULL) == pdPASS ? ESP_OK : ESP_FAIL;
}
