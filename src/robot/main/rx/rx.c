#include <arpa/inet.h>
#include <errno.h>
#include <esp_timer.h>
#include <netinet/in.h>
#include <stdint.h>
#include <string.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <unistd.h>

#include <esp_err.h>
#include <esp_log.h>

#include "config.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "lwip/sockets.h"
#include "modes.h"
#include "net/if.h"
#include "packet.h"
#include "rx.h"

static int socket_g = -1;
static rx_data_t rx_data_g;
static portMUX_TYPE rx_mutex_g = portMUX_INITIALIZER_UNLOCKED;
static int64_t last_rx_us = -1;
static bool has_peer_g = false;
static struct sockaddr_in peer_g;
static bool fresh_g = true;

esp_err_t udp_server_init(void)
{
	int ret;
	socket_g = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

	if (socket_g < 0) {
		ESP_LOGE("rx", "failed init socket: %d", errno);
		return ESP_FAIL;
	}

	struct sockaddr_in server_addr = {
	    .sin_family = AF_INET,
	    .sin_port = htons(FRIBOT_PORT),
	    .sin_addr.s_addr = htonl(INADDR_ANY),
	};

	ret = bind(socket_g, (struct sockaddr *)&server_addr, sizeof(server_addr));
	if (ret < 0) {
		ESP_LOGE("rx", "bind failed: %d", errno);
		close(socket_g);
		socket_g = -1;
		return ESP_FAIL;
	}

	ESP_LOGI("rx", "UDP server listening on %s:%d", FRIBOT_IP, FRIBOT_PORT);
	return ESP_OK;
}

static void rx_lock()
{
	taskENTER_CRITICAL(&rx_mutex_g);
}

static void rx_unlock()
{
	taskEXIT_CRITICAL(&rx_mutex_g);
}

rx_data_t rx_get_data(void)
{
	rx_data_t temp;
	rx_lock();
	temp = rx_data_g;
	rx_unlock();
	return temp;
}

esp_err_t rx_send_data(const rx_data_t *data)
{
	struct sockaddr_in dst;
	rx_lock();
	bool has_peer = has_peer_g;
	dst = peer_g;
	rx_unlock();

	if (!has_peer) {
		ESP_LOGE("rx", "no packages have been recv from the controller. something went wrong!");
		return ESP_ERR_INVALID_STATE;
	}

	int len = sendto(socket_g, data, sizeof(*data), 0, (struct sockaddr *)&dst, sizeof(dst));
	ESP_LOGI("rx", "sent packet size: %d", len);
	return len == sizeof(*data) ? ESP_OK: ESP_FAIL;
}

int64_t rx_get_age_us(void)
{
	rx_lock();
	int64_t t = last_rx_us;
	rx_unlock();
	return t < 0 ? INT64_MAX : esp_timer_get_time() - t;
}

void rx_task(void *arg)
{
	uint64_t buf[sizeof(rx_data_t) + 1];
	struct sockaddr_in src;
	socklen_t src_len = sizeof(src);
	esp_err_t err;

	while (1) {
		int len = recvfrom(socket_g, buf, sizeof(buf), 
				0, (struct sockaddr *)&src, &src_len);

		if (len < 0) {
			ESP_LOGE("rx", "recv failed: %d", errno);
			vTaskDelay(pdMS_TO_TICKS(100));
			continue;
		}

		if (len != sizeof(rx_data_t)) {
			ESP_LOGW("rx", "bad packet size: %d", len);
			continue;
		}
		ESP_LOGI("rx", "recv packet size: %d", len);
		rx_lock();
		memcpy(&rx_data_g, buf, sizeof(rx_data_g));
		last_rx_us = esp_timer_get_time();
		err = mode_set(rx_data_g.mode);
		has_peer_g = true;
		peer_g = src;
		fresh_g = true;
		rx_unlock();
		if (err == ESP_OK)
		{
			ESP_LOGI("rx", "set current mode to %s", rx_data_g.mode <= MODE_COUNT ? MODE_NAME[rx_data_g.mode]: "UNKNOWN");
		} else {
			ESP_LOGE("rx", "failed to set mode!");
		}
	}

	close(socket_g);
	socket_g = -1;
	vTaskDelete(NULL);
}

bool rx_take(rx_data_t *out)
{
	rx_lock();
	bool fresh = fresh_g;
	*out = rx_data_g;
	fresh_g = false;
	rx_unlock();
	return fresh;
}


