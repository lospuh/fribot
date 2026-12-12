#ifndef RX_H
#define RX_H


#include <esp_err.h>
#include "packet.h"

esp_err_t udp_server_init(void);
int64_t rx_get_age_us(void);
esp_err_t rx_send_data(const rx_data_t *data);
void rx_task(void *arg);
rx_data_t rx_get_data(void);
bool rx_take(rx_data_t *out);
#endif
