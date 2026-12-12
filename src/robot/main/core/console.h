#ifndef CONSOLE_H
#define CONSOLE_H

#include <esp_err.h>

typedef enum {
	CONSOLE_MOTORS_DBG,
	CONSOLE_CALIBRATE_IMU,
	CONSOLE_NONE,
} console_mode_e;

esp_err_t set_console_mode(console_mode_e mode);
esp_err_t console_tcp_start(void);

// private
esp_err_t setup_console(int (*func)(int argc, char **));


#endif
