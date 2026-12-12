#include "console.h"
#include "context.h"
#include <esp_console.h>
#include <esp_err.h>
#include <esp_log.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>

#include <errno.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define printf(...) cprintf(__VA_ARGS__)

static _Thread_local int con_sock = -1; // -1 => serial

static void cprintf(const char *fmt, ...)
{
	char buf[192];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n <= 0)
		return;
	if (n >= (int)sizeof(buf))
		n = sizeof(buf) - 1;

	if (con_sock < 0) {
		fwrite(buf, 1, n, stdout);
		return;
	}
	int off = 0;
	while (off < n) {
		int w = send(con_sock, buf + off, n - off, 0);
		if (w <= 0)
			return;
		off += w;
	}
}

static int show_cfg(int argc, char **argv)
{
	balance_t *b = &ctx_g.balance;
	printf("CFG reset_reason %d\n", (int)esp_reset_reason());

#define PRINT(name) printf("CFG " #name " %.6g\n", (double)b->cfg.name)

	PRINT(Kp);
	PRINT(Ki);
	PRINT(Kd);
	PRINT(alpha);
	PRINT(balance_point);
	PRINT(fall_angle);
	PRINT(rearm_angle);
	PRINT(rearm_rate);
	PRINT(deadband);
	PRINT(max_duty);
	PRINT(fwd_sign);
	PRINT(up_sign);
	PRINT(gyro_sign);
	PRINT(fwd_offset);
	PRINT(up_offset);

#undef PRINT

	printf("CFG fwd_axis %d\n", b->cfg.fwd_axis);
	printf("CFG up_axis %d\n", b->cfg.up_axis);
	printf("CFG gyro_axis %d\n", b->cfg.gyro_axis);
	printf("CFG gyro_bias %.6g\n", (double)b->state.gyro_bias);

	return 0;
}

static int status_cmd(int argc, char **argv)
{
	balance_t *b = &ctx_g.balance;
	printf("ST angle %.2f out %.3f fallen %d\n", (double)b->state.angle, (double)b->state.output,
	       (int)b->state.fallen);
	return 0;
}

static int set_cfg(int argc, char **argv)
{
	if (argc != 3) {
		printf("usage: set <parameter> <value>\n");
		return 1;
	}

	balance_t *b = &ctx_g.balance;
	char *end;
	float v = strtof(argv[2], &end);

	if (end == argv[2] || *end != '\0' || !isfinite(v)) {
		printf("invalid value\n");
		return 1;
	}

#define SET(name, min, max)                                                                        \
	if (!strcmp(argv[1], #name)) {                                                                  \
		if (v < min || v > max) {                                                                    \
			printf("range: %g .. %g\n", (double)(min), (double)(max));                                \
			return 1;                                                                                 \
		}                                                                                            \
		b->cfg.name = v;                                                                             \
		printf("CFG %s %.6g\n", #name, (double)v);                                                   \
		return 0;                                                                                    \
	}

	SET(Kp, 0, 2)
	SET(Ki, 0, 1)
	SET(Kd, 0, 1)
	SET(alpha, 0, 1)
	SET(balance_point, -90, 90)
	SET(fall_angle, 1, 90)
	SET(rearm_angle, 0, 30)
	SET(rearm_rate, 0, 500)
	SET(deadband, 0, 1)
	SET(max_duty, 0, 1)
	SET(fwd_offset, -1, 1)
	SET(up_offset, -1, 1)

	SET(fwd_sign, -1, 1)
	SET(up_sign, -1, 1)
	SET(gyro_sign, -1, 1)

#undef SET

	int axis = (int)v;

	if (v != axis || axis < 0 || axis > 2) {
		printf("axis must be 0, 1 or 2\n");
		return 1;
	}

	if (!strcmp(argv[1], "fwd_axis"))
		b->cfg.fwd_axis = axis;
	else if (!strcmp(argv[1], "up_axis"))
		b->cfg.up_axis = axis;
	else if (!strcmp(argv[1], "gyro_axis"))
		b->cfg.gyro_axis = axis;
	else {
		printf("unknown parameter: %s\n", argv[1]);
		return 1;
	}

	printf("CFG %s %d\n", argv[1], axis);
	return 0;
}

static float get_axis(vec3f_t *v, int axis)
{
	return axis == 0 ? v->x : axis == 1 ? v->y : v->z;
}

static int calibrate_imu(int argc, char **argv)
{
	balance_t *b = &ctx_g.balance;
	imu_physical_t data;

	float sum = 0.0f;
	int count = 0;

	// Pause the simulation loop before accessing the IMU.
	b->state.calibrating = true;
	stop_both_motors(ctx_g.motors, 2);

	printf("\n=== GYRO CALIBRATION STARTED ===\n");
	printf("Keep the robot completely still!\n");

	vTaskDelay(pdMS_TO_TICKS(100));

	for (int i = 0; i < 500; i++) {
		esp_err_t ret = imu_read_raw_data(&ctx_g.imu_handle, &ctx_g.raw_data);

		if (ret == ESP_OK && imu_to_physical(&ctx_g.imu_handle, &ctx_g.raw_data, &data)) {

			sum += b->cfg.gyro_sign * get_axis(&data.gyro, b->cfg.gyro_axis);

			count++;
		}

		if ((i + 1) % 100 == 0) {
			printf("Calibration progress: %d/500\n", i + 1);
		}

		vTaskDelay(pdMS_TO_TICKS(5));
	}

	if (count < 450) {
		printf("Calibration FAILED: %d samples\n", count);
		b->state.calibrating = false;
		return 1;
	}

	b->state.gyro_bias = sum / count;
	b->state.integ = 0;

	printf("CFG gyro_bias %.6f\n", (double)b->state.gyro_bias);
	printf("=== CALIBRATION COMPLETE ===\n");

	b->state.calibrating = false;

	return 0;
}

static int debug_motors(int argc, char **argv)
{
	const char *dbg_commands[] = {[0] = "motor_a", [1] = "motor_b", [2] = "imu"};

	if (argc != 2) {
		printf("no argument is provided, see help\n");
		return 1;
	}

	for (uint8_t i = 0; i < 3; i++) {
		if (strcmp(argv[1], dbg_commands[i]) == 0) {
			if (i < 2) {
				bool t = ctx_g.motors[i].enabled;
				ctx_g.motors[i].enabled = !t;
				printf("!> turn %s motor %s\n", t ? "OFF" : "ON", i == 0 ? "A" : "B");
			} else {
				printf("!> turn %s IMU\n", ctx_g.imu_handle.enabled ? "OFF" : "ON");
				ctx_g.imu_handle.enabled = !ctx_g.imu_handle.enabled;
			}
			return 0;
		}
	}
	printf("wrong argument: %s\n", argv[1]);
	return 1;
}

esp_err_t set_console_mode(console_mode_e mode)
{
	switch (mode) {
	case CONSOLE_MOTORS_DBG:
		return setup_console(debug_motors);

	case CONSOLE_CALIBRATE_IMU:
		printf("Starting calibration console...\n");
		return setup_console(NULL);

	case CONSOLE_NONE:
		return ESP_OK;

	default:
		return ESP_ERR_NOT_FOUND;
	}
}

static int help_cmd(int argc, char **argv)
{
	printf("set <parameter> <value>\n");
	printf("show\n");
	printf("calibrate\n");
	printf("toggle <motor_a|motor_b|imu>\n");
	return 0;
}

static int balpoint_cmd(int argc, char **argv)
{
	balance_t *b = &ctx_g.balance;
	imu_physical_t data;
	float sum = 0.0f;
	int count = 0;

	b->state.calibrating = true;
	stop_both_motors(ctx_g.motors, 2);
	cprintf("Hold the robot at its balance position...\n");
	vTaskDelay(pdMS_TO_TICKS(3000));

	for (int i = 0; i < 400; i++) {
		if (imu_read_raw_data(&ctx_g.imu_handle, &ctx_g.raw_data) == ESP_OK &&
		    imu_to_physical(&ctx_g.imu_handle, &ctx_g.raw_data, &data)) {
			float fwd = b->cfg.fwd_sign * get_axis(&data.accel, b->cfg.fwd_axis) + b->cfg.fwd_offset;
			float up = b->cfg.up_sign * get_axis(&data.accel, b->cfg.up_axis) + b->cfg.up_offset;
			sum += atan2f(fwd, up) * 57.29578f;
			count++;
		}
		vTaskDelay(pdMS_TO_TICKS(5));
	}

	if (count < 300) {
		cprintf("balpoint FAILED: %d samples\n", count);
		b->state.calibrating = false;
		return 1;
	}

	b->cfg.balance_point = sum / count;
	b->state.init = false;
	b->state.integ = 0;
	cprintf("CFG balance_point %.3f\n", (double)b->cfg.balance_point);
	b->state.calibrating = false;
	return 0;
}

static esp_err_t register_commands(void)
{
	const esp_console_cmd_t commands[] = {
	    {.command = "set", .help = "set <parameter> <value>", .func = set_cfg},
	    {.command = "show", .help = "show configuration", .func = show_cfg},
	    {.command = "calibrate", .help = "calibrate gyro bias", .func = calibrate_imu},
	    {.command = "help", .help = "print help", .func = help_cmd},
	    {.command = "status", .help = "find the real balance point", .func = status_cmd},
	    {.command = "balpoint", .help = "measure balance point", .func = balpoint_cmd}};

	esp_err_t ret = ESP_OK;
	for (int i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
		ret = esp_console_cmd_register(&commands[i]);
		if (ret != ESP_OK)
			return ret;
	}

	return ret;
}

esp_err_t setup_console(int (*func)(int argc, char **argv))
{
	esp_console_repl_t *repl = NULL;
	esp_err_t ret;

	esp_console_repl_config_t cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
	esp_console_dev_usb_serial_jtag_config_t usb_cfg =
	    ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
	cfg.prompt = "dbg> ";

	ret = esp_console_new_repl_usb_serial_jtag(&usb_cfg, &cfg, &repl);
	if (ret != ESP_OK || !repl) {
		ESP_LOGE("console", "repl create failed: %s", esp_err_to_name(ret));
		return ret != ESP_OK ? ret : ESP_FAIL;
	}

	if (func) {
		const esp_console_cmd_t cmd = {
		    .command = "toggle", .help = "toggle <motor_a|motor_b|imu>", .func = func};
		ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
	}
	ESP_ERROR_CHECK(register_commands());

	return esp_console_start_repl(repl);
}

static void handle_client(int sock)
{
	ESP_LOGI("con", "client connected");
	con_sock = sock;

	char line[CONSOLE_LINE_MAX_LEN];
	size_t n = 0;

	cprintf("fribot debug console\n");
	cprintf("dbg> ");

	while (1) {
		char c;
		int r = recv(sock, &c, 1, 0);
		if (r <= 0)
			break;

		if (c == '\r')
			continue;
		if (c != '\n') {
			if (n < sizeof(line) - 1)
				line[n++] = c;
			continue;
		}

		line[n] = '\0';
		n = 0;

		if (line[0]) {
			int ret;
			esp_err_t err = esp_console_run(line, &ret);
			if (err == ESP_ERR_NOT_FOUND)
				cprintf("unknown command\n");
			else if (err == ESP_OK && ret != 0)
				cprintf("command returned %d\n", ret);
			else if (err != ESP_OK && err != ESP_ERR_INVALID_ARG)
				cprintf("error: %s\n", esp_err_to_name(err));
		}
		cprintf("dbg> ");
	}

	con_sock = -1;
	close(sock);
	ESP_LOGI("con", "client disconnected");
}

static void console_tcp_task(void *arg)
{
	int srv = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
	if (srv < 0) {
		ESP_LOGE("con", "socket: %d", errno);
		vTaskDelete(NULL);
	}

	int opt = 1;
	setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

	struct sockaddr_in addr = {
	    .sin_family = AF_INET,
	    .sin_port = htons(CONSOLE_TCP_PORT),
	    .sin_addr.s_addr = htonl(INADDR_ANY),
	};

	if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(srv, 1) < 0) {
		ESP_LOGE("con", "bind/listen: %d", errno);
		close(srv);
		vTaskDelete(NULL);
	}

	while (1) {
		int client = accept(srv, NULL, NULL);
		if (client < 0)
			continue;
		handle_client(client);
	}
}

esp_err_t console_tcp_start(void)
{
	return xTaskCreate(console_tcp_task, "con_tcp", 8192, NULL, 3, NULL) == pdPASS ? ESP_OK
	                                                                               : ESP_FAIL;
}
