

#ifndef DISPLAY_H
#define DISPLAY_H

#define SPI_SPEED_MHz (10 * 1000 * 1000)
#define LCD_CHUNK 20

#include <esp_err.h>
#include <esp_lvgl_port.h>
#include <lvgl.h>

#include "config.h"
#include "packet.h"
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lvgl_port.h>

#define COLOR_ORANGE 0xF97B0C
#define COLOR_BLACK 0x000000
#define COLOR_WHITE 0xF2F2F2
#define COLOR_GRAY 0x777777
#define COLOR_PANEL 0x171717
#define COLOR_GREEN 0x8ce837

#define BG_COLOR COLOR_BLACK
#define TEXT_COLOR COLOR_WHITE


typedef struct {
	esp_lcd_panel_io_handle_t io_handle;
	esp_lcd_panel_handle_t panel;
	lv_display_t *lvgl_display;
} display_t;

typedef enum { SCREEN_MENU, SCREEN_CALIB, SCREEN_CONTROL } screen_t;

typedef struct {
	const char *name;
	size_t offset;
	float min, max, step;
} param_t;

static const param_t params[PARAM_COUNT] = {
    {"Kp", offsetof(rx_calib_t, Kp), 0, 10, 0.05f},
    {"Ki", offsetof(rx_calib_t, Ki), 0, 10, 0.05f},
    {"Kd", offsetof(rx_calib_t, Kd), 0, 10, 0.05f},
    {"alpha", offsetof(rx_calib_t, alpha), 0.8f, 1.0f, 0.005f},
    {"balance", offsetof(rx_calib_t, balance_point), -15, 15, 0.1f},
    {"deadband", offsetof(rx_calib_t, deadband), 0, 30, 0.5f},
};

extern display_t s_display;

esp_err_t init_display(void);
esp_err_t gui_draw_welcome(void);
void gui_task(void *arg);

#endif
