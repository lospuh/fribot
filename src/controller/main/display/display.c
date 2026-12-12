
#include "display.h"
#include "config.h"
#include "driver/gpio.h"
#include <esp_check.h>

static const char *s_tag = "display";

display_t s_display;

static esp_err_t init_spi(void) {
	esp_err_t err;
	spi_bus_config_t bus_cfg = {
	    .sclk_io_num = LCD_SCLK,
	    .mosi_io_num = LCD_MOSI,
	    .miso_io_num = -1,
	    .quadwp_io_num = -1,
	    .quadhd_io_num = -1,
	    .max_transfer_sz = LCD_WIDTH * LCD_HEIGHT * 2,
	};

	err = spi_bus_initialize(LCD_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
	ESP_RETURN_ON_ERROR(err, s_tag, "spi bus initialization");

	s_display.io_handle = NULL;
	esp_lcd_panel_io_spi_config_t io_cfg = {
	    .dc_gpio_num = LCD_DC,
	    .cs_gpio_num = -1,
	    .pclk_hz = SPI_SPEED_MHz,
	    .lcd_cmd_bits = 8,
	    .lcd_param_bits = 8,
	    .spi_mode = 3,
	    .trans_queue_depth = 10,
	};

	err = esp_lcd_new_panel_io_spi(LCD_HOST, &io_cfg, &s_display.io_handle);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd new panel io");

	return err;
}

static esp_err_t init_panel() {
	esp_err_t err;
	esp_lcd_panel_dev_config_t panel_cfg = {
	    .reset_gpio_num = LCD_RST,
	    .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
	    .bits_per_pixel = 16,
	};

	err = esp_lcd_new_panel_st7789(s_display.io_handle, &panel_cfg, &s_display.panel);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd new panel");

	err = esp_lcd_panel_reset(s_display.panel);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd panel reset");

	err = esp_lcd_panel_init(s_display.panel);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd panel init");

	err = esp_lcd_panel_invert_color(s_display.panel, true);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd panel invert color");

	err = esp_lcd_panel_disp_on_off(s_display.panel, true);
	ESP_RETURN_ON_ERROR(err, s_tag, "esp lcd panel on");

	return err;
}

static esp_err_t init_lvgl() {

	esp_err_t err;
	const lvgl_port_cfg_t cfg = ESP_LVGL_PORT_INIT_CONFIG();

	err = lvgl_port_init(&cfg);
	ESP_RETURN_ON_ERROR(err, s_tag, "lvgl port init");

	gpio_set_direction(LCD_BL, GPIO_MODE_OUTPUT);
	gpio_set_level(LCD_BL, 1);
	const lvgl_port_display_cfg_t display_cfg = {
	    .io_handle = s_display.io_handle,
	    .panel_handle = s_display.panel,
	    .buffer_size = LCD_WIDTH * 20,
	    .double_buffer = true,
	    .hres = LCD_WIDTH,
	    .vres = LCD_HEIGHT,
	    .monochrome = false,
	    .color_format = LV_COLOR_FORMAT_RGB565,
	    .rotation = {.swap_xy = true, .mirror_x = true, .mirror_y = false},
	    .flags = {.buff_dma = true, .swap_bytes = true}};
	s_display.lvgl_display = lvgl_port_add_disp(&display_cfg);
	if (s_display.lvgl_display == NULL) {
		return ESP_FAIL;
	}

	return ESP_OK;
}

esp_err_t init_display(void) {
	esp_err_t err;
	err = init_spi();
	ESP_RETURN_ON_ERROR(err, s_tag, "spi initialized");
	err = init_panel();
	ESP_RETURN_ON_ERROR(err, s_tag, "panel initialized");
	err = init_lvgl();
	ESP_RETURN_ON_ERROR(err, s_tag, "LVGL initialized");

	ESP_LOGI(s_tag, "display initialized");

	return ESP_OK;
}
