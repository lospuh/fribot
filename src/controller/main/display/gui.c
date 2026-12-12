#include "display.h"
#include "include/lvgl/core/lv_obj.h"
#include "joystick.h"
#include "menu.h"
#include "packet.h"
#include "udp.h"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

// FIXME: add a struct???
static screen_t screen;
static int selected;
static bool editing, synced;
static rx_calib_t calib;
static int64_t last_send_ms;
static lv_obj_t *rows[PARAM_COUNT], *sliders[PARAM_COUNT], *values[PARAM_COUNT];
static lv_obj_t *status, *dot;

static float *param_ptr(int i) { return (float *)((uint8_t *)&calib + params[i].offset); }

static void send_mode(running_mode_t mode) {
	rx_data_t pkt = {.mode = mode};

	if (mode == MODE_CALIBRATE)
		pkt.data.calib = calib;
	udp_send_payload(&pkt, sizeof(pkt));
}

static lv_obj_t *make_label(lv_obj_t *parent, const char *text) {
	lv_obj_t *label = lv_label_create(parent);
	lv_label_set_text(label, text);
	lv_obj_set_style_text_color(label, lv_color_hex(TEXT_COLOR), 0);
	return label;
}

static lv_obj_t *make_box(lv_obj_t *parent, int w, int h) {
	lv_obj_t *box = lv_obj_create(parent);
	lv_obj_set_size(box, w, h);
	lv_obj_set_style_bg_color(box, lv_color_hex(COLOR_PANEL), 0);
	lv_obj_set_style_border_width(box, 2, 0);
	lv_obj_set_style_border_color(box, lv_color_hex(COLOR_GRAY), 0);
	lv_obj_set_style_pad_all(box, 6, 0);
	lv_obj_set_scrollable(box, false);
	return box;
}

static lv_obj_t *clear_screen(const char *title) {
	lv_obj_t *scr = lv_screen_active();
	lv_obj_clean(scr);
	lv_obj_set_style_bg_color(scr, lv_color_hex(BG_COLOR), 0);
	lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
	lv_obj_set_scrollable(scr, false);
	lv_obj_align(make_label(scr, title), LV_ALIGN_TOP_MID, 0, 6);
	return scr;
}

/* ---------- menu ---------- */

static void highlight_menu(void) {
	for (int i = 0; i < 2; i++) {
		uint32_t color = i == selected ? COLOR_ORANGE : COLOR_GRAY;
		lv_obj_set_style_border_color(rows[i], lv_color_hex(color), 0);
	}
}

static void draw_menu(void) {
	static const char *names[2] = {"CALIBRATE", "CONTROL"};
	lv_obj_t *scr = clear_screen("FRIBOT");

	screen = SCREEN_MENU;
	selected = 0;

	for (int i = 0; i < 2; i++) {
		rows[i] = make_box(scr, LCD_WIDTH - 40, 46);
		lv_obj_align(rows[i], LV_ALIGN_CENTER, 0, i == 0 ? -30 : 30);
		lv_obj_center(make_label(rows[i], names[i]));
	}

	highlight_menu();
}

/* ---------- calibration ---------- */

static void refresh_param(int i) {
	char text[16] = "--";

	if (synced) {
		float v = *param_ptr(i);
		snprintf(text, sizeof(text), "%.3f", v);
		lv_slider_set_value(sliders[i], lroundf((v - params[i].min) / params[i].step), LV_ANIM_OFF);
	}

	lv_label_set_text(values[i], text);
}

static void highlight_params(void) {
	for (int i = 0; i < PARAM_COUNT; i++) {
		bool sel = i == selected;
		uint32_t border = !sel ? COLOR_PANEL : editing ? COLOR_GREEN : COLOR_ORANGE;
		lv_obj_set_style_border_color(rows[i], lv_color_hex(border), 0);
	}

	lv_obj_scroll_to_view(rows[selected], LV_ANIM_ON);
}

static void draw_calibration(void) {
	lv_obj_t *scr = clear_screen("CALIBRATE");
	rx_data_t old;

	screen = SCREEN_CALIB;
	selected = 0;
	editing = synced = false;
	last_send_ms = 0;

	while (udp_poll_payload(&old)) {
		// drop old replies
	} 

	status = make_label(scr, "waiting...");
	lv_obj_align(status, LV_ALIGN_BOTTOM_MID, 0, -4);

	lv_obj_t *list = lv_obj_create(scr);
	lv_obj_set_size(list, LCD_WIDTH, LCD_HEIGHT - 56);
	lv_obj_align(list, LV_ALIGN_TOP_MID, 0, 30);
	lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
	lv_obj_set_style_border_width(list, 0, 0);
	lv_obj_set_style_pad_all(list, 4, 0);
	lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);

	for (int i = 0; i < PARAM_COUNT; i++) {
		rows[i] = make_box(list, lv_pct(100), 50);
		lv_obj_align(make_label(rows[i], params[i].name), LV_ALIGN_TOP_LEFT, 0, 0);

		values[i] = make_label(rows[i], "--");
		lv_obj_align(values[i], LV_ALIGN_TOP_RIGHT, 0, 0);

		sliders[i] = lv_slider_create(rows[i]);
		lv_obj_set_size(sliders[i], lv_pct(92), 6);
		lv_obj_align(sliders[i], LV_ALIGN_BOTTOM_MID, 0, -3);
		lv_slider_set_range(sliders[i], 0, lroundf((params[i].max - params[i].min) / params[i].step));
		lv_obj_set_style_bg_color(sliders[i], lv_color_hex(COLOR_ORANGE), LV_PART_INDICATOR);
		lv_obj_set_style_bg_color(sliders[i], lv_color_hex(COLOR_WHITE), LV_PART_KNOB);
	}

	highlight_params();

	send_mode(MODE_CALIBRATE_REQ);
}

static void calib_network(void)
{
	rx_data_t pkt;

	while (udp_poll_payload(&pkt)) {
		if (pkt.mode != MODE_CALIBRATE || synced)
			continue;

		calib = pkt.data.calib;
		synced = true;
		lv_label_set_text(status, "synced");

		for (int i = 0; i < PARAM_COUNT; i++)
			refresh_param(i);
	}
}

/* ---------- control ---------- */

static void draw_control(void) {
	lv_obj_t *scr = clear_screen("CONTROL");
	lv_obj_t *map = make_box(scr, 160, 160);

	screen = SCREEN_CONTROL;
	last_send_ms = 0;

	lv_obj_align(map, LV_ALIGN_CENTER, 0, 0);
	lv_obj_set_style_pad_all(map, 0, 0);

	// crosshair
	lv_obj_t *h = make_box(map, 140, 1);
	lv_obj_center(h);
	lv_obj_t *v = make_box(map, 1, 140);
	lv_obj_center(v);

	dot = make_box(map, 16, 16);
	lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
	lv_obj_set_style_bg_color(dot, lv_color_hex(COLOR_ORANGE), 0);
	lv_obj_set_style_border_width(dot, 0, 0);
	lv_obj_center(dot);

	status = make_label(scr, "");
	lv_obj_align(status, LV_ALIGN_BOTTOM_MID, 0, -4);
}

static void control_update(float x, float y, int64_t now) {
	char text[32];

	// screen y grows downwards
	lv_obj_align(dot, LV_ALIGN_CENTER, (int)(x * 68), (int)(-y * 68));

	snprintf(text, sizeof(text), "x %+.2f  y %+.2f", x, y);
	lv_label_set_text(status, text);

	if (now - last_send_ms >= 50) {
		rx_data_t pkt = {.mode = MODE_CONTROL};
		pkt.data.control.x = x;
		pkt.data.control.y = y;
		udp_send_payload(&pkt, sizeof(pkt));
		last_send_ms = now;
	}
}

/* ---------- input ---------- */

static int joy_step(float v, int64_t now, int64_t *next, int *held) {
	int dir = v > JOY_THRESHOLD ? 1 : v < -JOY_THRESHOLD ? -1 : 0;

	if (dir == 0) {
		*next = 0;
		*held = 0;
		return 0;
	}

	if (now < *next)
		return 0;

	*next = now + (*held == 0 ? 400 : 120);
	(*held)++;
	return dir;
}

static void handle_input(button_event_t btn, float x, float y, int64_t now) {
	static int64_t next_x, next_y;
	static int held_x, held_y;

	int dx = joy_step(x, now, &next_x, &held_x);
	int dy = joy_step(y, now, &next_y, &held_y);

	if (btn == BTN_LONG && screen != SCREEN_MENU) {
		if (screen == SCREEN_CONTROL) {
			rx_data_t stop = {.mode = MODE_CONTROL};
			udp_send_payload(&stop, sizeof(stop));
		}
		draw_menu();
		return;
	}

	if (screen == SCREEN_MENU) {
		if (dy != 0) {
			selected = dy > 0 ? 0 : 1;
			highlight_menu();
		}
		if (btn == BTN_CLICK) {
			if (selected == 0)
				draw_calibration();
			else
				draw_control();
		}
		return;
	}

	if (screen != SCREEN_CALIB || !synced)
		return;

	if (btn == BTN_CLICK) {
		editing = !editing;

		if (!editing) {
			send_mode(MODE_CALIBRATE);
			last_send_ms = 0;
			lv_label_set_text(status, "sent");
		}
		highlight_params();
	} else if (editing && dx != 0) {
		const param_t *p = &params[selected];
		float step = p->step * (held_x > 10 ? 5 : 1);
		float *value = param_ptr(selected);

		*value = fminf(fmaxf(*value + dx * step, p->min), p->max);
		refresh_param(selected);
	} else if (!editing && dy != 0) {
		selected = (selected - dy + PARAM_COUNT) % PARAM_COUNT;
		highlight_params();
	}
}

void gui_task(void *arg) {
	lvgl_port_lock(0);
	draw_menu();
	lvgl_port_unlock();

	while (1) {
		button_event_t btn = button_poll();
		joystick_update();

		if (!joystick_is_calibrating()) {
			pos_t pos = joystick_get_pos();
			// the way my joystick is wired
			float x = pos.f.y * JOY_UP_SIGN;
			float y = pos.f.x;
			int64_t now = esp_timer_get_time() / 1000;

			lvgl_port_lock(0);
			handle_input(btn, x, y, now);

			if (screen == SCREEN_CALIB)
				calib_network();
			else if (screen == SCREEN_CONTROL)
				control_update(x, y, now);

			lvgl_port_unlock();
		}

		vTaskDelay(pdMS_TO_TICKS(20));
	}
}
