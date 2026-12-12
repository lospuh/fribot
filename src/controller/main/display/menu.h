#ifndef MENU_H
#define MENU_H

#include <esp_err.h>

#define DEBOUNCH_TIME_MS 30
typedef enum { BTN_NONE, BTN_CLICK, BTN_LONG } button_event_t;

esp_err_t menu_init(void);
button_event_t button_poll(void);

#endif
