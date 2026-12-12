#ifndef MODES_H
#define MODES_H


#include <esp_err.h>
#include "packet.h"
esp_err_t mode_set(running_mode_t mode);
running_mode_t mode_get_current(void);
esp_err_t mode_setup();

#endif
