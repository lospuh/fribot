#ifndef PACKET_H 
#define PACKET_H 

#include <stdint.h>
#define MAX_BUFFER 128

typedef enum {
	MODE_NONE,
	MODE_DEBUG, // through web panel debug motors and IMU
	MODE_CALIBRATE,
	MODE_CALIBRATE_REQ,
	MODE_CONTROL,
	MODE_AUTO,

	MODE_COUNT
} running_mode_t;

const static  char *MODE_NAME[] = {
	 [MODE_NONE] = "NONE",
    [MODE_DEBUG] = "DEBUG",
    [MODE_CALIBRATE] = "CALIBRATE",
    [MODE_CALIBRATE_REQ] = "CALIBRATE_REQ",
    [MODE_CONTROL] = "CONTROL",
    [MODE_AUTO] = "AUTO",
};

//FIXME: create a seprate shared file with all types!!
typedef struct {
	float x, y, z;
} vec3f_t;

/* payload for calibration mode
controller <-> bot */
typedef struct _rx_calib {
	float Kp, Ki, Kd;  
	float alpha;      
	float balance_point;
	float deadband;
} rx_calib_t;


/* payload for debug mode 
from bot to controller */
typedef struct _rx_debug {
	vec3f_t accel;
	vec3f_t gyro;
	
	//TODO: later...
} rx_debug_t;

/* payload for control mode 
from controller to bot */
typedef struct _rx_control {
	float x, y;

	//TODO: later add more stuff 
} rx_control_t;

typedef struct _rx_data {
	int8_t mode;
	uint8_t reserved[3]; //padding 

	union {
		rx_calib_t calib;
		rx_debug_t debug;
		rx_control_t control;
		uint8_t raw[MAX_BUFFER];
	} data;
} rx_data_t;

#endif 
