#ifndef MOTORS_H
#define MOTORS_H

/*
TC1508A driver with two DC motors
*/

#include "imu.h"
#include <esp_err.h>

#define MOTORS_MAXIMUM_SPEED (250) // 0...255

#include "config.h"
#ifndef USE_ESP32C3

#define MOTORS_TIMER_CLOCK_SOURCE (MCPWM_TIMER_CLK_SRC_DEFAULT)
#define MOTORS_TIMER_RESOLUTION (10000000)
#define MOTORS_PWM_PERIOD (500)

#include "driver/mcpwm_types.h"
#include <driver/mcpwm_prelude.h>

typedef struct _motor_t {
	mcpwm_gen_handle_t gen1;
	mcpwm_gen_handle_t gen2;
	mcpwm_cmpr_handle_t cm1;
	mcpwm_cmpr_handle_t cm2;
	bool enabled;
} motor_t;

esp_err_t motor_init(motor_t *motor, mcpwm_timer_handle_t timer, int pin1, int pin2);

#else


#include "driver/ledc.h"

#define MOTOR_SPEED_MAX 250
#define MOTOR_A_SIGN (-1.0f)
#define MOTOR_B_SIGN (+1.0f)

#define MOTORS_LEDC_MODE (LEDC_LOW_SPEED_MODE) // C3 only has low-speed
#define MOTORS_LEDC_TIMER (LEDC_TIMER_0)
#define MOTORS_LEDC_RESOLUTION (LEDC_TIMER_8_BIT) // duty 0..255
#define MOTORS_PWM_FREQ_HZ (20000)

typedef struct _motor_t {
	ledc_channel_t ch1;
	ledc_channel_t ch2;
	bool enabled;
} motor_t;

esp_err_t motor_init(motor_t *motor, int pin1, int pin2, ledc_channel_t ch1, ledc_channel_t ch2);

#endif


typedef struct {
	struct {
		float Kp, Ki, Kd;    // duty per deg, per deg * s, per deg/s
		float alpha;         // gyro weight
		float balance_point; // deg
		float fall_angle;
		float fwd_offset;
		float up_offset;
		float rearm_angle;
		float rearm_rate;
		float deadband;
		float max_duty;
		int fwd_axis, up_axis, gyro_axis;
		float fwd_sign, up_sign, gyro_sign;
	} cfg;

	struct {
		float angle;
		float integ;
		float gyro_bias;
		float output;

		bool init;
		bool fallen;
		volatile bool calibrating;
	} state;
} balance_t;

balance_t balance_default_cfg(void);
esp_err_t balance_init(balance_t *s);
float balance_step(balance_t *s, imu_physical_t *d, float dt);
float balance2duty(float u, const balance_t *s);

void drive_both_motors(motor_t motors[], size_t count, float duty);
void stop_both_motors(motor_t motors[], size_t count);

// public:
esp_err_t setup_motors(motor_t *motor_a, motor_t *motor_b);
esp_err_t motor_stop(motor_t *motor);
esp_err_t motor_backward(motor_t *motor, int speed);
esp_err_t motor_forward(motor_t *motor, int speed);
void toggle_motor(uint8_t num);

// private:
esp_err_t motor_set_speed(motor_t *motor, int speed);


#endif
