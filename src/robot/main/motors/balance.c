#include "esp_err.h"
#include "fribot.h"
#include "imu.h"
#include "motors.h"
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

#define RAD2DEG 57.29578f

static float axis(const vec3f_t *v, int i)
{
	return i == 0 ? v->x : (i == 1 ? v->y : v->z);
}

#ifndef USE_ESP32C3

#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_types.h"

esp_err_t setup_motors(motor_t *motor_a, motor_t *motor_b)
{
	esp_err_t ret;

	mcpwm_timer_handle_t timer;
	mcpwm_timer_config_t timer_cfg = {
	    .group_id = 0,
	    .clk_src = MOTORS_TIMER_CLOCK_SOURCE,
	    .resolution_hz = MOTORS_TIMER_RESOLUTION,
	    .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
	    .period_ticks = MOTORS_PWM_PERIOD,
	};

	ret = mcpwm_new_timer(&timer_cfg, &timer);
	ESP_ERROR_CHECK(ret);

	motor_init(motor_a, timer, MOTOR_A_IN1, MOTOR_A_IN2);
	motor_init(motor_b, timer, MOTOR_B_IN1, MOTOR_B_IN2);

	ret = mcpwm_timer_enable(timer);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);
	ESP_ERROR_CHECK(ret);

	return ret;
}
#else

esp_err_t setup_motors(motor_t *motor_a, motor_t *motor_b)
{
	ledc_timer_config_t timer_cfg = {
	    .speed_mode = MOTORS_LEDC_MODE,
	    .timer_num = MOTORS_LEDC_TIMER,
	    .duty_resolution = MOTORS_LEDC_RESOLUTION,
	    .freq_hz = MOTORS_PWM_FREQ_HZ,
	    .clk_cfg = LEDC_AUTO_CLK,
	};
	ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

	ESP_ERROR_CHECK(motor_init(motor_a, MOTOR_A_IN1, MOTOR_A_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1));
	ESP_ERROR_CHECK(motor_init(motor_b, MOTOR_B_IN1, MOTOR_B_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3));
	return ESP_OK;
}
#endif

balance_t balance_default_cfg(void)
{
	balance_t balance = {
	    .cfg =
	        {
	            .Kp = 0.314f,
	            .Ki = 0.003f,
	            .Kd = 0.009f,
	            .alpha = 0.989f,
	            .fall_angle = 35.0f,
	            .rearm_angle = 25.0f,
	            .rearm_rate = 60.0f,
	            .deadband = 0.21f,
	            .max_duty = 0.81f,
	            .fwd_axis = 0,
	            .up_axis = 2,
	            .gyro_axis = 1,
	            .fwd_offset = 0.0f,
	            .up_offset = 0.0f,
	            .fwd_sign = -1.0f,
	            .up_sign = +1.0f,
	            .gyro_sign = -1.0f,
	            .balance_point = 7.0f,
	        },
	};

	return balance;
}

esp_err_t balance_init(balance_t *s)
{
	balance_t def = balance_default_cfg();
	memset(&s->state, 0, sizeof(s->state));
	s->cfg = def.cfg;
	return ESP_OK;
}

float balance_step(balance_t *s, imu_physical_t *d, float dt)
{
	float fwd = s->cfg.fwd_sign * axis(&d->accel, s->cfg.fwd_axis) + s->cfg.fwd_offset;
	float up = s->cfg.up_sign * axis(&d->accel, s->cfg.up_axis) + s->cfg.up_offset;
	float acc_angle = atan2f(fwd, up) * RAD2DEG;
	float rate = s->cfg.gyro_sign * axis(&d->gyro, s->cfg.gyro_axis) - s->state.gyro_bias;

	if (!s->state.init) {
		s->state.angle = acc_angle;
		s->state.init = true;
	}
	s->state.angle = s->cfg.alpha * (s->state.angle + rate * dt) + (1.0f - s->cfg.alpha) * acc_angle;

	float err = s->state.angle - s->cfg.balance_point;

	if (!s->state.fallen && fabsf(err) > s->cfg.fall_angle) {
		s->state.fallen = true;
		s->state.integ = 0;
	}
	if (s->state.fallen) {
		if (fabsf(err) < s->cfg.rearm_angle && fabsf(rate) < s->cfg.rearm_rate) {
			s->state.fallen = false;
		} else {
			s->state.output = 0;
			return 0;
		}
	}

	s->state.integ += err * dt;
	if (s->cfg.Ki > 0) {
		float lim = 0.3f / s->cfg.Ki;
		if (s->state.integ > lim)
			s->state.integ = lim;
		if (s->state.integ < -lim)
			s->state.integ = -lim;
	}
	float u = s->cfg.Kp * err + s->cfg.Ki * s->state.integ + s->cfg.Kd * rate;
	if (u > 1.0f)
		u = 1.0f;
	if (u < -1.0f)
		u = -1.0f;
	s->state.output = u;
	return u;
}

float balance2duty(float u, const balance_t *s)
{
	float m = fabsf(u);
	if (m < 0.01f)
		return 0.0f;
	if (m > 1.0f)
		m = 1.0f;
	const float knee = 0.05f;
	float d =
	    (m < knee) ? s->cfg.deadband * (m / knee) : s->cfg.deadband + (1.0f - s->cfg.deadband) * m;
	if (d > s->cfg.max_duty)
		d = s->cfg.max_duty;
	return u > 0 ? d : -d;
}
