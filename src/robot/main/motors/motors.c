#include "motors.h"
#include "esp_attr.h"
#include "esp_err.h"
#include <math.h>
#include <stdint.h>

#include "config.h"

static int clamp_speed(int speed)
{
	if (speed > MOTORS_MAXIMUM_SPEED)
		speed = MOTORS_MAXIMUM_SPEED;
	if (speed < -MOTORS_MAXIMUM_SPEED)
		speed = -MOTORS_MAXIMUM_SPEED;
	return speed;
}

#ifndef USE_ESP32C3

#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_types.h"
#include "hal/mcpwm_types.h"

static esp_err_t motor_set_pwm_pin(const mcpwm_gen_handle_t gen, const mcpwm_cmpr_handle_t cmpr,
                                   int speed)
{
	esp_err_t ret;
	uint32_t ticks = (uint32_t)speed * MOTORS_PWM_PERIOD / 255;

	ret = mcpwm_comparator_set_compare_value(cmpr, ticks);
	ESP_ERROR_CHECK(ret);

	ret = mcpwm_generator_set_force_level(gen, -1, true);

	return ret;
}

static esp_err_t motor_set_low(const mcpwm_gen_handle_t gen)
{
	esp_err_t ret;
	ret = mcpwm_generator_set_force_level(gen, 0, true);
	return ret;
}

static esp_err_t motor_timer_set_actions(motor_t *motor)
{
	esp_err_t ret;
	mcpwm_gen_timer_event_action_t action1;
	mcpwm_gen_compare_event_action_t action2, action3;

	// high when timer restarts, low when compare value
	action1 = MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
	                                       MCPWM_GEN_ACTION_HIGH);

	action2 =
	    MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, motor->cm1, MCPWM_GEN_ACTION_LOW);

	action3 =
	    MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, motor->cm2, MCPWM_GEN_ACTION_LOW);

	ret = mcpwm_generator_set_action_on_timer_event(motor->gen1, action1);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_generator_set_action_on_compare_event(motor->gen1, action2);
	ESP_ERROR_CHECK(ret);

	ret = mcpwm_generator_set_action_on_timer_event(motor->gen2, action1);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_generator_set_action_on_compare_event(motor->gen2, action3);
	return ret;
}

esp_err_t motor_set_speed(motor_t *motor, int speed)
{
	esp_err_t ret;

	speed = clamp_speed(speed);

	if (speed > 0) {
		ret = motor_set_pwm_pin(motor->gen1, motor->cm1, speed);
		ESP_ERROR_CHECK(ret);
		ret = motor_set_low(motor->gen2);
	} else if (speed < 0) {
		ret = motor_set_low(motor->gen1);
		ESP_ERROR_CHECK(ret);
		ret = motor_set_pwm_pin(motor->gen2, motor->cm2, -speed);
	} else {
		ret = motor_set_low(motor->gen1);
		ESP_ERROR_CHECK(ret);
		ret = motor_set_low(motor->gen2);
	}

	return ret;
}

esp_err_t motor_init(motor_t *motor, mcpwm_timer_handle_t timer, int pin1, int pin2)
{
	esp_err_t ret;

	mcpwm_oper_handle_t operator;
	mcpwm_operator_config_t oper_cfg = {.group_id = 0};
	mcpwm_comparator_config_t cmp_cfg = {.flags.update_cmp_on_tez = true};
	mcpwm_generator_config_t gen1_cfg = {.gen_gpio_num = pin1};
	mcpwm_generator_config_t gen2_cfg = {.gen_gpio_num = pin2};


	ret = mcpwm_new_operator(&oper_cfg, &operator);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_operator_connect_timer(operator, timer);
	ESP_ERROR_CHECK(ret);

	ret = mcpwm_new_comparator(operator, &cmp_cfg, &motor->cm1);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_new_comparator(operator, &cmp_cfg, &motor->cm2);
	ESP_ERROR_CHECK(ret);

	ret = mcpwm_new_generator(operator, &gen1_cfg, &motor->gen1);
	ESP_ERROR_CHECK(ret);
	ret = mcpwm_new_generator(operator, &gen2_cfg, &motor->gen2);
	ESP_ERROR_CHECK(ret);

	ret = motor_timer_set_actions(motor);
	ESP_ERROR_CHECK(ret);

	ESP_ERROR_CHECK(mcpwm_generator_set_force_level(motor->gen1, 0, true));
	ESP_ERROR_CHECK(mcpwm_generator_set_force_level(motor->gen2, 0, true));

	return ret;
}

#else
// use LEDC cuz esp32c3 doesn't support MCPWM


static esp_err_t set_duty(ledc_channel_t ch, uint32_t duty)
{
	esp_err_t ret = ledc_set_duty(MOTORS_LEDC_MODE, ch, duty);
	if (ret != ESP_OK)
		return ret;
	return ledc_update_duty(MOTORS_LEDC_MODE, ch);
}

esp_err_t motor_set_speed(motor_t *motor, int speed)
{
	if (motor == NULL)
		return ESP_ERR_INVALID_ARG;

	speed = clamp_speed(speed);
	esp_err_t ret;

	if (speed > 0) {
		ret = set_duty(motor->ch1, (uint32_t)speed);
		if (ret != ESP_OK)
			return ret;
		ret = set_duty(motor->ch2, 0);
	} else if (speed < 0) {
		ret = set_duty(motor->ch1, 0);
		if (ret != ESP_OK)
			return ret;
		ret = set_duty(motor->ch2, (uint32_t)(-speed));
	} else {
		ret = set_duty(motor->ch1, 0);
		if (ret != ESP_OK)
			return ret;
		ret = set_duty(motor->ch2, 0);
	}
	return ret;
}

esp_err_t motor_init(motor_t *motor, int pin1, int pin2, ledc_channel_t ch1, ledc_channel_t ch2)
{
	if (motor == NULL)
		return ESP_ERR_INVALID_ARG;

	motor->ch1 = ch1;
	motor->ch2 = ch2;

	ledc_channel_config_t cfg1 = {
	    .gpio_num = pin1,
	    .speed_mode = MOTORS_LEDC_MODE,
	    .channel = ch1,
	    .intr_type = LEDC_INTR_DISABLE,
	    .timer_sel = MOTORS_LEDC_TIMER,
	    .duty = 0,
	    .hpoint = 0,
	};
	ledc_channel_config_t cfg2 = cfg1;
	cfg2.gpio_num = pin2;
	cfg2.channel = ch2;

	esp_err_t ret = ledc_channel_config(&cfg1);
	if (ret != ESP_OK)
		return ret;
	return ledc_channel_config(&cfg2);
}

#endif

esp_err_t motor_backward(motor_t *motor, int speed)
{
	if (motor == NULL)
		return ESP_ERR_INVALID_ARG;
	if (speed < 0)
		speed = 0;

	return motor_set_speed(motor, -speed);
}

esp_err_t motor_forward(motor_t *motor, int speed)
{
	if (motor == NULL)
		return ESP_ERR_INVALID_ARG;
	if (speed < 0)
		speed = 0;

	return motor_set_speed(motor, speed);
}

esp_err_t motor_stop(motor_t *motor)
{
	return motor_set_speed(motor, 0);
}

static void drive_one(motor_t *m, float duty, float sign)
{
	float d = duty * sign;
	int speed = (int)(fabsf(d) * MOTOR_SPEED_MAX + 0.5f);
	if (speed > MOTOR_SPEED_MAX)
		speed = MOTOR_SPEED_MAX;

	if (speed == 0)
		motor_stop(m);
	else if (d > 0)
		motor_forward(m, speed);
	else
		motor_backward(m, speed);
}

void drive_both_motors(motor_t motors[], size_t count, float duty)
{
	drive_one(&motors[1], duty, MOTOR_B_SIGN);
	drive_one(&motors[0], duty, MOTOR_A_SIGN);
}

void stop_both_motors(motor_t motors[], size_t count)
{
	for (int i = 0; i < count; i++) {
		if (motors[i].enabled) {
			motor_stop(&motors[i]);
		}
	}
}
